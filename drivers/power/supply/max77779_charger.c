// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 battery charger: status, charge inhibit, USB OTG VBUS and
 * an optional temperature guard.
 *
 * By default the charger runs under the settings it is found with (its OTP
 * defaults, or the bootloader's). This driver reports what it is doing and
 * can stop charging: inhibit-charge puts it in buck-only mode, so the
 * battery is no longer charged and USB powers the system, though with the
 * battery near full the battery still supplies part of the load. For host
 * mode it supplies VBUS (its chgin-otg regulator). The interrupt registers
 * (clear on read) are never read, and the state is polled.
 *
 * With temp_guard=1, on a board that has a charging table below, the driver
 * also sets the float voltage and the charge current from the battery's
 * temperature and voltage, as the stock phone does. The bootloader's float
 * voltage is below the cell's, so without the guard the battery stops short
 * of full. The guard's settings never outlive it: turning it off, unbinding
 * and shutdown put back the float voltage and current found when it started.
 *
 * With follow_source=1 the input current limit follows what the Type-C
 * port's source advertises (the tcpm-source power supply), so a charger that
 * offers more than the 500 mA the charger is found with is used. A source
 * that advertises nothing (Type-C default power) gets the limit found, and
 * so does the charger at unbind and shutdown.
 *
 * Register fields from Google's driver (google-modules/bms at 183509aff980:
 * max77779_charger.c, GPL, and max77779_v20240115_regs.h).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/export.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

#include "max77779_charger.h"

#define MAX77779_CHG_INT_OK		0xb6
#define  MAX77779_CHGIN_OK		BIT(6)
#define  MAX77779_WCIN_OK		BIT(5)
#define  MAX77779_INPUT_OK		(MAX77779_CHGIN_OK | MAX77779_WCIN_OK)
#define MAX77779_CHG_DETAILS_00		0xb7
#define  MAX77779_CHGIN_DTLS		GENMASK(6, 5)
#define  MAX77779_WCIN_DTLS		GENMASK(4, 3)
#define  MAX77779_INPUT_DTLS_VALID_MIN	0x2
#define MAX77779_CHG_DETAILS_01		0xb8
#define  MAX77779_CHG_DTLS		GENMASK(3, 0)
#define MAX77779_CHG_CNFG_00		0xbc
#define  MAX77779_WDTCLR		GENMASK(7, 6)
#define  MAX77779_WDTCLR_PET		0x1
#define  MAX77779_MODE			GENMASK(3, 0)
#define  MAX77779_MODE_OFF		0x0
#define  MAX77779_MODE_BUCK		0x4
#define  MAX77779_MODE_CHG_BUCK		0x5
#define MAX77779_CHG_CNFG_02		0xbe
#define  MAX77779_CHGCC			GENMASK(5, 0)
#define  MAX77779_CHGCC_200MA		0x03
#define  MAX77779_CHGCC_4A		0x3c
#define MAX77779_CHG_CNFG_04		0xc0
#define  MAX77779_CHG_CV_PRM		GENMASK(5, 0)
#define MAX77779_CHG_CNFG_09		0xc5
#define  MAX77779_CHGIN_ILIM		GENMASK(6, 0)
#define  MAX77779_CHGIN_ILIM_100MA	0x03
#define  MAX77779_CHGIN_ILIM_MAX	0x7f
#define  MAX77779_NO_AUTOIBUS		BIT(7)
#define MAX77779_CHG_CNFG_12		0xc8
#define  MAX77779_CHG_CNFG_12_CHGINSEL	BIT(5)
#define MAX77779_CHG_CNFG_15		0xcb
#define  MAX77779_CHG_CNFG_15_WDTEN_MASK BIT(0)

#define MAX77779_POLL_MS		10000
#define MAX77779_FORCE_DISCHARGE_MIN_CAP	20
#define MAX77779_FORCE_DISCHARGE_MIN_DECIC	0
#define MAX77779_FORCE_DISCHARGE_MAX_DECIC	550
/*
 * How long an external OTG boost can go on driving CHGIN after a reset: the
 * Pixel 9a's RT9470 keeps its OTG bit through a warm reset, and its own
 * watchdog ends it after 40 s.
 */
#define MAX77779_OTG_LEFT_MS		45000

/* The guard never asks for a float voltage outside these */
#define MAX77779_FV_MIN_UV		4000000
#define MAX77779_FV_MAX_UV		4500000

/*
 * Battery temperature guard: the step-charging policy of the stock phone
 * (the google,battery node of its device tree: chg-temp-limits,
 * chg-cv-limits, chg-cc-limits). Off by default.
 */
static bool temp_guard;
module_param(temp_guard, bool, 0644);
MODULE_PARM_DESC(temp_guard,
		 "Set the float voltage and charge current from the battery's temperature and voltage as the stock phone does, and stop charging below 0 or from 55 C. Needs a charging table for the board. Reads the battery power supply named by guard_psy every 30 s. Default off.");

static char guard_psy[32] = "max77779-battery";
module_param_string(guard_psy, guard_psy, sizeof(guard_psy), 0444);
MODULE_PARM_DESC(guard_psy, "Battery power supply whose temp and voltage_now the guard reads");

/*
 * Follow the Type-C source's advertised current. Off by default.
 */
static bool follow_source;
module_param(follow_source, bool, 0444);
MODULE_PARM_DESC(follow_source,
		 "Set the input current limit to what the Type-C source advertises (the tcpm-source power supply), at most 3 A; a source that advertises no current keeps the limit the charger was found with. Default off.");

static bool chgin_suspend_allow;
module_param(chgin_suspend_allow, bool, 0444);
MODULE_PARM_DESC(chgin_suspend_allow,
		 "Allow opt-in volatile CHG_CNFG_12.CHGINSEL input suspend via charge_behaviour=force-discharge. Default off (read-only diagnostics only).");

#define SOURCE_PSY_PREFIX		"tcpm-source"
#define SOURCE_ILIM_MAX_UA		3000000
#define SOURCE_RETRY_MS			2000

#define GUARD_PERIOD_MS			30000
#define GUARD_RETRY_MS			2000	/* while there is no reading */
#define GUARD_HYST_DECIC		20	/* 2.0 C into a band before relaxing */
#define GUARD_MAX_BANDS			7
#define GUARD_MAX_TIERS			7
#define MAX77779_STOP_RESUME_GAP	5	/* resume at end - 5 */

/**
 * struct max77779_guard_table - a board's step-charging policy
 * @machine: the board's compatible string
 * @design_uah: the capacity the percentages below refer to
 * @cc_max_ua: the most the guard asks the charger for
 * @nbands: number of temperature bands in @temp_decic and @cc_pct
 * @ntiers: number of voltage tiers in @cv_uv and @cc_pct
 * @temp_decic: band i is [temp_decic[i], temp_decic[i + 1]), in 0.1 C
 * @cv_uv: tier j charges up to cv_uv[j]
 * @cc_pct: charge current per band and tier, in percent of @design_uah;
 *	0 ends a band's charging at the tier before
 */
struct max77779_guard_table {
	const char *machine;
	u32 design_uah;
	u32 cc_max_ua;
	u8 nbands;
	u8 ntiers;
	int temp_decic[GUARD_MAX_BANDS + 1];
	u32 cv_uv[GUARD_MAX_TIERS];
	u8 cc_pct[GUARD_MAX_BANDS][GUARD_MAX_TIERS];
};

static const struct max77779_guard_table max77779_guard_tables[] = {
	{
		/*
		 * Pixel 10a, from stock's device tree (factory build
		 * CP4A.261105.040.A1). The current stays at what the
		 * bootloader leaves (about 1.93 A) until the input current
		 * limit follows the source: stock's higher currents come with
		 * its own thermal limits. Stock also lowers the last step's
		 * float as the cycle count grows (google,aafv-ref-cycles and
		 * -ref-offset); the guard keeps it fixed.
		 *
		 * 44-46 and 46-48 C are only 2 C wide, so the hysteresis
		 * never lets the guard into them from a hotter band: a cooling
		 * battery keeps the 48-55 C settings until it is below 42 C,
		 * 2 C inside 20-44 C. That is on the safe side. 44-46 C, which
		 * charges as 20-44 C does, is reached only by a first reading.
		 */
		.machine = "google,zumapro-stallion",
		.design_uah = 5000000,
		.cc_max_ua = 2000000,
		.nbands = 6,
		.ntiers = 5,
		.temp_decic = { 0, 100, 200, 440, 460, 480, 550 },
		.cv_uv = { 4200000, 4300000, 4350000, 4400000, 4500000 },
		.cc_pct = {
			{  50,  50,  30,  30,   0 },	/*  0-10 C */
			{  70,  70,  30,  30,  30 },	/* 10-20 C */
			{ 120, 120, 120,  50,  50 },	/* 20-44 C */
			{ 120, 120, 120,  50,  50 },	/* 44-46 C */
			{  50,  50,   0,   0,   0 },	/* 46-48 C */
			{  30,   0,   0,   0,   0 },	/* 48-55 C */
		},
	},
	{
		/*
		 * Pixel 11 Pro XL (kodiak), from stock's device tree
		 * (factory build CP4A.261105.040.D1, dtbo entries 37 and 48,
		 * board_id 0x80406: google,battery chg-temp-limits,
		 * chg-cv-limits, chg-cc-limits, chg-battery-capacity).
		 * Stock's top tier is 4.53 V before AAFV cycle-aging offsets;
		 * cap at MAX77779_FV_MAX_UV (4.50 V) and cap charge current at
		 * 2 A until thermal mitigation is wired.
		 *
		 * 46-48 C is only 2 C wide, so the hysteresis keeps a cooling
		 * battery at 48-55 C settings until below 44 C (2 C inside
		 * 42-46 C), on the safe side.
		 */
		.machine = "google,malibu-kodiak",
		.design_uah = 5000000,
		.cc_max_ua = 2000000,
		.nbands = 7,
		.ntiers = 7,
		.temp_decic = { 0, 100, 200, 300, 420, 460, 480, 550 },
		.cv_uv = {
			4100000, 4200000, 4250000, 4300000, 4350000, 4400000,
			MAX77779_FV_MAX_UV,
		},
		.cc_pct = {
			{  50,  50,  50,  50,  30,  30,   0 },	/*  0-10 C */
			{  70,  70,  70,  70,  30,  30,  30 },	/* 10-20 C */
			{ 180, 150, 150, 150, 150,  50,  50 },	/* 20-30 C */
			{ 180, 150, 150, 150, 150,  50,  50 },	/* 30-42 C */
			{ 150, 150, 150, 150, 150,  50,  50 },	/* 42-46 C */
			{  50,  50,  50,  50,   0,   0,   0 },	/* 46-48 C */
			{  30,  30,   0,   0,   0,   0,   0 },	/* 48-55 C */
		},
	},
};

/* CHG_DETAILS_01.CHG_DTLS */
enum {
	MAX77779_DTLS_DEAD_BATTERY = 0x0,
	MAX77779_DTLS_FAST_CC = 0x1,
	MAX77779_DTLS_FAST_CV = 0x2,
	MAX77779_DTLS_TOP_OFF = 0x3,
	MAX77779_DTLS_DONE = 0x4,
};

struct max77779_charger {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	struct delayed_work poll;
	struct delayed_work guard_work;
	struct delayed_work source_work;
	struct notifier_block nb;
	char source_psy[32];
	bool source_active;
	bool source_pending;
	unsigned int found_cnfg_09;	/* when the source was first followed */
	unsigned int source_ua;		/* the limit last set, 0 for the one found */
	const struct max77779_guard_table *guard_table;
	/* serialises the mode changes */
	struct mutex lock;
	unsigned int last;
	int behaviour;
	bool held;		/* charge inhibited through charge_behaviour */
	bool discharging;	/* CHGIN suspended through force-discharge */
	bool wdt_enabled;	/* CHG_CNFG_15.WDTEN observed set at probe */
	bool saved_valid;	/* pre-suspend snapshot captured */
	bool saved_chgin_sel;	/* pre-suspend CHG_CNFG_12.CHGINSEL */
	bool saved_wdten;	/* pre-suspend CHG_CNFG_15.WDTEN */
	unsigned int saved_mode; /* pre-suspend CHG_CNFG_00.MODE */
	unsigned int wdt_pets;	/* WDTCLR pets emitted while active */
	unsigned int chgin_writes; /* CHGINSEL/MODE suspend writes attempted */
	bool guard_inhibit;	/* charge inhibited by the temperature guard */
	bool stop_inhibit;	/* charge inhibited at end_threshold */
	int end_threshold;
	bool work_ready;
	bool guard_active;
	bool guard_warned;
	bool guard_no_reading;	/* the last look found no reading */
	int guard_band;		/* -2 no reading yet, -1 no charging */
	int guard_tier;
	unsigned int found_cv;	/* CHG_CV_PRM and CHGCC when the guard started */
	unsigned int found_cc;
	/* the OTG boost that sources VBUS: optional, external */
	struct regulator *boost;
	bool otg;
	/* found in standby at probe: an OTG session a reset cut short */
	bool otg_left;
	unsigned long otg_left_until;
};

static bool max77779_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77779_CHG_INT_OK && reg <= MAX77779_CHG_CNFG_15;
}

static bool max77779_charger_writeable(struct device *dev, unsigned int reg)
{
	return reg == MAX77779_CHG_CNFG_00 || reg == MAX77779_CHG_CNFG_02 ||
	       reg == MAX77779_CHG_CNFG_04 || reg == MAX77779_CHG_CNFG_09 ||
	       reg == MAX77779_CHG_CNFG_12;
}

#define MAX77779_CHARGER_REGMAP_CONFIG(_reg_bits) {	\
	.reg_bits = (_reg_bits),			\
	.val_bits = 8,					\
	.max_register = MAX77779_CHG_CNFG_15,		\
	.readable_reg = max77779_charger_readable,	\
	.writeable_reg = max77779_charger_writeable,	\
	.cache_type = REGCACHE_NONE,			\
}

const struct regmap_config max77779_charger_regmap =
	MAX77779_CHARGER_REGMAP_CONFIG(8);
EXPORT_SYMBOL_GPL(max77779_charger_regmap);

const struct regmap_config max77779_charger_spmi_regmap =
	MAX77779_CHARGER_REGMAP_CONFIG(16);
EXPORT_SYMBOL_GPL(max77779_charger_spmi_regmap);

/* Pet the 80 s charger watchdog when CHG_CNFG_15.WDTEN is active. */
static void max77779_charger_pet_wdt(struct max77779_charger *chg)
{
	if (!chg->wdt_enabled && !chg->saved_wdten)
		return;
	if (!chgin_suspend_allow && !chg->discharging)
		return;
	if (!regmap_write_bits(chg->map, MAX77779_CHG_CNFG_00, MAX77779_WDTCLR,
			       FIELD_PREP(MAX77779_WDTCLR,
					  MAX77779_WDTCLR_PET)))
		chg->wdt_pets++;
}

/*
 * CHG_CNFG_00, 02, 04, 09 and 12 are not behind CHGPROT (unlike CNFG_01, 03,
 * 07-08 and 13 on).
 */
static int max77779_charger_set_mode(struct max77779_charger *chg,
				     unsigned int mode)
{
	int ret;

	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_00,
				 MAX77779_MODE, mode);
	if (!ret)
		max77779_charger_pet_wdt(chg);
	return ret;
}

/* CHG_CNFG_12 is not behind CHGPROT; CHGINSEL gates the CHGIN input path. */
static int max77779_charger_set_chgin_sel(struct max77779_charger *chg,
					  bool enable)
{
	chg->chgin_writes++;
	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_12,
				  MAX77779_CHG_CNFG_12_CHGINSEL,
				  enable ? MAX77779_CHG_CNFG_12_CHGINSEL : 0);
}

static unsigned int
max77779_charger_resolve_restore_mode(const struct max77779_charger *chg,
				      unsigned int restore_mode)
{
	if (restore_mode == MAX77779_MODE_BUCK)
		return MAX77779_MODE_BUCK;
	if (restore_mode == MAX77779_MODE_CHG_BUCK && chg->saved_valid &&
	    chg->saved_mode != MAX77779_MODE_BUCK &&
	    chg->saved_mode != MAX77779_MODE_OFF)
		return chg->saved_mode;
	return restore_mode;
}

/*
 * Toggle CHGIN input suspend (CHGINSEL=0 + MODE_OFF) mirroring
 * GSU_MODE_INPUT_SUSPEND, or restore CHGINSEL and the safe target mode
 * (honoring inhibit-charge/guard_inhibit/stop_inhibit precedence over
 * saved_mode, and avoiding stuck MODE_BUCK/MODE_OFF on auto); under
 * chg->lock. Rolls back on write error.
 */
static int max77779_charger_set_force_discharge(struct max77779_charger *chg,
						bool enable,
						unsigned int restore_mode)
{
	unsigned int prev_cnfg00, prev_cnfg12, prev_cnfg15;
	unsigned int target_mode;
	bool target_chgin_sel;
	int ret;

	lockdep_assert_held(&chg->lock);

	if (enable) {
		if (!chg->saved_valid) {
			ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00,
					  &prev_cnfg00);
			if (ret)
				return ret;
			ret = regmap_read(chg->map, MAX77779_CHG_CNFG_12,
					  &prev_cnfg12);
			if (ret)
				return ret;
			ret = regmap_read(chg->map, MAX77779_CHG_CNFG_15,
					  &prev_cnfg15);
			if (ret)
				return ret;
			chg->saved_mode = FIELD_GET(MAX77779_MODE, prev_cnfg00);
			chg->saved_chgin_sel =
				!!(prev_cnfg12 & MAX77779_CHG_CNFG_12_CHGINSEL);
			chg->saved_wdten =
				!!(prev_cnfg15 & MAX77779_CHG_CNFG_15_WDTEN_MASK);
			chg->wdt_enabled = chg->saved_wdten;
			chg->saved_valid = true;
		}
		ret = max77779_charger_set_chgin_sel(chg, false);
		if (ret) {
			chg->saved_valid = false;
			return ret;
		}
		chg->chgin_writes++;
		ret = max77779_charger_set_mode(chg, MAX77779_MODE_OFF);
		if (ret) {
			max77779_charger_set_chgin_sel(chg,
						       chg->saved_chgin_sel);
			chg->saved_valid = false;
			return ret;
		}
		return 0;
	}

	target_chgin_sel = chg->saved_valid ? chg->saved_chgin_sel : true;
	target_mode = max77779_charger_resolve_restore_mode(chg, restore_mode);
	ret = max77779_charger_set_chgin_sel(chg, target_chgin_sel);
	if (ret)
		return ret;
	chg->chgin_writes++;
	ret = max77779_charger_set_mode(chg, target_mode);
	if (ret)
		return ret;
	chg->saved_valid = false;
	return 0;
}

static bool max77779_charger_temp_safe(const struct max77779_charger *chg,
				       int decic)
{
	int min_decic = MAX77779_FORCE_DISCHARGE_MIN_DECIC;
	int max_decic = MAX77779_FORCE_DISCHARGE_MAX_DECIC;

	if (chg->guard_table) {
		min_decic = chg->guard_table->temp_decic[0];
		max_decic = chg->guard_table->temp_decic[chg->guard_table->nbands];
	}
	return decic >= min_decic && decic < max_decic;
}

static int max77779_charger_read_battery_state(int *cap, int *decic)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val);
	if (!ret) {
		*cap = val.intval;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP,
						&val);
		if (!ret)
			*decic = val.intval;
	}
	power_supply_put(psy);

	return ret;
}

/*
 * Report external input voltage presence; under chg->lock. While CHGIN is
 * suspended (CHGINSEL=0), CHG_INT_OK.CHGIN_OK may drop even when VBUS stays
 * physically attached on the port, so fall back to CHG_DETAILS_00 input
 * comparators so POWER_SUPPLY_PROP_ONLINE stays accurate for VBUS consumers.
 */
static int max77779_charger_input_present(struct max77779_charger *chg,
					  bool *present)
{
	unsigned int v;
	int ret;

	lockdep_assert_held(&chg->lock);

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
	if (ret)
		return ret;
	if (v & MAX77779_INPUT_OK) {
		*present = true;
		return 0;
	}
	if (!chg->discharging) {
		*present = false;
		return 0;
	}

	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_00, &v);
	if (ret)
		return ret;
	*present = FIELD_GET(MAX77779_CHGIN_DTLS, v) >= MAX77779_INPUT_DTLS_VALID_MIN ||
		   FIELD_GET(MAX77779_WCIN_DTLS, v) >= MAX77779_INPUT_DTLS_VALID_MIN;
	return 0;
}

static int max77779_charger_chgin_present(struct max77779_charger *chg,
					  bool *present)
{
	unsigned int v;
	int ret;

	lockdep_assert_held(&chg->lock);

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
	if (ret)
		return ret;
	if (v & MAX77779_CHGIN_OK) {
		*present = true;
		return 0;
	}
	if (!chg->discharging) {
		*present = false;
		return 0;
	}

	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_00, &v);
	if (ret)
		return ret;
	*present = FIELD_GET(MAX77779_CHGIN_DTLS, v) >= MAX77779_INPUT_DTLS_VALID_MIN;
	return 0;
}

/* Charging and buck unless userspace, guard or threshold holds charging off */
static unsigned int max77779_charger_wanted_mode(struct max77779_charger *chg)
{
	if (chg->discharging)
		return MAX77779_MODE_OFF;
	return (chg->held || chg->guard_inhibit || chg->stop_inhibit) ?
	       MAX77779_MODE_BUCK : MAX77779_MODE_CHG_BUCK;
}

/*
 * The mode is the OTG session's while it lasts, and a session a reset cut
 * short keeps standby until max77779_charger_end_left_otg(): both put back
 * the wanted mode when they end.
 */
static int max77779_charger_apply_mode(struct max77779_charger *chg)
{
	lockdep_assert_held(&chg->lock);

	if (chg->otg || chg->otg_left || chg->discharging)
		return 0;
	return max77779_charger_set_mode(chg, max77779_charger_wanted_mode(chg));
}

/* CHG_CV_PRM: 4.0 V in 10 mV steps up to 4.55 V at 0x37, then 3.8 and 3.9 V */
static int max77779_charger_cv_to_uv(unsigned int cv)
{
	if (cv < 0x38)
		return 4000000 + cv * 10000;
	if (cv == 0x38)
		return 3800000;
	if (cv == 0x39)
		return 3900000;
	return -EINVAL;
}

static int max77779_charger_set_fv(struct max77779_charger *chg, u32 uv)
{
	if (uv < MAX77779_FV_MIN_UV || uv > MAX77779_FV_MAX_UV)
		return -EINVAL;

	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_04,
				  MAX77779_CHG_CV_PRM,
				  FIELD_PREP(MAX77779_CHG_CV_PRM,
					     (uv - MAX77779_FV_MIN_UV) / 10000));
}

/* CHGCC as Google's driver reads it: 0 off, 1-2 133 mA, 4 A max */
static int max77779_charger_cc_to_ua(unsigned int cc)
{
	if (!cc)
		return 0;
	if (cc < MAX77779_CHGCC_200MA)
		return 133000;
	if (cc >= MAX77779_CHGCC_4A)
		return 4000000;
	return 133000 + (cc - 2) * 66670;
}

/* CHGIN_ILIM: 0 off, 1-3 100 mA, then 125 mA in 25 mA steps up to 3.2 A */
static int max77779_charger_ilim_to_ua(unsigned int ilim)
{
	if (!ilim)
		return 0;
	if (ilim <= MAX77779_CHGIN_ILIM_100MA)
		return 100000;
	return 125000 + (ilim - 4) * 25000;
}

/*
 * Rounds down to the charger's steps. Google's driver turns the charger's
 * own choice of the limit (AUTOIBUS) off with every limit it sets.
 */
static int max77779_charger_set_ilim(struct max77779_charger *chg, u32 ua)
{
	unsigned int ilim;

	if (ua < 100000)
		return -EINVAL;
	if (ua < 125000)
		ilim = MAX77779_CHGIN_ILIM_100MA;
	else
		ilim = min(4 + (ua - 125000) / 25000, MAX77779_CHGIN_ILIM_MAX);

	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_09,
				  MAX77779_NO_AUTOIBUS | MAX77779_CHGIN_ILIM,
				  MAX77779_NO_AUTOIBUS |
				  FIELD_PREP(MAX77779_CHGIN_ILIM, ilim));
}

/*
 * Apply the tracked Type-C source input current limit (CHG_CNFG_09); under
 * chg->lock. Skipped while OTG sources VBUS or CHGIN is suspended, and
 * re-applied when exiting force-discharge.
 */
static int max77779_charger_apply_ilim(struct max77779_charger *chg)
{
	int ret;

	lockdep_assert_held(&chg->lock);

	if (chg->otg || chg->discharging)
		return 0;

	if (!chg->source_ua) {
		if (chg->source_active) {
			ret = regmap_write(chg->map, MAX77779_CHG_CNFG_09,
					   chg->found_cnfg_09);
			if (ret)
				return ret;
			chg->source_active = false;
		}
		chg->source_pending = false;
		return 0;
	}

	if (!chg->source_active) {
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09,
				  &chg->found_cnfg_09);
		if (ret)
			return ret;
		chg->source_active = true;
	}

	ret = max77779_charger_set_ilim(chg, chg->source_ua);
	if (!ret)
		chg->source_pending = false;
	return ret;
}

/* Rounds down to the charger's 66.67 mA steps */
static int max77779_charger_set_cc(struct max77779_charger *chg, u32 ua)
{
	unsigned int cc;

	if (ua < 200000)
		return -EINVAL;
	if (ua >= 4000000)
		cc = MAX77779_CHGCC_4A;
	else
		cc = MAX77779_CHGCC_200MA + (ua - 200000) / 66670;

	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_02,
				  MAX77779_CHGCC,
				  FIELD_PREP(MAX77779_CHGCC, cc));
}

static int max77779_charger_status(struct max77779_charger *chg, int *status)
{
	unsigned int dtls;
	bool present;
	int ret;

	lockdep_assert_held(&chg->lock);

	ret = max77779_charger_input_present(chg, &present);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	if (!present)
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg->guard_inhibit)
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (chg->discharging)
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg->held || READ_ONCE(chg->stop_inhibit))
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
		case MAX77779_DTLS_DEAD_BATTERY:
		case MAX77779_DTLS_FAST_CC:
		case MAX77779_DTLS_FAST_CV:
		case MAX77779_DTLS_TOP_OFF:
			*status = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MAX77779_DTLS_DONE:
			*status = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

	return 0;
}

static int max77779_charger_charge_type(struct max77779_charger *chg, int *type)
{
	unsigned int dtls;
	bool present;
	int ret;

	lockdep_assert_held(&chg->lock);

	ret = max77779_charger_input_present(chg, &present);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	if (!present || chg->held || chg->discharging || chg->guard_inhibit ||
	    READ_ONCE(chg->stop_inhibit)) {
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
	case MAX77779_DTLS_DEAD_BATTERY:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77779_DTLS_FAST_CC:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case MAX77779_DTLS_FAST_CV:
	case MAX77779_DTLS_TOP_OFF:
		*type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	}

	return 0;
}

static int max77779_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	unsigned int v;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		scoped_guard(mutex, &chg->lock) {
			bool present;

			/* While it sources VBUS, CHGIN carries our own boost: no input. */
			if (chg->otg) {
				val->intval = 0;
				return 0;
			}
			ret = max77779_charger_input_present(chg, &present);
			if (ret)
				return ret;
			val->intval = present;
			return 0;
		}
	case POWER_SUPPLY_PROP_USB_TYPE:
		scoped_guard(mutex, &chg->lock) {
			bool present;

			if (chg->otg) {
				val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
				return 0;
			}
			ret = max77779_charger_chgin_present(chg, &present);
			if (ret)
				return ret;
			/*
			 * This minimal driver does not classify cable types; report
			 * any wired CHGIN input as a Standard Downstream Port.
			 */
			val->intval = present ? POWER_SUPPLY_USB_TYPE_SDP :
						POWER_SUPPLY_USB_TYPE_UNKNOWN;
			return 0;
		}
	case POWER_SUPPLY_PROP_STATUS:
		scoped_guard(mutex, &chg->lock) {
			if (chg->otg) {
				val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
				return 0;
			}
			return max77779_charger_status(chg, &val->intval);
		}
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		scoped_guard(mutex, &chg->lock)
			return max77779_charger_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
		if (ret)
			return ret;
		val->intval = max77779_charger_ilim_to_ua(FIELD_GET(MAX77779_CHGIN_ILIM, v));
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &v);
		if (ret)
			return ret;
		val->intval = max77779_charger_cc_to_ua(FIELD_GET(MAX77779_CHGCC, v));
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_04, &v);
		if (ret)
			return ret;
		ret = max77779_charger_cv_to_uv(FIELD_GET(MAX77779_CHG_CV_PRM, v));
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->behaviour;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->end_threshold;
		return 0;
	default:
		return -EINVAL;
	}
}

static int max77779_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	bool hold, discharge, was, was_left;
	int ret;

	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD) {
		if (val->intval < 1 || val->intval > 100)
			return -EINVAL;
		scoped_guard(mutex, &chg->lock) {
			chg->end_threshold = val->intval;
			if (chg->work_ready)
				mod_delayed_work(system_freezable_wq,
						 &chg->guard_work, 0);
		}
		power_supply_changed(chg->psy);
		return 0;
	}

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;
	if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
	    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE &&
	    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)
		return -EINVAL;

	hold = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	discharge = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;

	if (READ_ONCE(chg->otg))
		return -EBUSY;

	if (discharge) {
		int cap, decic;

		if (!chgin_suspend_allow)
			return -EPERM;
		ret = max77779_charger_read_battery_state(&cap, &decic);
		if (ret)
			return ret;
		if (cap < MAX77779_FORCE_DISCHARGE_MIN_CAP)
			return -EINVAL;
		if (!max77779_charger_temp_safe(chg, decic))
			return -EINVAL;
	}

	scoped_guard(mutex, &chg->lock) {
		bool was_discharging = chg->discharging;

		if (chg->otg)
			return -EBUSY;
		if (discharge && chg->guard_inhibit)
			return -EINVAL;
		/*
		 * Only a change of the choice touches the mode, and ends what a
		 * reset left of an OTG session: writing the same value again
		 * leaves both as they are.
		 */
		if (discharge != chg->discharging) {
			unsigned int restore_mode = (hold || chg->guard_inhibit ||
						     chg->stop_inhibit) ?
						    MAX77779_MODE_BUCK :
						    MAX77779_MODE_CHG_BUCK;

			ret = max77779_charger_set_force_discharge(chg, discharge,
								   restore_mode);
			if (ret)
				return ret;
			chg->otg_left = false;
			if (discharge && chg->wdt_enabled)
				dev_warn_once(chg->dev,
					      "force-discharge enabled with charger WDTEN=1; suspend over 80 s may trip watchdog\n");
		} else if (!discharge && hold != chg->held) {
			was = chg->held;
			was_left = chg->otg_left;
			chg->held = hold;
			chg->otg_left = false;
			ret = max77779_charger_apply_mode(chg);
			if (ret) {
				chg->held = was;
				chg->otg_left = was_left;
				return ret;
			}
		}
		chg->held = hold;
		chg->discharging = discharge;
		chg->behaviour = val->intval;
		if (was_discharging && !discharge) {
			ret = max77779_charger_apply_ilim(chg);
			if (ret)
				dev_err_ratelimited(chg->dev,
						    "failed to re-apply input current limit: %d\n",
						    ret);
		}
	}

	power_supply_changed(chg->psy);
	return 0;
}

static int max77779_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const enum power_supply_property max77779_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc max77779_charger_desc = {
	.name = "max77779-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP),
	.properties = max77779_charger_props,
	.num_properties = ARRAY_SIZE(max77779_charger_props),
	.get_property = max77779_charger_get_property,
	.set_property = max77779_charger_set_property,
	.property_is_writeable = max77779_charger_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
};

/*
 * VBUS for a device on the USB-C port, from an external boost (the Pixel 9a's
 * RT9470): the charger is put in standby first and then the boost is enabled,
 * as Google's ext-otg-only use case does. That order is why the boost is
 * enabled from here and is not this regulator's supply: a supply is enabled
 * before the regulator's own enable op runs, which would put the boost on
 * CHGIN with the charger still charging. The charger's own boost mode (0xa)
 * is not used: nothing here has run it.
 */
static int max77779_charger_otg_enable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	unsigned int v;
	int ret;

	if (!chg->boost)
		return -EOPNOTSUPP;

	guard(mutex)(&chg->lock);
	if (chg->discharging)
		return -EBUSY;
	/* An input on CHGIN or on the wireless WCIN: don't boost into it. */
	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
	if (ret)
		return ret;
	if (v & MAX77779_INPUT_OK)
		return -EBUSY;

	ret = max77779_charger_set_mode(chg, MAX77779_MODE_OFF);
	if (ret)
		return ret;

	ret = regulator_enable(chg->boost);
	if (ret) {
		max77779_charger_set_mode(chg, max77779_charger_wanted_mode(chg));
		return ret;
	}
	WRITE_ONCE(chg->otg, true);
	/* A new session: the mode is otg_disable()'s to put back now. */
	chg->otg_left = false;
	/* online and status follow chg->otg */
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_disable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	guard(mutex)(&chg->lock);
	ret = regulator_disable(chg->boost);
	if (ret)
		return ret;
	ret = max77779_charger_set_mode(chg, max77779_charger_wanted_mode(chg));
	if (ret)
		return ret;
	WRITE_ONCE(chg->otg, false);
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_is_enabled(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);
	return chg->otg;
}

static const struct regulator_ops max77779_charger_otg_ops = {
	.enable = max77779_charger_otg_enable,
	.disable = max77779_charger_otg_disable,
	.is_enabled = max77779_charger_otg_is_enabled,
};

static const struct regulator_desc max77779_charger_otg_desc = {
	.name = "chgin-otg",
	.of_match = "chgin-otg-regulator",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77779_charger_otg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

/*
 * Standby found at probe is an OTG session that a reset cut short (see
 * probe). Go back to charging and buck, as otg_disable() would have, but only
 * once CHGIN and WCIN show no input: the external boost can outlive the reset
 * and go on driving CHGIN until its own watchdog stops it, and charging is
 * not turned on into the phone's own boost. Once MAX77779_OTG_LEFT_MS have
 * passed the boost is off whatever it was doing, so an input still there is
 * a charger, and charging it is.
 */
static void max77779_charger_end_left_otg(struct max77779_charger *chg,
					  bool input)
{
	guard(mutex)(&chg->lock);
	if (!chg->otg_left)
		return;
	if (input && time_before(jiffies, chg->otg_left_until))
		return;
	/* A failed write is tried again at the next poll. */
	if (max77779_charger_set_mode(chg, max77779_charger_wanted_mode(chg)))
		return;
	chg->otg_left = false;
	dev_info(chg->dev,
		 "back to charging and buck after the OTG session a reset cut short: %s\n",
		 input ? "the boost's time is up, the input is a charger" :
			 "no input on CHGIN");
	power_supply_changed(chg->psy);
}

/*
 * Drop volatile force-discharge back to auto below the capacity floor,
 * outside the safe temperature window, or when battery telemetry is missing.
 */
static void max77779_charger_force_discharge_guard(struct max77779_charger *chg)
{
	const char *reason = NULL;
	int cap = 0, decic = 0;
	bool active;
	int ret;

	scoped_guard(mutex, &chg->lock)
		active = chg->discharging;
	if (!active)
		return;

	ret = max77779_charger_read_battery_state(&cap, &decic);
	if (ret)
		reason = "battery telemetry unavailable";
	else if (cap < MAX77779_FORCE_DISCHARGE_MIN_CAP)
		reason = "capacity below 20% floor";
	else if (!max77779_charger_temp_safe(chg, decic))
		reason = "battery outside safe temperature window";

	scoped_guard(mutex, &chg->lock) {
		if (!chg->discharging)
			return;
		if (!reason && chg->guard_inhibit)
			reason = "temperature guard inhibited charging";
		if (!reason)
			return;
		if (!chg->otg && !chg->otg_left) {
			unsigned int mode = (chg->guard_inhibit ||
					     chg->stop_inhibit) ?
					    MAX77779_MODE_BUCK :
					    MAX77779_MODE_CHG_BUCK;

			if (max77779_charger_set_force_discharge(chg, false,
								 mode))
				return;
		} else {
			bool sel = chg->saved_valid ? chg->saved_chgin_sel : true;

			if (max77779_charger_set_chgin_sel(chg, sel))
				return;
			chg->saved_valid = false;
		}
		chg->discharging = false;
		chg->held = false;
		chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		ret = max77779_charger_apply_ilim(chg);
		if (ret)
			dev_err_ratelimited(chg->dev,
					    "failed to re-apply input current limit: %d\n",
					    ret);
	}
	dev_warn_ratelimited(chg->dev,
			     "force-discharge ended, returning to auto: %s\n",
			     reason);
	power_supply_changed(chg->psy);
}

/* Tell the gauge and userspace when the input or the charge state changes. */
static void max77779_charger_poll(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger, poll);
	unsigned int ok = 0, dtls = 0, dtls00 = 0, now;
	bool discharging;

	max77779_charger_force_discharge_guard(chg);
	scoped_guard(mutex, &chg->lock) {
		discharging = chg->discharging;
		max77779_charger_pet_wdt(chg);
	}

	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls)) {
		if (READ_ONCE(chg->otg_left))
			max77779_charger_end_left_otg(chg,
						      ok & MAX77779_INPUT_OK);
		now = (ok & MAX77779_INPUT_OK) << 8 |
		      FIELD_GET(MAX77779_CHG_DTLS, dtls);
		if (discharging &&
		    !regmap_read(chg->map, MAX77779_CHG_DETAILS_00, &dtls00))
			now |= (dtls00 & (MAX77779_CHGIN_DTLS | MAX77779_WCIN_DTLS)) << 16;
		if (now != chg->last) {
			chg->last = now;
			power_supply_changed(chg->psy);
		}
	}

	queue_delayed_work(system_freezable_wq, &chg->poll,
			   msecs_to_jiffies(MAX77779_POLL_MS));
}

static int guard_classify(const struct max77779_guard_table *tbl, int decic)
{
	int i;

	if (decic < tbl->temp_decic[0] || decic >= tbl->temp_decic[tbl->nbands])
		return -1;
	for (i = 0; i < tbl->nbands - 1; i++)
		if (decic < tbl->temp_decic[i + 1])
			break;
	return i;
}

/* Charging allowed in a band, for comparing how restrictive two bands are */
static unsigned int guard_band_score(const struct max77779_guard_table *tbl,
				     int band)
{
	return band < 0 ? 0 : tbl->cc_pct[band][0];
}

/*
 * Move to a more restrictive band at once; to a less restrictive one only
 * when the temperature is GUARD_HYST_DECIC inside it on both sides.
 */
static int guard_next_band(const struct max77779_guard_table *tbl, int cur,
			   int decic)
{
	int band = guard_classify(tbl, decic);

	/* First reading (cur -2): take it as it is */
	if (cur < -1 || band == cur ||
	    guard_band_score(tbl, band) < guard_band_score(tbl, cur))
		return band;
	if (guard_classify(tbl, decic - GUARD_HYST_DECIC) == band &&
	    guard_classify(tbl, decic + GUARD_HYST_DECIC) == band)
		return band;
	return cur;
}

/* Highest tier of a band that may charge at all */
static int guard_top_tier(const struct max77779_guard_table *tbl, int band)
{
	int t;

	for (t = tbl->ntiers - 1; t > 0; t--)
		if (tbl->cc_pct[band][t])
			break;
	return t;
}

static int guard_read(int *decic, int *uv)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (!ret) {
		*decic = val.intval;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&val);
		*uv = val.intval;
	}
	power_supply_put(psy);

	return ret;
}

static int guard_set_inhibit(struct max77779_charger *chg, bool inhibit)
{
	bool was;
	int ret;

	scoped_guard(mutex, &chg->lock) {
		was = chg->guard_inhibit;
		chg->guard_inhibit = inhibit;
		ret = max77779_charger_apply_mode(chg);
		if (ret)
			chg->guard_inhibit = was;
	}
	if (!ret && was != inhibit)
		power_supply_changed(chg->psy);

	return ret;
}

/* Remember what the charger was found with, to put it back at the end */
static int guard_start(struct max77779_charger *chg)
{
	unsigned int cv, cc;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_04, &cv);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &cc);
	if (ret)
		return ret;

	chg->found_cv = FIELD_GET(MAX77779_CHG_CV_PRM, cv);
	chg->found_cc = FIELD_GET(MAX77779_CHGCC, cc);
	chg->guard_active = true;
	chg->guard_band = -2;
	chg->guard_tier = 0;
	chg->guard_no_reading = false;
	dev_info(chg->dev,
		 "temperature guard on (%s); found float %d mV, charge %d uA\n",
		 guard_psy, max77779_charger_cv_to_uv(chg->found_cv) / 1000,
		 max77779_charger_cc_to_ua(chg->found_cc));

	return 0;
}

/*
 * Back to the float voltage and current found, charging allowed. Also runs
 * once the power supply is gone, so it tells nobody.
 */
static void guard_release(struct max77779_charger *chg)
{
	int ret;

	if (!chg->guard_active)
		return;

	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_04,
				 MAX77779_CHG_CV_PRM,
				 FIELD_PREP(MAX77779_CHG_CV_PRM, chg->found_cv));
	if (!ret)
		ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_02,
					 MAX77779_CHGCC,
					 FIELD_PREP(MAX77779_CHGCC, chg->found_cc));
	scoped_guard(mutex, &chg->lock) {
		chg->guard_inhibit = false;
		if (!ret)
			ret = max77779_charger_apply_mode(chg);
	}
	if (ret)
		dev_err(chg->dev,
			"temperature guard: failed to put the charger back: %d\n",
			ret);
	chg->guard_active = false;
	dev_info(chg->dev, "temperature guard off\n");
}

static int max77779_charger_stop_read_soc(int *soc)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(guard_psy);
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val);
	power_supply_put(psy);
	if (!ret)
		*soc = val.intval;
	return ret;
}

static void max77779_charger_stop_work(struct max77779_charger *chg)
{
	int end, soc = -1, resume;
	bool stopped, was;
	int ret = 0;

	scoped_guard(mutex, &chg->lock) {
		end = chg->end_threshold;
		was = chg->stop_inhibit;
	}

	stopped = was;
	if (end >= 100) {
		stopped = false;
	} else if (!max77779_charger_stop_read_soc(&soc)) {
		if (!stopped) {
			stopped = soc >= end;
		} else {
			resume = max(end - MAX77779_STOP_RESUME_GAP, 0);
			stopped = soc > resume;
		}
	}

	if (stopped == was)
		return;

	scoped_guard(mutex, &chg->lock) {
		if (chg->end_threshold >= 100)
			stopped = false;
		if (stopped == chg->stop_inhibit)
			return;
		WRITE_ONCE(chg->stop_inhibit, stopped);
		ret = max77779_charger_apply_mode(chg);
		if (ret)
			WRITE_ONCE(chg->stop_inhibit, was);
	}

	if (!ret) {
		if (soc >= 0)
			dev_info(chg->dev, "charge %s at %d %%\n",
				 stopped ? "stopped" : "resumed", soc);
		else
			dev_info(chg->dev, "charge resumed: no limit\n");
		power_supply_changed(chg->psy);
	}
}

static void max77779_charger_guard(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     guard_work);
	const struct max77779_guard_table *tbl = chg->guard_table;
	int decic = 0, uv = 0, band, tier, top, ret;
	unsigned int next_ms = GUARD_PERIOD_MS;
	unsigned int ok;
	u32 fv, cc;

	max77779_charger_stop_work(chg);

	if (!temp_guard || !tbl) {
		if (temp_guard && !chg->guard_warned) {
			chg->guard_warned = true;
			dev_warn(chg->dev,
				 "temp_guard: no charging table for this board, the charger keeps its own settings\n");
		}
		if (chg->guard_active) {
			guard_release(chg);
			power_supply_changed(chg->psy);
		}
		goto out;
	}

	if (!chg->guard_active && guard_start(chg)) {
		next_ms = GUARD_RETRY_MS;
		goto out;
	}

	/*
	 * No reading, no charging. A missing reading is usually the gauge
	 * still starting, so look again soon instead of a guard period later.
	 * The band and tier stay as they are, so the next reading still has
	 * to clear the hysteresis of the band the guard was in; a guard that
	 * never had a reading takes the first one as it is. The warning is
	 * once per run of missing readings, and none before the first.
	 */
	if (guard_read(&decic, &uv)) {
		if (chg->guard_band != -2 && !chg->guard_no_reading)
			dev_warn(chg->dev, "no reading from %s: charging inhibited\n",
				 guard_psy);
		chg->guard_no_reading = true;
		guard_set_inhibit(chg, true);
		next_ms = GUARD_RETRY_MS;
		goto out;
	}
	chg->guard_no_reading = false;

	band = guard_next_band(tbl, chg->guard_band, decic);
	if (band < 0) {
		if (chg->guard_band != -1)
			dev_info(chg->dev, "battery %s%d.%d C: charging inhibited\n",
				 decic < 0 ? "-" : "", abs(decic) / 10,
				 abs(decic) % 10);
		/* Kept even if the write fails, for the hysteresis back in */
		chg->guard_band = -1;
		if (guard_set_inhibit(chg, true)) {
			dev_err_ratelimited(chg->dev,
					    "temperature guard: failed to inhibit charging\n");
			next_ms = GUARD_RETRY_MS;
		}
		goto out;
	}

	/*
	 * Tiers only rise, as the voltage does while charging, until the band
	 * changes or the source goes away.
	 */
	tier = chg->guard_tier;
	if (band != chg->guard_band ||
	    (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	     !(ok & MAX77779_INPUT_OK)))
		tier = 0;
	top = guard_top_tier(tbl, band);
	while (tier < top && uv >= tbl->cv_uv[tier])
		tier++;
	tier = min(tier, top);

	fv = tbl->cv_uv[top];
	cc = div_u64((u64)tbl->design_uah * tbl->cc_pct[band][tier], 100);
	cc = min(cc, tbl->cc_max_ua);

	if (band != chg->guard_band || tier != chg->guard_tier)
		dev_info(chg->dev,
			 "battery %d.%d C, %d mV: band %d-%d C, float %u mV, charge %u uA\n",
			 decic / 10, decic % 10, uv / 1000,
			 tbl->temp_decic[band] / 10,
			 tbl->temp_decic[band + 1] / 10, fv / 1000, cc);

	ret = max77779_charger_set_fv(chg, fv);
	if (!ret)
		ret = max77779_charger_set_cc(chg, cc);
	if (!ret)
		ret = guard_set_inhibit(chg, false);
	/*
	 * The band and tier are kept even if a write fails, for the
	 * hysteresis; every look writes them again.
	 */
	chg->guard_band = band;
	chg->guard_tier = tier;
	if (ret) {
		dev_err_ratelimited(chg->dev,
				    "temperature guard: failed to set float %u mV, charge %u uA: %d\n",
				    fv / 1000, cc, ret);
		next_ms = GUARD_RETRY_MS;
	}
out:
	queue_delayed_work(system_freezable_wq, &chg->guard_work,
			   msecs_to_jiffies(next_ms));
}

/* The input current limit as the charger was found, its own choice included */
static void source_release(struct max77779_charger *chg)
{
	if (!chg->source_active)
		return;

	if (regmap_write(chg->map, MAX77779_CHG_CNFG_09, chg->found_cnfg_09))
		dev_err(chg->dev, "failed to put the input current limit back\n");
	chg->source_active = false;
	chg->source_ua = 0;
}

static void max77779_charger_source(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger,
			     source_work);
	union power_supply_propval max = {}, online = {};
	struct power_supply *psy;
	unsigned int ua = 0;
	int ret;

	psy = power_supply_get_by_name(chg->source_psy);
	if (!psy)
		return;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &max);
	if (!ret)
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE,
						&online);
	power_supply_put(psy);
	if (ret)
		goto retry;

	if (online.intval && max.intval >= 100000)
		ua = min(max.intval, SOURCE_ILIM_MAX_UA);

	scoped_guard(mutex, &chg->lock) {
		unsigned int prev_ua;

		if (ua == chg->source_ua && !chg->source_pending)
			return;

		prev_ua = chg->source_ua;
		chg->source_ua = ua;
		if (chg->discharging) {
			chg->source_pending = true;
			return;
		}
		ret = max77779_charger_apply_ilim(chg);
		if (ret)
			chg->source_ua = prev_ua;
	}
	if (ret)
		goto retry;
	if (!ua)
		dev_info(chg->dev,
			 "the source advertises no current: input limit as found\n");
	else
		dev_info(chg->dev, "the source advertises %d uA: input limit %u uA\n",
			 max.intval, ua);
	power_supply_changed(chg->psy);
	return;

retry:
	dev_err_ratelimited(chg->dev, "failed to follow the source: %d\n", ret);
	queue_delayed_work(system_freezable_wq, &chg->source_work,
			   msecs_to_jiffies(SOURCE_RETRY_MS));
}

static bool max77779_charger_is_source(struct power_supply *psy)
{
	return strstarts(psy->desc->name, SOURCE_PSY_PREFIX);
}

static int max77779_charger_psy_changed(struct notifier_block *nb,
					unsigned long evt, void *data)
{
	struct max77779_charger *chg =
		container_of(nb, struct max77779_charger, nb);
	struct power_supply *psy = data;

	if (evt != PSY_EVENT_PROP_CHANGED || !max77779_charger_is_source(psy))
		return NOTIFY_OK;

	/* One port, one source: its name never changes once it is known */
	if (!chg->source_psy[0])
		strscpy(chg->source_psy, psy->desc->name);
	mod_delayed_work(system_freezable_wq, &chg->source_work, 0);

	return NOTIFY_OK;
}

/* A source that is already there when the driver starts */
static int max77779_charger_find_source(struct power_supply *psy, void *data)
{
	struct max77779_charger *chg = data;

	if (!max77779_charger_is_source(psy))
		return 0;
	strscpy(chg->source_psy, psy->desc->name);
	return 1;
}

static void max77779_charger_unreg_notifier(void *data)
{
	struct max77779_charger *chg = data;

	power_supply_unreg_notifier(&chg->nb);
}

static ssize_t chgin_suspend_diag_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct max77779_charger *chg = dev_get_drvdata(dev);
	unsigned int c0 = 0, c12 = 0, c15 = 0, d0 = 0, d1 = 0, ok = 0;
	int ret;

	if (!chg)
		return -ENODEV;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00, &c0);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_12, &c12);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_15, &c15);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_00, &d0);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &d1);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);
	return sysfs_emit(buf,
			  "cnfg_00=0x%02x cnfg_12=0x%02x cnfg_15=0x%02x details_00=0x%02x details_01=0x%02x int_ok=0x%02x chginsel=%d wdten=%d mode=0x%x suspended=%d allowed=%d saved_valid=%d saved_chginsel=%d saved_mode=0x%x saved_wdten=%d wdt_pets=%u writes=%u\n",
			  c0, c12, c15, d0, d1, ok,
			  !!(c12 & MAX77779_CHG_CNFG_12_CHGINSEL),
			  !!(c15 & MAX77779_CHG_CNFG_15_WDTEN_MASK),
			  (unsigned int)FIELD_GET(MAX77779_MODE, c0),
			  chg->discharging, chgin_suspend_allow,
			  chg->saved_valid, chg->saved_chgin_sel,
			  chg->saved_mode, chg->saved_wdten,
			  chg->wdt_pets, chg->chgin_writes);
}
static DEVICE_ATTR_RO(chgin_suspend_diag);

static struct attribute *max77779_charger_diag_attrs[] = {
	&dev_attr_chgin_suspend_diag.attr,
	NULL
};

static const struct attribute_group max77779_charger_diag_group = {
	.attrs = max77779_charger_diag_attrs,
};

/*
 * Leave the charger charging under the settings it was found with. The
 * guard's and the source's work is stopped by now.
 */
static void max77779_charger_restore(void *data)
{
	struct max77779_charger *chg = data;
	bool restore_sel = chg->saved_valid ? chg->saved_chgin_sel : true;
	unsigned int restore_mode = chg->saved_valid ? chg->saved_mode :
						       MAX77779_MODE_CHG_BUCK;

	if (chg->discharging || chg->saved_valid)
		max77779_charger_set_chgin_sel(chg, restore_sel);
	source_release(chg);
	guard_release(chg);
	if (chg->otg)
		regulator_disable(chg->boost);
	if (chg->held || chg->discharging || chg->saved_valid ||
	    chg->stop_inhibit || chg->otg || chg->otg_left)
		max77779_charger_set_mode(chg, restore_mode);
	chg->discharging = false;
	chg->saved_valid = false;
	WRITE_ONCE(chg->stop_inhibit, false);
}

static void max77779_charger_cancel_work(void *data)
{
	struct max77779_charger *chg = data;

	scoped_guard(mutex, &chg->lock)
		chg->work_ready = false;
	cancel_delayed_work_sync(&chg->source_work);
	cancel_delayed_work_sync(&chg->guard_work);
	cancel_delayed_work_sync(&chg->poll);
}

int max77779_charger_probe(struct device *dev, struct regmap *map)
{
	struct power_supply_config cfg = {};
	struct regulator_config rcfg = {};
	struct regulator_dev *rdev;
	struct max77779_charger *chg;
	unsigned int mode, cnfg12 = 0, cnfg15 = 0;
	bool chgin_sel = true;
	int cnfg12_ret, cnfg15_ret;
	int ret, i;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->map = map;
	dev_set_drvdata(dev, chg);
	chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg->end_threshold = 100;
	chg->last = ~0U;
	INIT_DELAYED_WORK(&chg->poll, max77779_charger_poll);
	INIT_DELAYED_WORK(&chg->guard_work, max77779_charger_guard);
	INIT_DELAYED_WORK(&chg->source_work, max77779_charger_source);
	for (i = 0; i < ARRAY_SIZE(max77779_guard_tables); i++)
		if (of_machine_is_compatible(max77779_guard_tables[i].machine))
			chg->guard_table = &max77779_guard_tables[i];

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00, &mode);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the mode\n");
	/*
	 * An inhibit survives a warm reboot (the PMIC stays powered): start
	 * from the mode found, so auto restores charging. Leaving inhibit
	 * always goes back to charging and buck.
	 */
	mode = FIELD_GET(MAX77779_MODE, mode);
	if (mode == MAX77779_MODE_BUCK) {
		chg->held = true;
		chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (mode == MAX77779_MODE_OFF) {
		/*
		 * Standby is what otg_enable() leaves while the boost sources
		 * VBUS, and like an inhibit it survives a warm reset. A reset
		 * that skipped .shutdown with VBUS out ends up here, and
		 * nothing else would write the mode again: no charging from
		 * anything plugged in later, until a cold power-off. So it is
		 * taken for an OTG session cut short, and the poll ends it
		 * (max77779_charger_end_left_otg()).
		 */
		chg->otg_left = true;
		chg->otg_left_until = jiffies +
				      msecs_to_jiffies(MAX77779_OTG_LEFT_MS);
		dev_warn(dev,
			 "found in standby, as a reset during an OTG session leaves it: charging again once CHGIN has no input, or after %u s, the longest an external boost can still be driving it\n",
			 MAX77779_OTG_LEFT_MS / 1000);
	} else if (mode != MAX77779_MODE_CHG_BUCK) {
		dev_warn(dev, "found in mode %#x, not charging and buck\n", mode);
	}

	cnfg12_ret = regmap_read(chg->map, MAX77779_CHG_CNFG_12, &cnfg12);
	if (!cnfg12_ret) {
		chgin_sel = !!(cnfg12 & MAX77779_CHG_CNFG_12_CHGINSEL);
		if (!chgin_sel) {
			if (chgin_suspend_allow) {
				dev_warn(dev,
					 "found with CHGIN input suspended; re-enabling CHGINSEL\n");
				max77779_charger_set_chgin_sel(chg, true);
			} else {
				dev_warn(dev,
					 "found with CHGIN input suspended (read-only mode; leaving unchanged)\n");
			}
		}
	}

	cnfg15_ret = regmap_read(chg->map, MAX77779_CHG_CNFG_15, &cnfg15);
	if (!cnfg15_ret && (cnfg15 & MAX77779_CHG_CNFG_15_WDTEN_MASK)) {
		chg->wdt_enabled = true;
		if (chgin_suspend_allow)
			max77779_charger_pet_wdt(chg);
	}

	if (!cnfg12_ret && !cnfg15_ret)
		dev_info(dev,
			 "charger initialized: mode=%#x chginsel=%u wdten=%u%s\n",
			 mode, chgin_sel, chg->wdt_enabled,
			 chg->wdt_enabled ? " (petting every 10 s)" : "");
	else
		dev_warn(dev,
			 "charger initialized: mode=%#x cnfg12_err=%d cnfg15_err=%d\n",
			 mode, cnfg12_ret, cnfg15_ret);

	chg->boost = devm_regulator_get_optional(dev, "otg-boost");
	if (IS_ERR(chg->boost)) {
		if (PTR_ERR(chg->boost) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(chg->boost),
					     "failed to get the OTG boost\n");
		chg->boost = NULL;
	}

	/*
	 * Unwound in reverse: the VBUS regulator gone, work stopped, supply
	 * gone, then the boost off and charging back, and only then the boost
	 * put.
	 */
	ret = devm_add_action_or_reset(dev, max77779_charger_restore, chg);
	if (ret)
		return ret;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77779_charger_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register the power supply\n");

	ret = devm_add_action_or_reset(dev, max77779_charger_cancel_work, chg);
	if (ret)
		return ret;

	rcfg.dev = dev;
	rcfg.driver_data = chg;
	rdev = devm_regulator_register(dev, &max77779_charger_otg_desc, &rcfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register the OTG regulator\n");

	/*
	 * Use devm_device_add_groups so diagnostics live on the transport
	 * device (/sys/bus/{spmi,i2c}/devices/.../chgin_suspend_diag) without
	 * changing power_supply ABI.
	 */
	ret = devm_device_add_group(dev, &max77779_charger_diag_group);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add diagnostics sysfs group\n");

	scoped_guard(mutex, &chg->lock)
		chg->work_ready = true;
	queue_delayed_work(system_freezable_wq, &chg->poll, 0);
	queue_delayed_work(system_freezable_wq, &chg->guard_work, 0);
	if (!follow_source)
		return 0;

	/*
	 * The notifier goes first on unwind, then the work it queues is
	 * stopped. The power supply class is up: the supply above is in it.
	 */
	chg->nb.notifier_call = max77779_charger_psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the notifier\n");
	ret = devm_add_action_or_reset(dev, max77779_charger_unreg_notifier, chg);
	if (ret)
		return ret;
	if (power_supply_for_each_psy(chg, max77779_charger_find_source))
		mod_delayed_work(system_freezable_wq, &chg->source_work, 0);
	return 0;
}
EXPORT_SYMBOL_GPL(max77779_charger_probe);

/*
 * Don't let an inhibit or the guard's settings outlive the system: reboot
 * with charging on, as the charger was found.
 */
void max77779_charger_shutdown(struct device *dev)
{
	struct max77779_charger *chg = dev_get_drvdata(dev);

	if (!chg)
		return;
	if (chg->nb.notifier_call)
		power_supply_unreg_notifier(&chg->nb);
	max77779_charger_cancel_work(chg);
	max77779_charger_restore(chg);
}
EXPORT_SYMBOL_GPL(max77779_charger_shutdown);

MODULE_DESCRIPTION("Maxim MAX77779 battery charger status, charge inhibit and temperature guard");
MODULE_LICENSE("GPL");
