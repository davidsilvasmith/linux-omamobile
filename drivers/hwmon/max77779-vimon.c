// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 BATTVIMON SPMI hardware monitoring driver
 *
 * Clean-room implementation providing read-only register inspection,
 * standard hwmon voltage/current/power channels, and bounded opt-in
 * single-shot waveform capture over Malibu SPMI.
 *
 * Copyright (C) 2026 David Smith <dave@davidsilvasmith.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/sysfs.h>
#include <linux/types.h>

/* Functional, interrupt, and control registers */
#define MAX77779_BVIM_INT_STS			0x00
#define MAX77779_BVIM_INT_STS_SAMPLES_RDY	BIT(0)

#define MAX77779_BVIM_MASK			0x01
#define MAX77779_BVIM_MASK_SAMPLES_RDY		BIT(0)

#define MAX77779_BVIM_CTRL			0x10
#define MAX77779_BVIM_CTRL_TRIG			BIT(0)

/* Configuration, trigger, status, and pointer registers */
#define MAX77779_BVIM_CFG			0x60
#define MAX77779_BVIM_CFG_SMPL_N_MASK		GENMASK(7, 0)
#define MAX77779_BVIM_CFG_SMPL_M_MASK		GENMASK(10, 8)
#define MAX77779_BVIM_CFG_CNT_RUN		BIT(11)
#define MAX77779_BVIM_CFG_TOP_FAULT_STOP	BIT(14)
#define MAX77779_BVIM_CFG_VIOAOK_STOP		BIT(15)

#define MAX77779_BVIM_SMPL_MATH			0x61
#define MAX77779_BVIM_SMPL_MATH_AVG		BIT(0)
#define MAX77779_BVIM_SMPL_MATH_MASK		GENMASK(2, 0)

#define MAX77779_BVIM_TRIG			0x62
#define MAX77779_BVIM_TRIG_NOW			BIT(0)

#define MAX77779_BVIM_TR			0x63
/* Registers 0x64..0x6b hold protection/trigger thresholds (read-only here) */
#define MAX77779_BVIM_TH_FIRST			0x64
#define MAX77779_BVIM_TH_LAST			0x6b

#define MAX77779_BVIM_STS			0x6c
#define MAX77779_BVIM_STS_OSC_MASK		GENMASK(8, 0)
#define MAX77779_BVIM_STS_TR_MASK		GENMASK(10, 9)
#define MAX77779_BVIM_STS_STOPPED		BIT(11)

#define MAX77779_BVIM_RS			0x6d
#define MAX77779_BVIM_RS_RSC_MASK		GENMASK(8, 0)
#define MAX77779_BVIM_RS_RTS_MASK		GENMASK(12, 9)

#define MAX77779_BVIM_RLAP			0x6e
#define MAX77779_BVIM_RFAP			0x6f
#define MAX77779_BVIM_ADDR_MASK			GENMASK(8, 0)

#define MAX77779_BVIM_PAGE_CTRL			0x70
#define MAX77779_BVIM_PAGE_MASK			GENMASK(1, 0)

/* Paged waveform buffer (0x80..0xff) */
#define MAX77779_BVIM_BUF_BASE			0x80
#define MAX77779_BVIM_BUF_END			0xff
#define MAX77779_BVIM_PAGE_CNT			4
#define MAX77779_BVIM_PAGE_ENTRIES		0x80
#define MAX77779_BVIM_LAST_PAGE_ENTRIES		0x70
#define MAX77779_BVIM_TOTAL_ENTRIES		((3 * MAX77779_BVIM_PAGE_ENTRIES) + \
						 MAX77779_BVIM_LAST_PAGE_ENTRIES)

/* Malibu SPMI extended read ceiling is 16 bytes (8 x 16-bit entries) */
#define MAX77779_BVIM_MAX_CHUNK_BYTES		16
#define MAX77779_BVIM_MAX_CHUNK_WORDS		(MAX77779_BVIM_MAX_CHUNK_BYTES / sizeof(u16))

#define MAX77779_BVIM_CAPTURE_SMPL_N		16
#define MAX77779_BVIM_CAPTURE_MAX_PAIRS		64
#define MAX77779_BVIM_CAPTURE_ENTRIES		(MAX77779_BVIM_CAPTURE_MAX_PAIRS * 2)
#define MAX77779_BVIM_ARM_SILENT_MIN_US		10000
#define MAX77779_BVIM_ARM_SILENT_MAX_US		12000
#define MAX77779_BVIM_STAGE1_TIMEOUT_US		750000
#define MAX77779_BVIM_STAGE1_GRACE_MS		350
#define MAX77779_BVIM_STAGE2_SILENT_MS		350
#define MAX77779_BVIM_STAGE2_POLL_US		400000
#define MAX77779_BVIM_CAPTURE_POLL_US		10000
#define MAX77779_BVIM_SETTLE_MIN_US		2000
#define MAX77779_BVIM_SETTLE_MAX_US		3000

/* Fixed hardware scaling factors (per 16-bit LE sample) */
#define MAX77779_BVIM_NV_PER_LSB		78122ULL
#define MAX77779_BVIM_NA_PER_LSB		781250LL

struct max77779_vimon_saved_regs {
	unsigned int ctrl;
	unsigned int mask;
	unsigned int cfg;
	unsigned int smpl_math;
	unsigned int trig;
	unsigned int page;
};

struct max77779_vimon_capture_diag {
	bool valid;
	int err;
	unsigned int elapsed_ms;
	unsigned int pre_sts;
	unsigned int pre_rs;
	unsigned int pre_smpl_math;
	unsigned int pre_rfap;
	unsigned int pre_rlap;
	unsigned int int_sts;
	unsigned int mask;
	unsigned int ctrl;
	unsigned int cfg;
	unsigned int smpl_math;
	unsigned int trig;
	unsigned int sts;
	unsigned int rs;
	unsigned int rfap;
	unsigned int rlap;
	int delta_osc;
	int delta_rsc;
	unsigned int stage_used;
	bool pre_buf_valid;
	u16 pre_buf_v0;
	u16 pre_buf_i0;
	unsigned int s1_int_sts;
	unsigned int s1_sts;
	unsigned int s1_rs;
	unsigned int s2_int_sts;
	unsigned int s2_sts;
	unsigned int s2_rs;
};

struct max77779_vimon {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* Serializes register access and waveform state */
	struct max77779_vimon_saved_regs saved;
	struct max77779_vimon_capture_diag diag;
	bool regs_dirty;
	bool has_sample;
	u16 samples[MAX77779_BVIM_CAPTURE_ENTRIES];
	u16 sample_pairs;
	u16 last_rfap;
	u16 last_rlap;
	u16 last_rs;
	u16 last_sts;
	u32 last_v_uv;
	s32 last_i_ua;
	s64 last_p_uw;
};

static bool max77779_vimon_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX77779_BVIM_INT_STS:
	case MAX77779_BVIM_MASK:
	case MAX77779_BVIM_CTRL:
	case MAX77779_BVIM_CFG ... MAX77779_BVIM_PAGE_CTRL:
	case MAX77779_BVIM_BUF_BASE ... MAX77779_BVIM_BUF_END:
		return true;
	default:
		return false;
	}
}

static bool max77779_vimon_writeable_reg(struct device *dev, unsigned int reg)
{
	/*
	 * Protection and trigger threshold registers (0x64..0x6b) and status
	 * pointers (0x6c..0x6f) are intentionally excluded so this driver
	 * can never alter BATOILO/SYSUVLO shutdown behavior.
	 */
	switch (reg) {
	case MAX77779_BVIM_INT_STS:
	case MAX77779_BVIM_MASK:
	case MAX77779_BVIM_CTRL:
	case MAX77779_BVIM_CFG:
	case MAX77779_BVIM_SMPL_MATH:
	case MAX77779_BVIM_TRIG:
	case MAX77779_BVIM_PAGE_CTRL:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config max77779_vimon_regmap_cfg = {
	.reg_bits = 16,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
	.max_register = MAX77779_BVIM_BUF_END,
	.readable_reg = max77779_vimon_readable_reg,
	.writeable_reg = max77779_vimon_writeable_reg,
	.cache_type = REGCACHE_NONE,
};

static u32 max77779_vimon_raw_to_uv(u16 raw_v)
{
	return div_u64((u64)raw_v * MAX77779_BVIM_NV_PER_LSB + 500ULL, 1000ULL);
}

static s32 max77779_vimon_raw_to_ua(u16 raw_i)
{
	s64 na = (s64)(s16)raw_i * MAX77779_BVIM_NA_PER_LSB;

	return (s32)div_s64(na + (na >= 0 ? 500LL : -500LL), 1000LL);
}

static unsigned int max77779_vimon_page_limit(unsigned int page)
{
	if (page == MAX77779_BVIM_PAGE_CNT - 1)
		return MAX77779_BVIM_LAST_PAGE_ENTRIES;
	return MAX77779_BVIM_PAGE_ENTRIES;
}

/*
 * Read 16-bit LE waveform entries across the 4-page circular buffer using
 * explicit <= 16-byte (<= 8-word) regmap_raw_read() chunks. Keeping each
 * transfer at most 16 bytes satisfies Malibu SPMI's EXT_READ ceiling and
 * ensures regmap_spmi_ext_read() never loops across chunks with byte-stride
 * drift. The 496-entry buffer wraps from page 3 entry 0x6f (0x1ef) to page 0
 * entry 0x00 (0x000).
 */
static int max77779_vimon_read_buf_chunked(struct max77779_vimon *data,
					   unsigned int start_entry,
					   u16 *dst, unsigned int entry_count)
{
	unsigned int entry = start_entry;
	unsigned int remaining = entry_count;
	unsigned int active_page = MAX77779_BVIM_PAGE_CNT;
	__le16 chunk[MAX77779_BVIM_MAX_CHUNK_WORDS];
	int ret;

	if (!entry_count)
		return 0;
	if (start_entry >= MAX77779_BVIM_TOTAL_ENTRIES ||
	    entry_count > MAX77779_BVIM_TOTAL_ENTRIES)
		return -EINVAL;

	while (remaining) {
		unsigned int page = (entry / MAX77779_BVIM_PAGE_ENTRIES) &
				    MAX77779_BVIM_PAGE_MASK;
		unsigned int off = entry % MAX77779_BVIM_PAGE_ENTRIES;
		unsigned int limit = max77779_vimon_page_limit(page);
		unsigned int avail;
		unsigned int words;
		unsigned int i;

		if (off >= limit)
			return -EINVAL;

		if (page != active_page) {
			ret = regmap_write(data->regmap, MAX77779_BVIM_PAGE_CTRL,
					   page);
			if (ret)
				return ret;
			active_page = page;
		}

		avail = limit - off;
		words = min3(remaining, avail,
			     (unsigned int)MAX77779_BVIM_MAX_CHUNK_WORDS);

		ret = regmap_raw_read(data->regmap, MAX77779_BVIM_BUF_BASE + off,
				      chunk, words * sizeof(__le16));
		if (ret)
			return ret;

		for (i = 0; i < words; i++)
			dst[i] = le16_to_cpu(chunk[i]);

		dst += words;
		entry = (entry + words) % MAX77779_BVIM_TOTAL_ENTRIES;
		remaining -= words;
	}

	return 0;
}

static int max77779_vimon_drain_buf(struct max77779_vimon *data,
				    unsigned int start_entry,
				    unsigned int entry_count)
{
	u16 scratch[MAX77779_BVIM_MAX_CHUNK_WORDS];
	unsigned int entry = start_entry;
	unsigned int remaining = entry_count;
	int ret;

	while (remaining) {
		unsigned int words = min_t(unsigned int, remaining,
					   MAX77779_BVIM_MAX_CHUNK_WORDS);

		ret = max77779_vimon_read_buf_chunked(data, entry, scratch,
						      words);
		if (ret)
			return ret;

		entry = (entry + words) % MAX77779_BVIM_TOTAL_ENTRIES;
		remaining -= words;
	}

	return 0;
}

static int max77779_vimon_save_regs(struct max77779_vimon *data,
				    struct max77779_vimon_saved_regs *saved)
{
	int ret;

	ret = regmap_read(data->regmap, MAX77779_BVIM_CTRL, &saved->ctrl);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_MASK, &saved->mask);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_CFG, &saved->cfg);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_SMPL_MATH,
			  &saved->smpl_math);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_TRIG, &saved->trig);
	if (ret)
		return ret;
	return regmap_read(data->regmap, MAX77779_BVIM_PAGE_CTRL, &saved->page);
}

static void max77779_vimon_snapshot_diag(struct max77779_vimon *data,
					 const struct max77779_vimon_capture_diag *pre,
					 ktime_t start_kt, int err)
{
	struct max77779_vimon_capture_diag diag = {
		.valid = true,
		.err = err,
		.elapsed_ms = (unsigned int)ktime_ms_delta(ktime_get(), start_kt),
		.pre_sts = pre->pre_sts,
		.pre_rs = pre->pre_rs,
		.pre_smpl_math = pre->pre_smpl_math,
		.pre_rfap = pre->pre_rfap,
		.pre_rlap = pre->pre_rlap,
		.stage_used = pre->stage_used,
		.pre_buf_valid = pre->pre_buf_valid,
		.pre_buf_v0 = pre->pre_buf_v0,
		.pre_buf_i0 = pre->pre_buf_i0,
		.s1_int_sts = pre->s1_int_sts,
		.s1_sts = pre->s1_sts,
		.s1_rs = pre->s1_rs,
		.s2_int_sts = pre->s2_int_sts,
		.s2_sts = pre->s2_sts,
		.s2_rs = pre->s2_rs,
	};

	regmap_read(data->regmap, MAX77779_BVIM_INT_STS, &diag.int_sts);
	regmap_read(data->regmap, MAX77779_BVIM_MASK, &diag.mask);
	regmap_read(data->regmap, MAX77779_BVIM_CTRL, &diag.ctrl);
	regmap_read(data->regmap, MAX77779_BVIM_CFG, &diag.cfg);
	regmap_read(data->regmap, MAX77779_BVIM_SMPL_MATH, &diag.smpl_math);
	regmap_read(data->regmap, MAX77779_BVIM_TRIG, &diag.trig);
	regmap_read(data->regmap, MAX77779_BVIM_STS, &diag.sts);
	regmap_read(data->regmap, MAX77779_BVIM_RS, &diag.rs);
	regmap_read(data->regmap, MAX77779_BVIM_RFAP, &diag.rfap);
	regmap_read(data->regmap, MAX77779_BVIM_RLAP, &diag.rlap);

	diag.delta_osc = (int)FIELD_GET(MAX77779_BVIM_STS_OSC_MASK, diag.sts) -
			 (int)FIELD_GET(MAX77779_BVIM_STS_OSC_MASK, diag.pre_sts);
	diag.delta_rsc = (int)FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, diag.rs) -
			 (int)FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, diag.pre_rs);

	data->diag = diag;
}

static int max77779_vimon_restore_regs(struct max77779_vimon *data,
				       const struct max77779_vimon_saved_regs *saved)
{
	int err = 0;
	int ret;

	/* Enforce settle windows on both sides of CTRL=0 before Reset_Type:S writes */
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, 0);
	if (ret && !err)
		err = ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_TRIG, saved->trig);
	if (ret && !err)
		err = ret;
	/* Restore only math mode bits[2:0]; never clobber smpl_start_add[15:7] */
	ret = regmap_update_bits(data->regmap, MAX77779_BVIM_SMPL_MATH,
				 MAX77779_BVIM_SMPL_MATH_MASK,
				 saved->smpl_math & MAX77779_BVIM_SMPL_MATH_MASK);
	if (ret && !err)
		err = ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_CFG, saved->cfg);
	if (ret && !err)
		err = ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_PAGE_CTRL, saved->page);
	if (ret && !err)
		err = ret;
	/*
	 * Clear any latched samples-ready status from our polled capture before
	 * restoring saved->mask so unmasking cannot raise a stale PMIC IRQ.
	 */
	ret = regmap_write(data->regmap, MAX77779_BVIM_INT_STS,
			   MAX77779_BVIM_INT_STS_SAMPLES_RDY);
	if (ret && !err)
		err = ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_MASK, saved->mask);
	if (ret && !err)
		err = ret;
	if (saved->ctrl)
		usleep_range(MAX77779_BVIM_SETTLE_MIN_US,
			     MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, saved->ctrl);
	if (ret && !err)
		err = ret;

	if (!err)
		data->regs_dirty = false;

	return err;
}

static bool max77779_vimon_capture_advanced(unsigned int pre_sts,
					    unsigned int pre_rs,
					    unsigned int int_sts,
					    unsigned int sts,
					    unsigned int rs)
{
	if (int_sts & MAX77779_BVIM_INT_STS_SAMPLES_RDY)
		return true;
	if (rs != pre_rs)
		return true;
	if (FIELD_GET(MAX77779_BVIM_STS_OSC_MASK, sts) !=
	    FIELD_GET(MAX77779_BVIM_STS_OSC_MASK, pre_sts))
		return true;

	return false;
}

static int max77779_vimon_stage1_quiet_capture(struct max77779_vimon *data,
					       struct max77779_vimon_capture_diag *pre)
{
	unsigned int int_sts = 0;
	unsigned int sts = 0;
	unsigned int rs = 0;
	unsigned int cfg;
	int ret;

	/*
	 * Stage 1: quiet Reset_Type:F single-shot capture.
	 * Hold MASK=1 during polled capture, preserve SMPL_MATH[15:7]
	 * (smpl_start_add), use smpl_n=16 (17 pairs ~285 ms), enforce settle
	 * windows around CTRL transitions, wait 10-12 ms silently after CTRL=1,
	 * and poll ONLY INT_STS (0x00, Reset_Type:F) with zero 0x60..0x6f reads.
	 */
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, 0);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);

	ret = regmap_write(data->regmap, MAX77779_BVIM_MASK,
			   MAX77779_BVIM_MASK_SAMPLES_RDY);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MAX77779_BVIM_TRIG, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(data->regmap, MAX77779_BVIM_SMPL_MATH,
				 MAX77779_BVIM_SMPL_MATH_MASK, 0);
	if (ret)
		return ret;

	cfg = MAX77779_BVIM_CFG_VIOAOK_STOP |
	      MAX77779_BVIM_CFG_TOP_FAULT_STOP |
	      FIELD_PREP(MAX77779_BVIM_CFG_SMPL_N_MASK,
			 MAX77779_BVIM_CAPTURE_SMPL_N);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CFG, cfg);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MAX77779_BVIM_TRIG,
			   MAX77779_BVIM_TRIG_NOW);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MAX77779_BVIM_INT_STS,
			   MAX77779_BVIM_INT_STS_SAMPLES_RDY);
	if (ret)
		return ret;

	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL,
			   MAX77779_BVIM_CTRL_TRIG);
	if (ret)
		return ret;

	/* Silent post-arm settle before polling Reset_Type:F INT_STS only */
	usleep_range(MAX77779_BVIM_ARM_SILENT_MIN_US,
		     MAX77779_BVIM_ARM_SILENT_MAX_US);
	ret = regmap_read_poll_timeout(data->regmap, MAX77779_BVIM_INT_STS,
				       int_sts,
				       int_sts & MAX77779_BVIM_INT_STS_SAMPLES_RDY,
				       MAX77779_BVIM_CAPTURE_POLL_US,
				       MAX77779_BVIM_STAGE1_TIMEOUT_US);
	if (ret && ret != -ETIMEDOUT)
		return ret;

	ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
	if (ret)
		return ret;

	pre->s1_int_sts = int_sts;
	pre->s1_sts = sts;
	pre->s1_rs = rs;
	pre->stage_used = 1;

	if (!max77779_vimon_capture_advanced(pre->pre_sts, pre->pre_rs,
					     int_sts, sts, rs))
		return -ETIMEDOUT;

	/* If mid-batch when poll expired, allow one bounded quiet grace window */
	if (!(int_sts & MAX77779_BVIM_INT_STS_SAMPLES_RDY) &&
	    FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, rs) < MAX77779_BVIM_CAPTURE_SMPL_N) {
		msleep(MAX77779_BVIM_STAGE1_GRACE_MS);
		ret = regmap_read(data->regmap, MAX77779_BVIM_INT_STS, &int_sts);
		if (ret)
			return ret;
		ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
		if (ret)
			return ret;
		ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
		if (ret)
			return ret;
		pre->s1_int_sts = int_sts;
		pre->s1_sts = sts;
		pre->s1_rs = rs;
	}

	return 0;
}

static int max77779_vimon_stage2_unlatch_capture(struct max77779_vimon *data,
						 struct max77779_vimon_capture_diag *pre)
{
	unsigned int pre_rsc = FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, pre->pre_rs);
	unsigned int pre_rfap = FIELD_GET(MAX77779_BVIM_ADDR_MASK, pre->pre_rfap);
	unsigned int int_sts = 0;
	unsigned int sts = 0;
	unsigned int rs = 0;
	unsigned int cfg;
	int ret;

	pre->stage_used = 2;

	/* Drain any prior latched SRAM pairs before idle-arm + CNT_RUN cycle */
	if (pre_rsc && pre_rfap < MAX77779_BVIM_TOTAL_ENTRIES) {
		unsigned int drain_pairs = min_t(unsigned int, pre_rsc,
						 MAX77779_BVIM_CAPTURE_MAX_PAIRS);

		ret = max77779_vimon_drain_buf(data, pre_rfap, drain_pairs * 2);
		if (ret)
			return ret;
	}

	cfg = MAX77779_BVIM_CFG_VIOAOK_STOP |
	      MAX77779_BVIM_CFG_TOP_FAULT_STOP |
	      FIELD_PREP(MAX77779_BVIM_CFG_SMPL_N_MASK,
			 MAX77779_BVIM_CAPTURE_SMPL_N);

	/* Idle-arm transition (TRIG=0, CTRL=1 -> settle -> CTRL=0) */
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, 0);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_TRIG, 0);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_CFG, cfg);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL,
			   MAX77779_BVIM_CTRL_TRIG);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);

	/* Re-arm with CNT_RUN + TRIG_NOW */
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, 0);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_TRIG,
			   MAX77779_BVIM_TRIG_NOW);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_CFG,
			   cfg | MAX77779_BVIM_CFG_CNT_RUN);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MAX77779_BVIM_INT_STS,
			   MAX77779_BVIM_INT_STS_SAMPLES_RDY);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL,
			   MAX77779_BVIM_CTRL_TRIG);
	if (ret)
		return ret;

	/* Silent capture window followed by Reset_Type:F INT_STS-only poll */
	msleep(MAX77779_BVIM_STAGE2_SILENT_MS);
	ret = regmap_read_poll_timeout(data->regmap, MAX77779_BVIM_INT_STS,
				       int_sts,
				       int_sts & MAX77779_BVIM_INT_STS_SAMPLES_RDY,
				       MAX77779_BVIM_CAPTURE_POLL_US,
				       MAX77779_BVIM_STAGE2_POLL_US);
	if (ret && ret != -ETIMEDOUT)
		return ret;

	/* Stop cleanly so hardware latches RS/RFAP/RLAP */
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);
	ret = regmap_write(data->regmap, MAX77779_BVIM_CTRL, 0);
	if (ret)
		return ret;
	usleep_range(MAX77779_BVIM_SETTLE_MIN_US, MAX77779_BVIM_SETTLE_MAX_US);

	ret = regmap_read(data->regmap, MAX77779_BVIM_INT_STS, &int_sts);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
	if (ret)
		return ret;

	pre->s2_int_sts = int_sts;
	pre->s2_sts = sts;
	pre->s2_rs = rs;

	if (!max77779_vimon_capture_advanced(pre->pre_sts, pre->pre_rs,
					     int_sts, sts, rs))
		return -ETIMEDOUT;

	return 0;
}

static int max77779_vimon_immediate_capture(struct max77779_vimon *data)
{
	struct max77779_vimon_capture_diag pre = { 0 };
	struct max77779_vimon_saved_regs saved;
	unsigned int sts = 0;
	unsigned int rs = 0;
	unsigned int rfap = 0;
	unsigned int rlap = 0;
	unsigned int start_entry;
	unsigned int pairs;
	u16 pre_peek[2];
	ktime_t start_kt;
	int restore_ret;
	int ret;

	mutex_lock(&data->lock);

	ret = max77779_vimon_save_regs(data, &saved);
	if (ret)
		goto out_unlock;

	ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &pre.pre_sts);
	if (ret)
		goto out_unlock;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &pre.pre_rs);
	if (ret)
		goto out_unlock;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RFAP, &pre.pre_rfap);
	if (ret)
		goto out_unlock;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RLAP, &pre.pre_rlap);
	if (ret)
		goto out_unlock;
	pre.pre_smpl_math = saved.smpl_math;

	data->saved = saved;
	data->regs_dirty = true;
	start_kt = ktime_get();

	/* Passive 1-pair SRAM peek when prior samples are latched */
	if (FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, pre.pre_rs) &&
	    FIELD_GET(MAX77779_BVIM_ADDR_MASK, pre.pre_rfap) <
	    MAX77779_BVIM_TOTAL_ENTRIES) {
		unsigned int peek_entry = FIELD_GET(MAX77779_BVIM_ADDR_MASK,
						    pre.pre_rfap);

		ret = max77779_vimon_read_buf_chunked(data, peek_entry,
						      pre_peek, 2);
		if (ret)
			goto out_diag_restore;
		pre.pre_buf_valid = true;
		pre.pre_buf_v0 = pre_peek[0];
		pre.pre_buf_i0 = pre_peek[1];
	}

	ret = max77779_vimon_stage1_quiet_capture(data, &pre);
	if (ret == -ETIMEDOUT)
		ret = max77779_vimon_stage2_unlatch_capture(data, &pre);
	if (ret)
		goto out_diag_restore;

	ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
	if (ret)
		goto out_diag_restore;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
	if (ret)
		goto out_diag_restore;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RFAP, &rfap);
	if (ret)
		goto out_diag_restore;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RLAP, &rlap);
	if (ret)
		goto out_diag_restore;

	pairs = FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, rs);
	if (!pairs) {
		ret = -ENODATA;
		goto out_diag_restore;
	}
	if (pairs > MAX77779_BVIM_CAPTURE_MAX_PAIRS)
		pairs = MAX77779_BVIM_CAPTURE_MAX_PAIRS;

	start_entry = FIELD_GET(MAX77779_BVIM_ADDR_MASK, rfap);
	if (start_entry >= MAX77779_BVIM_TOTAL_ENTRIES) {
		ret = -ERANGE;
		goto out_diag_restore;
	}

	ret = max77779_vimon_read_buf_chunked(data, start_entry, data->samples,
					      pairs * 2);
	if (ret)
		goto out_diag_restore;

	data->sample_pairs = pairs;
	data->last_rfap = rfap;
	data->last_rlap = rlap;
	data->last_rs = rs;
	data->last_sts = sts;
	data->last_v_uv = max77779_vimon_raw_to_uv(data->samples[(pairs - 1) * 2]);
	data->last_i_ua = max77779_vimon_raw_to_ua(data->samples[(pairs - 1) * 2 + 1]);
	data->last_p_uw = div_s64((s64)data->last_v_uv * data->last_i_ua,
				  1000000LL);
	data->has_sample = true;

out_diag_restore:
	/* Latch post-trigger hardware state before restoring baseline regs */
	max77779_vimon_snapshot_diag(data, &pre, start_kt, ret);
	restore_ret = max77779_vimon_restore_regs(data, &saved);
	if (restore_ret) {
		dev_warn(data->dev, "failed to restore BVIM registers: %d\n",
			 restore_ret);
		if (!ret)
			ret = restore_ret;
	}
out_unlock:
	mutex_unlock(&data->lock);
	return ret;
}

static umode_t max77779_vimon_is_visible(const void *drvdata,
					 enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	switch (type) {
	case hwmon_in:
		return attr == hwmon_in_input ? 0444 : 0;
	case hwmon_curr:
		return attr == hwmon_curr_input ? 0444 : 0;
	case hwmon_power:
		return attr == hwmon_power_input ? 0444 : 0;
	default:
		return 0;
	}
}

static int max77779_vimon_hwmon_read(struct device *dev,
				     enum hwmon_sensor_types type,
				     u32 attr, int channel, long *val)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&data->lock);
	if (!data->has_sample) {
		ret = -ENODATA;
		goto out_unlock;
	}

	switch (type) {
	case hwmon_in:
		if (attr != hwmon_in_input) {
			ret = -EOPNOTSUPP;
			break;
		}
		*val = DIV_ROUND_CLOSEST_ULL(data->last_v_uv, 1000ULL);
		break;
	case hwmon_curr:
		if (attr != hwmon_curr_input) {
			ret = -EOPNOTSUPP;
			break;
		}
		*val = div_s64(data->last_i_ua +
			       (data->last_i_ua >= 0 ? 500LL : -500LL),
			       1000LL);
		break;
	case hwmon_power:
		if (attr != hwmon_power_input) {
			ret = -EOPNOTSUPP;
			break;
		}
		*val = (long)data->last_p_uw;
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}

out_unlock:
	mutex_unlock(&data->lock);
	return ret;
}

static const struct hwmon_channel_info * const max77779_vimon_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT),
	HWMON_CHANNEL_INFO(curr, HWMON_C_INPUT),
	HWMON_CHANNEL_INFO(power, HWMON_P_INPUT),
	NULL
};

static const struct hwmon_ops max77779_vimon_hwmon_ops = {
	.is_visible = max77779_vimon_is_visible,
	.read = max77779_vimon_hwmon_read,
};

static const struct hwmon_chip_info max77779_vimon_chip_info = {
	.ops = &max77779_vimon_hwmon_ops,
	.info = max77779_vimon_info,
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	unsigned int int_sts, mask, ctrl, cfg, trig, sts, rs, rlap, rfap, page;
	int len = 0;
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_read(data->regmap, MAX77779_BVIM_INT_STS, &int_sts);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_MASK, &mask);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_CTRL, &ctrl);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_CFG, &cfg);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_TRIG, &trig);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_RLAP, &rlap);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_RFAP, &rfap);
	if (!ret)
		ret = regmap_read(data->regmap, MAX77779_BVIM_PAGE_CTRL, &page);
	if (ret) {
		mutex_unlock(&data->lock);
		return ret;
	}

	len += sysfs_emit_at(buf, len,
			     "int_sts=0x%04x mask=0x%04x ctrl=0x%04x cfg=0x%04x trig=0x%04x\n",
			     int_sts, mask, ctrl, cfg, trig);
	len += sysfs_emit_at(buf, len,
			     "sts=0x%04x rs=0x%04x rlap=0x%04x rfap=0x%04x page=0x%04x\n",
			     sts, rs, rlap, rfap, page);
	len += sysfs_emit_at(buf, len,
			     "has_sample=%u sample_pairs=%u last_v_uv=%u last_i_ua=%d last_p_uw=%lld\n",
			     data->has_sample, data->sample_pairs,
			     data->last_v_uv, data->last_i_ua,
			     (long long)data->last_p_uw);
	len += sysfs_emit_at(buf, len,
			     "last_rsc=%lu last_rts=%lu last_rfap=0x%04x last_rlap=0x%04x\n",
			     FIELD_GET(MAX77779_BVIM_RS_RSC_MASK, data->last_rs),
			     FIELD_GET(MAX77779_BVIM_RS_RTS_MASK, data->last_rs),
			     data->last_rfap, data->last_rlap);
	len += sysfs_emit_at(buf, len,
			     "last_capture_valid=%u last_capture_err=%d\n",
			     data->diag.valid, data->diag.err);
	mutex_unlock(&data->lock);

	return len;
}
static DEVICE_ATTR_RO(status);

static ssize_t last_capture_diag_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	struct max77779_vimon_capture_diag diag;
	int len = 0;

	mutex_lock(&data->lock);
	diag = data->diag;
	mutex_unlock(&data->lock);

	len += sysfs_emit_at(buf, len, "valid=%u last_capture_err=%d\n",
			     diag.valid, diag.err);
	len += sysfs_emit_at(buf, len,
			     "int_sts=0x%04x mask=0x%04x ctrl=0x%04x cfg=0x%04x smpl_math=0x%04x trig=0x%04x\n",
			     diag.int_sts, diag.mask, diag.ctrl, diag.cfg,
			     diag.smpl_math, diag.trig);
	len += sysfs_emit_at(buf, len,
			     "sts=0x%04x rs=0x%04x rfap=0x%04x rlap=0x%04x\n",
			     diag.sts, diag.rs, diag.rfap, diag.rlap);
	len += sysfs_emit_at(buf, len,
			     "elapsed_ms=%u pre_sts=0x%04x pre_rs=0x%04x pre_smpl_math=0x%04x pre_rfap=0x%04x pre_rlap=0x%04x delta_osc=%d delta_rsc=%d\n",
			     diag.elapsed_ms, diag.pre_sts, diag.pre_rs,
			     diag.pre_smpl_math, diag.pre_rfap, diag.pre_rlap,
			     diag.delta_osc, diag.delta_rsc);
	len += sysfs_emit_at(buf, len,
			     "stage_used=%u pre_buf_valid=%u pre_buf_v0=0x%04x pre_buf_i0=0x%04x s1_int_sts=0x%04x s1_sts=0x%04x s1_rs=0x%04x s2_int_sts=0x%04x s2_sts=0x%04x s2_rs=0x%04x\n",
			     diag.stage_used, diag.pre_buf_valid,
			     diag.pre_buf_v0, diag.pre_buf_i0,
			     diag.s1_int_sts, diag.s1_sts, diag.s1_rs,
			     diag.s2_int_sts, diag.s2_sts, diag.s2_rs);

	return len;
}
static DEVICE_ATTR_RO(last_capture_diag);

static ssize_t registers_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	static const u8 regs[] = {
		MAX77779_BVIM_INT_STS,
		MAX77779_BVIM_MASK,
		MAX77779_BVIM_CTRL,
		0x60, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67,
		0x68, 0x69, 0x6a, 0x6b, 0x6c, 0x6d, 0x6e, 0x6f,
		MAX77779_BVIM_PAGE_CTRL,
	};
	unsigned int i, val;
	int len = 0;
	int ret;

	mutex_lock(&data->lock);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(data->regmap, regs[i], &val);
		if (ret) {
			mutex_unlock(&data->lock);
			return ret;
		}
		len += sysfs_emit_at(buf, len, "0x%02x=0x%04x\n", regs[i], val);
	}
	mutex_unlock(&data->lock);

	return len;
}
static DEVICE_ATTR_RO(registers);

static ssize_t waveform_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	mutex_lock(&data->lock);
	if (!data->has_sample) {
		mutex_unlock(&data->lock);
		return -ENODATA;
	}

	for (i = 0; i < data->sample_pairs; i++) {
		u16 raw_v = data->samples[i * 2];
		u16 raw_i = data->samples[i * 2 + 1];

		len += sysfs_emit_at(buf, len, "%u 0x%04x %u 0x%04x %d\n",
				     i, raw_v, max77779_vimon_raw_to_uv(raw_v),
				     raw_i, max77779_vimon_raw_to_ua(raw_i));
	}
	mutex_unlock(&data->lock);

	return len;
}
static DEVICE_ATTR_RO(waveform);

static ssize_t immediate_capture_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct max77779_vimon *data = dev_get_drvdata(dev);
	bool trigger;
	int ret;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;
	if (!trigger)
		return -EINVAL;

	ret = max77779_vimon_immediate_capture(data);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(immediate_capture);

static struct attribute *max77779_vimon_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_last_capture_diag.attr,
	&dev_attr_registers.attr,
	&dev_attr_waveform.attr,
	&dev_attr_immediate_capture.attr,
	NULL
};
ATTRIBUTE_GROUPS(max77779_vimon);

static int max77779_vimon_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct max77779_vimon *data;
	struct device *hwmon_dev;
	unsigned int sts, rs, cfg;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = dev;
	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->regmap = devm_regmap_init_spmi_ext(sdev, &max77779_vimon_regmap_cfg);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to initialize SPMI regmap\n");

	/* Probe is strictly read-only: snapshot baseline state without writes */
	ret = max77779_vimon_save_regs(data, &data->saved);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read baseline BVIM registers\n");

	ret = regmap_read(data->regmap, MAX77779_BVIM_STS, &sts);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, MAX77779_BVIM_RS, &rs);
	if (ret)
		return ret;
	cfg = data->saved.cfg;

	spmi_device_set_drvdata(sdev, data);

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "max77779_vimon",
							 data,
							 &max77779_vimon_chip_info,
							 max77779_vimon_groups);
	if (IS_ERR(hwmon_dev))
		return dev_err_probe(dev, PTR_ERR(hwmon_dev),
				     "failed to register hwmon device\n");

	dev_info(dev, "MAX77779 BATTVIMON ready (cfg=0x%04x sts=0x%04x rs=0x%04x)\n",
		 cfg, sts, rs);

	return 0;
}

static void max77779_vimon_remove(struct spmi_device *sdev)
{
	struct max77779_vimon *data = spmi_device_get_drvdata(sdev);
	int ret;

	if (!data)
		return;

	mutex_lock(&data->lock);
	if (data->regs_dirty) {
		ret = max77779_vimon_restore_regs(data, &data->saved);
		if (ret)
			dev_warn(data->dev,
				 "failed to restore BVIM registers on remove: %d\n",
				 ret);
	}
	mutex_unlock(&data->lock);
}

static const struct of_device_id max77779_vimon_of_match[] = {
	{ .compatible = "maxim,max77779-vimon-spmi" },
	{ .compatible = "maxim,max77779vimon-spmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_vimon_of_match);

static struct spmi_driver max77779_vimon_driver = {
	.driver = {
		.name = "max77779-vimon",
		.of_match_table = max77779_vimon_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = max77779_vimon_probe,
	.remove = max77779_vimon_remove,
};
module_spmi_driver(max77779_vimon_driver);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Maxim MAX77779 BATTVIMON SPMI hwmon driver");
MODULE_LICENSE("GPL");
