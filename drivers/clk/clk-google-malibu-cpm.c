// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk-provider.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/jiffies.h>
#include <linux/lockdep.h>
#include <linux/mailbox_client.h>
#include <linux/malibu-cpm.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/reset-controller.h>
#include <linux/rtc.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#include <dt-bindings/clock/google,malibu-cpm-io.h>

#define MALIBU_CPM_REQUEST		0xa0000000
#define MALIBU_CPM_MSG_TYPE		GENMASK(30, 29)
#define MALIBU_CPM_REPLY		2
#define MALIBU_CPM_TOKEN		GENMASK(23, 20)
#define MALIBU_CPM_SEQUENCE		GENMASK(19, 16)
#define MALIBU_CPM_TOKEN_COUNT		16
#define MALIBU_CPM_SEQ_LAST		13
#define MALIBU_CPM_RESET_FRAME		0x100
#define MALIBU_CPM_DESTINATION		GENMASK(7, 0)
#define MALIBU_CPM_NOTIFICATION		0
#define MALIBU_CPM_NOTIFICATION_ALT	1
#define MALIBU_CPM_GENPD_CLIENT		7
#define MALIBU_CPM_CLOCK_SERVICE	2
#define MALIBU_CPM_RESET_SERVICE	4
#define MALIBU_CPM_LPCM_DESTINATION	8
#define MALIBU_CPM_IRQ_DESTINATION	0x6e
#define MALIBU_CPM_NUM_IRQS		64
#define MALIBU_CPM_AOSS_PG_AMB_DOMAIN	3
#define MALIBU_CPM_HSION_DOMAIN		7
#define MALIBU_CPM_HSIOS_DOMAIN		8
#define MALIBU_CPM_LSIOE_DOMAIN		5
#define MALIBU_CPM_LSIOS_DOMAIN		6
#define MALIBU_CPM_THERMAL_DESTINATION	0x0c
#define MALIBU_CPM_THERMAL_TIMEOUT_MS	3000
#define MALIBU_CPM_THERMAL_OP_TMU_GET_TEMP	0x01
#define MALIBU_CPM_THERMAL_OP_NTC_ENABLE	0x08
#define MALIBU_CPM_THERMAL_OP_NTC_READ_TEMP	0x09
#define MALIBU_CPM_THERMAL_OP_NTC_CLEAR_DATA	0x16
#define MALIBU_CPM_THERMAL_HW_ID	GENMASK(23, 16)
#define MALIBU_CPM_THERMAL_STATUS	GENMASK(31, 24)
#define MALIBU_CPM_THERMAL_TMU_TEMP	GENMASK(7, 0)
#define MALIBU_CPM_THERMAL_NTC_RAW	GENMASK(15, 0)
#define MALIBU_CPM_THERMAL_NTC_MIN_RAW	500U
#define MALIBU_CPM_THERMAL_NTC_OPEN_RAW	0xffffU
#define MALIBU_CPM_THERMAL_SVC_TMU	0
#define MALIBU_CPM_THERMAL_SVC_NTC	1
#define MALIBU_CPM_THERMAL_NTC_CHANNELS	8
#define MALIBU_CPM_PWRBLK_DESTINATION	0x0e
#define MALIBU_CPM_PWRBLK_TIMEOUT_MS	3000
#define MALIBU_CPM_CLOCK_TIMEOUT_MS	1000
#define MALIBU_CPM_RESET_TIMEOUT_MS	3000
#define MALIBU_CPM_DISPLAY_DOMAIN	0x23
#define MALIBU_CPM_GPCM_DPU_DOMAIN	0x2a
#define MALIBU_CPM_DSI0_PIXEL_CLOCK	0x01
#define MALIBU_CPM_DSI_PHY_CLOCK	0x03
#define MALIBU_CPM_DISPLAY_BE_CLOCK	0x04
#define MALIBU_CPM_DISPLAY_FE0_CLOCK	0x05
#define MALIBU_CPM_DISPLAY_FE1_CLOCK	0x06
#define MALIBU_CPM_DPU_CHNL_CLOCK	0x00
#define MALIBU_CPM_CLOCK_GET_STATUS	2
#define MALIBU_CPM_CLOCK_GET_RATE	3
#define MALIBU_CPM_CLOCK_SET_RATE	5

#define MALIBU_MBFS_DESTINATION		0x14
#define MALIBU_MBFS_TIMEOUT_MS		10000
#define MALIBU_MBFS_TRANSITION_MS	3000
#define MALIBU_MBFS_STATUS		GENMASK(31, 29)
#define MALIBU_MBFS_HANDLE		GENMASK(27, 0)
#define MALIBU_MBFS_DEFERRED		5
#define MALIBU_MBFS_ROOT			0x10000000
#define MALIBU_MBFS_LOOKUP		0x40000000
#define MALIBU_MBFS_LOOKUP_TAIL		0x50000000
#define MALIBU_MBFS_READ			0x70000000
#define MALIBU_MBFS_WRITE		0x80000000
#define MALIBU_MBFS_NAME_SIZE		16
#define MALIBU_MBFS_DOMAIN_COUNT	(MALIBU_CPM_PD_LSIOS_CLI + 1)
#define MALIBU_MBFS_NO_PARENT		-1
#define MALIBU_MBFS_DISPLAY_WRAPPER_ID	0x08
#define MALIBU_MBFS_DISPLAY_BE_ID	0x200
#define MALIBU_MBFS_DISPLAY_FE0_ID	0x201
#define MALIBU_MBFS_DISPLAY_FE1_ID	0x202
#define MALIBU_MBFS_DISPLAY_DSI0_ID	0x203
#define MALIBU_MBFS_DISPLAY_DSI1_ID	0x204

struct malibu_cpm {
	struct device *dev;
	struct mbox_client tx_client;
	struct mbox_client rx_client;
	struct mbox_chan *tx;
	struct mbox_chan *rx;
	struct completion tx_done;
	struct completion rx_done;
	struct completion transition_done;
	struct reset_controller_dev reset;
	struct irq_domain *irq_domain;
	/* Serialize CPM IRQ mask/type updates across bus_lock/sync_unlock. */
	struct mutex irq_bus_lock;
	DECLARE_BITMAP(irq_pending_mask, MALIBU_CPM_NUM_IRQS);
	DECLARE_BITMAP(irq_hw_masked, MALIBU_CPM_NUM_IRQS);
	int rx_irq;
	/* Serialize callers and keep the TX buffer alive until completion. */
	struct mutex request_lock;
	/* Serialize tokenless power transitions across all domains. */
	struct mutex transition_lock;
	/* Serialize one-time NTC channel initialization. */
	struct mutex ntc_lock;
	/* Protect response and transition state against the RX callback. */
	spinlock_t response_lock;
	u32 frame[4];
	u32 response[3];
	u32 transition_id;
	u32 mbfs_root;
	int tx_result;
	u8 sequence;
	u8 token;
	u8 pending_token;
	bool awaiting_reply;
	bool awaiting_transition;
	bool transition_stalled;
	bool ntc_enabled;
	bool running;
	bool remote_reset;
	bool stalled;
	bool suspended;
	bool shutting_down;
};

struct malibu_cpm_clock {
	struct clk_hw hw;
	struct malibu_cpm *cpm;
	const unsigned long *rates;
	size_t num_rates;
	u8 domain;
	u8 resource;
};

static const struct {
	u8 domain;
	u8 resource;
} malibu_cpm_resets[] = {
	[MALIBU_CPM_RST_USBC_STICKY] = { MALIBU_CPM_HSION_DOMAIN, 0 },
	[MALIBU_CPM_RST_USBC_NON_STICKY] = { MALIBU_CPM_HSION_DOMAIN, 1 },
	[MALIBU_CPM_RST_USB2_PHY] = { MALIBU_CPM_HSION_DOMAIN, 2 },
	[MALIBU_CPM_RST_USB2_APB] = { MALIBU_CPM_HSION_DOMAIN, 5 },
	[MALIBU_CPM_RST_USB_DRD_BUS] = { MALIBU_CPM_HSION_DOMAIN, 6 },
	[MALIBU_CPM_RST_USB_TOP] = { MALIBU_CPM_HSION_DOMAIN, 7 },
	[MALIBU_CPM_RST_I2C3] = { MALIBU_CPM_LSIOE_DOMAIN, 0x23 },
	[MALIBU_CPM_RST_UFS_PHY] = { MALIBU_CPM_HSIOS_DOMAIN, 0 },
	[MALIBU_CPM_RST_AOSS_SPI0] = { MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x2e },
	[MALIBU_CPM_RST_AOSS_SPI2] = { MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x31 },
	[MALIBU_CPM_RST_I2C4] = { MALIBU_CPM_LSIOE_DOMAIN, 0x25 },
	[MALIBU_CPM_RST_AOSS_I3C0] = { MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x25 },
	[MALIBU_CPM_RST_AOSS_UART0] = { MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x28 },
	[MALIBU_CPM_RST_I2C0] = { MALIBU_CPM_LSIOE_DOMAIN, 0x1d },
	[MALIBU_CPM_RST_LSIOS_I2C1] = { MALIBU_CPM_LSIOS_DOMAIN, 0x33 },
	[MALIBU_CPM_RST_LSIOS_I3C2] = { MALIBU_CPM_LSIOS_DOMAIN, 0x36 },
	[MALIBU_CPM_RST_LSIOS_I3C3] = { MALIBU_CPM_LSIOS_DOMAIN, 0x38 },
	[MALIBU_CPM_RST_LSIOE_I3C1] = { MALIBU_CPM_LSIOE_DOMAIN, 0x20 },
	[MALIBU_CPM_RST_LSIOE_I3C2] = { MALIBU_CPM_LSIOE_DOMAIN, 0x22 },
};

struct malibu_cpm_domain {
	struct generic_pm_domain genpd;
	struct malibu_cpm *cpm;
	struct malibu_cpm_domain *parent;
	u32 id;
	u32 handle;
	bool lazy;
	bool powered_here;
};

struct malibu_cpm_domains {
	struct malibu_cpm_domain domain[MALIBU_MBFS_DOMAIN_COUNT];
	struct generic_pm_domain *genpds[MALIBU_MBFS_DOMAIN_COUNT];
	struct genpd_onecell_data onecell;
	struct device_node *node;
	bool published;
};

static void malibu_cpm_tx_done(struct mbox_client *client, void *msg, int ret)
{
	struct malibu_cpm *cpm = container_of(client, struct malibu_cpm, tx_client);

	WRITE_ONCE(cpm->tx_result, ret);
	complete(&cpm->tx_done);
}

static void malibu_cpm_rx(struct mbox_client *client, void *msg)
{
	struct malibu_cpm *cpm = container_of(client, struct malibu_cpm, rx_client);
	const u32 *words = msg;
	u32 header = words[0];
	u32 type = FIELD_GET(MALIBU_CPM_MSG_TYPE, header);
	u32 dest = FIELD_GET(MALIBU_CPM_DESTINATION, header);
	bool is_irq_notif = false;
	bool dispatch_irq = false;
	bool wakeup = false;
	u32 notif_hwirq = 0;

	scoped_guard(spinlock_irqsave, &cpm->response_lock) {
		if (header == MALIBU_CPM_RESET_FRAME && cpm->running) {
			WRITE_ONCE(cpm->remote_reset, true);
			cpm->awaiting_reply = false;
			cpm->awaiting_transition = false;
			complete(&cpm->rx_done);
			complete(&cpm->transition_done);
			if (READ_ONCE(cpm->suspended))
				wakeup = true;
		} else if ((type == MALIBU_CPM_NOTIFICATION ||
			    type == MALIBU_CPM_NOTIFICATION_ALT) &&
			   dest == MALIBU_CPM_GENPD_CLIENT &&
			   cpm->awaiting_transition &&
			   words[1] == cpm->transition_id) {
			cpm->awaiting_transition = false;
			complete(&cpm->transition_done);
		} else if ((type == MALIBU_CPM_NOTIFICATION ||
			    type == MALIBU_CPM_NOTIFICATION_ALT) &&
			   dest == MALIBU_CPM_IRQ_DESTINATION) {
			is_irq_notif = true;
			notif_hwirq = words[1];
			if (notif_hwirq < MALIBU_CPM_NUM_IRQS &&
			    !test_bit(notif_hwirq, cpm->irq_hw_masked))
				dispatch_irq = true;
		} else if (type == MALIBU_CPM_REPLY &&
			   cpm->awaiting_reply &&
			   FIELD_GET(MALIBU_CPM_TOKEN, header) == cpm->pending_token) {
			memcpy(cpm->response, words + 1, sizeof(cpm->response));
			cpm->awaiting_reply = false;
			complete(&cpm->rx_done);
		} else if ((type == MALIBU_CPM_NOTIFICATION ||
			    type == MALIBU_CPM_NOTIFICATION_ALT) &&
			   dest != MALIBU_CPM_GENPD_CLIENT &&
			   READ_ONCE(cpm->suspended)) {
			wakeup = true;
		}
	}

	/* Dispatch after releasing response_lock to avoid lock inversion. */
	if (is_irq_notif) {
		unsigned int virq = (cpm->irq_domain &&
				     notif_hwirq < MALIBU_CPM_NUM_IRQS) ?
			irq_find_mapping(cpm->irq_domain, notif_hwirq) : 0;

		if (virq) {
			if (dispatch_irq)
				generic_handle_domain_irq_safe(cpm->irq_domain,
							       notif_hwirq);
		} else if (READ_ONCE(cpm->suspended)) {
			wakeup = true;
		}
	}

	if (wakeup)
		pm_system_wakeup();
}

static int malibu_cpm_transmit(struct malibu_cpm *cpm, unsigned long *remaining,
			       u32 transition_id)
{
	int ret;

	reinit_completion(&cpm->tx_done);
	if (transition_id)
		reinit_completion(&cpm->transition_done);
	scoped_guard(spinlock_irqsave, &cpm->response_lock) {
		if (cpm->remote_reset)
			return -EPROTO;
		/* A deferred notification can arrive before the write reply. */
		if (transition_id) {
			cpm->transition_id = transition_id;
			cpm->awaiting_transition = true;
		}
		ret = mbox_send_message(cpm->tx, cpm->frame);
	}
	if (ret < 0)
		return ret;
	*remaining = wait_for_completion_timeout(&cpm->tx_done, *remaining);
	if (!*remaining) {
		malibu_mba_poll_and_outstanding(cpm->tx);
		if (!try_wait_for_completion(&cpm->tx_done))
			return -ETIMEDOUT;
		*remaining = msecs_to_jiffies(20);
	}
	return READ_ONCE(cpm->tx_result);
}

static int malibu_cpm_request(struct malibu_cpm *cpm, u8 destination, const u32 *payload,
			      unsigned int timeout_ms, u32 transition_id, u32 *reply)
{
	unsigned long remaining = msecs_to_jiffies(timeout_ms);
	bool tx_sent;
	int ret;

	guard(mutex)(&cpm->request_lock);
	if (READ_ONCE(cpm->shutting_down))
		return -ESHUTDOWN;
	if (cpm->stalled)
		return -ETIMEDOUT;

	reinit_completion(&cpm->rx_done);
	scoped_guard(spinlock_irqsave, &cpm->response_lock) {
		cpm->pending_token = cpm->token;
		cpm->awaiting_reply = true;
	}
	cpm->frame[0] = MALIBU_CPM_REQUEST | FIELD_PREP(MALIBU_CPM_TOKEN, cpm->token) |
			FIELD_PREP(MALIBU_CPM_SEQUENCE, cpm->sequence) | destination;
	memcpy(cpm->frame + 1, payload, sizeof(cpm->response));
	cpm->token = (cpm->token + 1) % MALIBU_CPM_TOKEN_COUNT;
	cpm->sequence = cpm->sequence % MALIBU_CPM_SEQ_LAST + 1;

	ret = malibu_cpm_transmit(cpm, &remaining, transition_id);
	tx_sent = (ret == 0);
	if (tx_sent && !wait_for_completion_timeout(&cpm->rx_done, remaining)) {
		malibu_mba_poll_and_outstanding(cpm->tx);
		malibu_mba_poll_and_outstanding(cpm->rx);
		if (!try_wait_for_completion(&cpm->rx_done))
			ret = -ETIMEDOUT;
	}
	scoped_guard(spinlock_irqsave, &cpm->response_lock) {
		if (ret == -ETIMEDOUT && tx_sent && !cpm->awaiting_reply)
			ret = 0;
		cpm->awaiting_reply = false;
		if (!ret && cpm->remote_reset)
			ret = -EPROTO;
		if (!ret)
			memcpy(reply, cpm->response, sizeof(cpm->response));
	}
	/* Latch stalled only if TX slot/hardware failed to retire. */
	if (ret == -ETIMEDOUT && malibu_mba_poll_and_outstanding(cpm->tx))
		WRITE_ONCE(cpm->stalled, true);
	return ret;
}

#define MALIBU_CPM_REGULATOR_DESTINATION	0x0a
#define MALIBU_CPM_REGULATOR_TIMEOUT_MS	3000
#define MALIBU_CPM_PMIC_SVC_REGULATOR	1
#define MALIBU_CPM_PMIC_SVC_RTC		2
#define MALIBU_CPM_PMIC_SVC_GPIO	3
#define MALIBU_CPM_RTC_EPOCH_2020	1577836800LL
#define MALIBU_CPM_RTC_OP_READ_TIME	3
#define MALIBU_CPM_RTC_OP_SET_TIME	4
#define MALIBU_CPM_RTC_OP_ALARM_IRQ_EN	5
#define MALIBU_CPM_RTC_OP_READ_ALARM	6
#define MALIBU_CPM_RTC_OP_SET_ALARM	7
#define MALIBU_CPM_REGULATOR_STATUS	GENMASK(31, 24)
#define MALIBU_CPM_RAIL_GET_ENABLED	1
#define MALIBU_CPM_RAIL_SET_ENABLED	2
#define MALIBU_CPM_RAIL_GET_SELECTOR	3
#define MALIBU_CPM_RAIL_SET_SELECTOR	4
#define MALIBU_CPM_LDO_19M		0x1f
#define MALIBU_CPM_BUCK_11S		0x33
#define MALIBU_CPM_BUCK_13S		0x35
#define MALIBU_CPM_LDO_1S		0x37
#define MALIBU_CPM_LDO_18S		0x48
#define MALIBU_CPM_LDO_22S		0x4c
#define MALIBU_CPM_LDO_24S		0x4e
#define MALIBU_CPM_LDO_26S		0x50
#define MALIBU_CPM_LDO_27S		0x51

#define MALIBU_CPM_PMIC_WRITE		0x00020000
#define MALIBU_CPM_UFS_VCC_CONTROL	0x1857
#define MALIBU_CPM_UFS_VCCQ_CONTROL	0x1867
#define MALIBU_CPM_DA9189_SID		0x0e

static struct platform_driver malibu_cpm_driver;

static int malibu_cpm_write_ufs_enable(struct malibu_cpm *cpm, u16 reg)
{
	const u32 payload[] = { MALIBU_CPM_PMIC_WRITE | reg, MALIBU_CPM_DA9189_SID, 0 };
	u32 reply[3];
	int ret;

	ret = malibu_cpm_request(cpm, MALIBU_CPM_REGULATOR_DESTINATION, payload,
				 MALIBU_CPM_REGULATOR_TIMEOUT_MS, 0, reply);
	if (ret)
		return ret;

	return reply[0] & MALIBU_CPM_REGULATOR_STATUS ? -EPIPE : 0;
}

/* Apply the stock UFS enable decouple settings to both device rails. */
int malibu_cpm_ufs_decouple_enable(struct device *supplier)
{
	struct malibu_cpm *cpm;
	int ret;

	guard(device)(supplier);
	if (supplier->driver != &malibu_cpm_driver.driver)
		return -EPROBE_DEFER;

	cpm = dev_get_drvdata(supplier);
	if (!cpm)
		return -EPROBE_DEFER;
	ret = malibu_cpm_write_ufs_enable(cpm, MALIBU_CPM_UFS_VCC_CONTROL);
	if (ret)
		return ret;

	return malibu_cpm_write_ufs_enable(cpm, MALIBU_CPM_UFS_VCCQ_CONTROL);
}
EXPORT_SYMBOL_GPL(malibu_cpm_ufs_decouple_enable);

/**
 * malibu_cpm_pwrblk_xfer - send a CPM power-block query and return the reply
 * @supplier: parent CPM device (google,malibu-cpm-io)
 * @cmd: packed power-block command word
 * @reply: caller buffer receiving 3 u32 reply payload words
 *
 * Return: 0 on success or negative errno on failure.
 */
int malibu_cpm_pwrblk_xfer(struct device *supplier, u32 cmd, u32 *reply)
{
	const u32 payload[] = { cmd, 0, 0 };
	struct malibu_cpm *cpm;

	if (!supplier || !reply)
		return -EINVAL;

	guard(device)(supplier);
	if (supplier->driver != &malibu_cpm_driver.driver)
		return -EPROBE_DEFER;

	cpm = dev_get_drvdata(supplier);
	if (!cpm)
		return -EPROBE_DEFER;

	return malibu_cpm_request(cpm, MALIBU_CPM_PWRBLK_DESTINATION, payload,
				  MALIBU_CPM_PWRBLK_TIMEOUT_MS, 0, reply);
}
EXPORT_SYMBOL_GPL(malibu_cpm_pwrblk_xfer);

static const s8 malibu_cpm_tmu_hw_tzid[] = {
	[0] = 0,	/* BIG */
	[1] = -1,
	[2] = 1,	/* MID */
	[3] = -1,
	[4] = 5,	/* GPU */
	[5] = 6,	/* TPU */
	[6] = 7,	/* AUR */
	[7] = -1,
	[8] = 11,	/* MEMSS */
	[9] = -1,
	[10] = 2,	/* MIDLL */
	[11] = 3,	/* CME */
	[12] = 4,	/* DSU */
	[13] = 8,	/* ISPFE */
	[14] = 9,	/* ISPBE */
	[15] = 10,	/* C3P */
	[16] = 12,	/* AOSS */
};

static const struct {
	u16 adc;
	s32 temp_mc;
} malibu_cpm_ntc_lut[] = {
	{ 63500, -23000 },
	{ 61000, -10000 },
	{ 58000, -1000 },
	{ 57000, 2000 },
	{ 52000, 12000 },
	{ 47000, 20000 },
	{ 33000, 40000 },
	{ 26000, 50000 },
	{ 20000, 61000 },
	{ 18000, 64000 },
	{ 15000, 71000 },
	{ 10000, 86000 },
	{ 2900, 132000 },
};

static int malibu_cpm_ntc_adc_to_mc(u16 adc)
{
	unsigned int i;

	if (adc >= malibu_cpm_ntc_lut[0].adc)
		return malibu_cpm_ntc_lut[0].temp_mc;

	for (i = 0; i < ARRAY_SIZE(malibu_cpm_ntc_lut) - 1; i++) {
		u16 hi_adc = malibu_cpm_ntc_lut[i].adc;
		u16 lo_adc = malibu_cpm_ntc_lut[i + 1].adc;
		s32 lo_mc = malibu_cpm_ntc_lut[i].temp_mc;
		s32 hi_mc = malibu_cpm_ntc_lut[i + 1].temp_mc;

		if (adc >= lo_adc) {
			s64 num = (s64)(adc - lo_adc) * (lo_mc - hi_mc);

			return hi_mc + (int)div_s64(num, hi_adc - lo_adc);
		}
	}

	return malibu_cpm_ntc_lut[ARRAY_SIZE(malibu_cpm_ntc_lut) - 1].temp_mc;
}

static int malibu_cpm_thermal_xfer(struct malibu_cpm *cpm, u8 op, u8 hw_id,
				   u32 *reply_word)
{
	const u32 payload[] = {
		FIELD_PREP(MALIBU_CPM_THERMAL_HW_ID, hw_id) | op, 0, 0,
	};
	u32 reply[3];
	int ret;

	ret = malibu_cpm_request(cpm, MALIBU_CPM_THERMAL_DESTINATION, payload,
				 MALIBU_CPM_THERMAL_TIMEOUT_MS, 0, reply);
	if (ret)
		return ret;

	if ((s8)FIELD_GET(MALIBU_CPM_THERMAL_STATUS, reply[0]))
		return -ENODATA;

	if (reply_word)
		*reply_word = reply[1];
	return 0;
}

static int malibu_cpm_ensure_ntc_enabled(struct malibu_cpm *cpm)
{
	int ret;

	if (READ_ONCE(cpm->ntc_enabled))
		return 0;

	guard(mutex)(&cpm->ntc_lock);
	if (cpm->ntc_enabled)
		return 0;

	ret = malibu_cpm_thermal_xfer(cpm, MALIBU_CPM_THERMAL_OP_NTC_ENABLE,
				      0, NULL);
	if (ret)
		return ret;

	ret = malibu_cpm_thermal_xfer(cpm, MALIBU_CPM_THERMAL_OP_NTC_CLEAR_DATA,
				      0, NULL);
	if (ret)
		return ret;

	/* Allow the SAR ADC time to publish an initial sample after clear. */
	msleep(30);
	WRITE_ONCE(cpm->ntc_enabled, true);
	return 0;
}

/**
 * malibu_cpm_read_thermal - read a Malibu CPM TMU or NTC sensor temperature
 * @supplier: parent CPM device (google,malibu-cpm-io)
 * @service: sensor domain selector (0 = on-die TMU, 1 = board NTC)
 * @sensor_id: DT thermal-sensor channel index
 * @temp_mc: output temperature in millidegrees Celsius
 */
int malibu_cpm_read_thermal(struct device *supplier, u8 service, u8 sensor_id,
			    int *temp_mc)
{
	struct malibu_cpm *cpm;
	u32 word;
	u8 hw_id;
	u8 op;
	int ret;

	if (!supplier || !temp_mc)
		return -EINVAL;

	if (service == MALIBU_CPM_THERMAL_SVC_TMU) {
		if (sensor_id >= ARRAY_SIZE(malibu_cpm_tmu_hw_tzid) ||
		    malibu_cpm_tmu_hw_tzid[sensor_id] < 0)
			return -EINVAL;
		hw_id = malibu_cpm_tmu_hw_tzid[sensor_id];
		op = MALIBU_CPM_THERMAL_OP_TMU_GET_TEMP;
	} else if (service == MALIBU_CPM_THERMAL_SVC_NTC) {
		if (sensor_id >= MALIBU_CPM_THERMAL_NTC_CHANNELS)
			return -EINVAL;
		hw_id = sensor_id;
		op = MALIBU_CPM_THERMAL_OP_NTC_READ_TEMP;
	} else {
		return -EINVAL;
	}

	guard(device)(supplier);
	if (supplier->driver != &malibu_cpm_driver.driver)
		return -EPROBE_DEFER;

	cpm = dev_get_drvdata(supplier);
	if (!cpm)
		return -EPROBE_DEFER;

	if (service == MALIBU_CPM_THERMAL_SVC_NTC) {
		ret = malibu_cpm_ensure_ntc_enabled(cpm);
		if (ret)
			return ret;
	}

	ret = malibu_cpm_thermal_xfer(cpm, op, hw_id, &word);
	if (ret)
		return ret;

	if (service == MALIBU_CPM_THERMAL_SVC_TMU) {
		*temp_mc = (int)FIELD_GET(MALIBU_CPM_THERMAL_TMU_TEMP, word) * 1000;
	} else {
		u16 raw = FIELD_GET(MALIBU_CPM_THERMAL_NTC_RAW, word);

		if (raw < MALIBU_CPM_THERMAL_NTC_MIN_RAW ||
		    raw == MALIBU_CPM_THERMAL_NTC_OPEN_RAW)
			return -ENODATA;
		*temp_mc = malibu_cpm_ntc_adc_to_mc(raw);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(malibu_cpm_read_thermal);

static int malibu_cpm_pmic_xfer(struct malibu_cpm *cpm, u8 service,
				unsigned int id, unsigned int op, u32 arg1,
				u32 arg2, u32 *val1, u32 *val2)
{
	const u32 payload[] = {
		((u32)service << 24) | (op << 16) | id, arg1, arg2,
	};
	u32 reply[3];
	int ret;

	ret = malibu_cpm_request(cpm, MALIBU_CPM_REGULATOR_DESTINATION, payload,
				 MALIBU_CPM_REGULATOR_TIMEOUT_MS, 0, reply);
	if (ret)
		return ret;

	if (reply[0] & MALIBU_CPM_REGULATOR_STATUS)
		return -EPIPE;

	if (val1)
		*val1 = reply[1];
	if (val2)
		*val2 = reply[2];
	return 0;
}

/**
 * malibu_cpm_rtc_xfer - dispatch a DA9188 RTC operation via CPM
 * @supplier: parent CPM device (google,malibu-cpm-io)
 * @op: RTC operation selector
 * @tm: RTC time payload for time read/set operations
 * @alrm: RTC alarm payload for alarm read/set operations
 * @enabled: alarm IRQ enable flag for alarm IRQ enable operations
 */
int malibu_cpm_rtc_xfer(struct device *supplier, enum malibu_cpm_rtc_op op,
			struct rtc_time *tm, struct rtc_wkalrm *alrm,
			unsigned int enabled)
{
#if IS_ENABLED(CONFIG_RTC_LIB)
	struct malibu_cpm *cpm;
	time64_t t;
	u32 val1, val2;
	int ret;

	if (!supplier)
		return -EINVAL;

	switch (op) {
	case MALIBU_CPM_RTC_READ_TIME:
	case MALIBU_CPM_RTC_SET_TIME:
		if (!tm)
			return -EINVAL;
		break;
	case MALIBU_CPM_RTC_READ_ALARM:
	case MALIBU_CPM_RTC_SET_ALARM:
		if (!alrm)
			return -EINVAL;
		break;
	case MALIBU_CPM_RTC_ALARM_IRQ_ENABLE:
		break;
	default:
		return -EINVAL;
	}

	guard(device)(supplier);
	if (supplier->driver != &malibu_cpm_driver.driver)
		return -EPROBE_DEFER;

	cpm = dev_get_drvdata(supplier);
	if (!cpm)
		return -EPROBE_DEFER;

	switch (op) {
	case MALIBU_CPM_RTC_READ_TIME:
		ret = malibu_cpm_pmic_xfer(cpm, MALIBU_CPM_PMIC_SVC_RTC, 0,
					   MALIBU_CPM_RTC_OP_READ_TIME, 0, 0,
					   &val1, NULL);
		if (ret)
			return ret;
		rtc_time64_to_tm((time64_t)val1 + MALIBU_CPM_RTC_EPOCH_2020, tm);
		return 0;
	case MALIBU_CPM_RTC_SET_TIME:
		t = rtc_tm_to_time64(tm);
		if (t < MALIBU_CPM_RTC_EPOCH_2020 ||
		    t - MALIBU_CPM_RTC_EPOCH_2020 > U32_MAX)
			return -EINVAL;
		return malibu_cpm_pmic_xfer(cpm, MALIBU_CPM_PMIC_SVC_RTC, 0,
					    MALIBU_CPM_RTC_OP_SET_TIME,
					    (u32)(t - MALIBU_CPM_RTC_EPOCH_2020),
					    0, NULL, NULL);
	case MALIBU_CPM_RTC_READ_ALARM:
		ret = malibu_cpm_pmic_xfer(cpm, MALIBU_CPM_PMIC_SVC_RTC, 0,
					   MALIBU_CPM_RTC_OP_READ_ALARM, 0, 0,
					   &val1, &val2);
		if (ret)
			return ret;
		alrm->enabled = !!val1;
		alrm->pending = 0;
		rtc_time64_to_tm((time64_t)val2 + MALIBU_CPM_RTC_EPOCH_2020,
				 &alrm->time);
		return 0;
	case MALIBU_CPM_RTC_SET_ALARM:
		t = rtc_tm_to_time64(&alrm->time);
		if (t < MALIBU_CPM_RTC_EPOCH_2020 ||
		    t - MALIBU_CPM_RTC_EPOCH_2020 > U32_MAX)
			return -EINVAL;
		return malibu_cpm_pmic_xfer(cpm, MALIBU_CPM_PMIC_SVC_RTC, 0,
					    MALIBU_CPM_RTC_OP_SET_ALARM,
					    alrm->enabled ? 1 : 0,
					    (u32)(t - MALIBU_CPM_RTC_EPOCH_2020),
					    NULL, NULL);
	case MALIBU_CPM_RTC_ALARM_IRQ_ENABLE:
		return malibu_cpm_pmic_xfer(cpm, MALIBU_CPM_PMIC_SVC_RTC, 0,
					    MALIBU_CPM_RTC_OP_ALARM_IRQ_EN,
					    enabled ? 1 : 0, 0, NULL, NULL);
	default:
		return -EINVAL;
	}
#else
	return -EOPNOTSUPP;
#endif
}
EXPORT_SYMBOL_GPL(malibu_cpm_rtc_xfer);

struct malibu_cpm_usb2_rail {
	struct regulator_desc desc;
	u8 voltage_selector;
	bool must_be_on;
	bool optional;
};

static int malibu_cpm_pmic_request(struct malibu_cpm *cpm, u8 service,
				   unsigned int id, unsigned int op,
				   u32 argument, u32 *value)
{
	return malibu_cpm_pmic_xfer(cpm, service, id, op, argument, 0, value,
				    NULL);
}

static int malibu_cpm_rail_request(struct malibu_cpm *cpm, unsigned int id,
				   unsigned int op, u32 argument, u32 *value)
{
	return malibu_cpm_pmic_request(cpm, MALIBU_CPM_PMIC_SVC_REGULATOR, id,
				       op, argument, value);
}

/**
 * malibu_cpm_gpio_xfer - dispatch a DA9188 GPIO or vGPIO operation via CPM
 * @supplier: parent CPM device (google,malibu-cpm-io)
 * @op: GPIO operation selector
 * @pin: physical (0..18) or virtual (19..49) DA9188 GPIO index
 * @arg: operation argument (direction or output value)
 * @reply: optional output word for read/direction operations
 */
int malibu_cpm_gpio_xfer(struct device *supplier, enum malibu_cpm_gpio_op op,
			 u16 pin, u32 arg, u32 *reply)
{
	struct malibu_cpm *cpm;

	if (!supplier)
		return -EINVAL;

	switch (op) {
	case MALIBU_CPM_GPIO_GET_DIR:
	case MALIBU_CPM_GPIO_SET_DIR:
	case MALIBU_CPM_GPIO_GET_VAL:
	case MALIBU_CPM_GPIO_SET_VAL:
		break;
	default:
		return -EINVAL;
	}

	guard(device)(supplier);
	if (supplier->driver != &malibu_cpm_driver.driver)
		return -EPROBE_DEFER;

	cpm = dev_get_drvdata(supplier);
	if (!cpm)
		return -EPROBE_DEFER;

	return malibu_cpm_pmic_request(cpm, MALIBU_CPM_PMIC_SVC_GPIO, pin, op,
				       arg, reply);
}
EXPORT_SYMBOL_GPL(malibu_cpm_gpio_xfer);

static int malibu_cpm_rail_state(struct malibu_cpm *cpm, unsigned int id)
{
	u32 value;
	int ret;

	ret = malibu_cpm_rail_request(cpm, id, MALIBU_CPM_RAIL_GET_ENABLED, 0, &value);
	if (ret)
		return ret;

	/* The status result must be a boolean before exposing it to the core. */
	if (value > 1)
		return -EPROTO;
	return value;
}

static int malibu_cpm_rail_is_enabled(struct regulator_dev *rdev)
{
	return malibu_cpm_rail_state(rdev_get_drvdata(rdev), rdev_get_id(rdev));
}

static int malibu_cpm_usb2_rail_set_enabled(struct regulator_dev *rdev, bool enable)
{
	unsigned int id = rdev_get_id(rdev);

	if (id != MALIBU_CPM_LDO_19M && id != MALIBU_CPM_LDO_18S)
		return -EOPNOTSUPP;

	return malibu_cpm_rail_request(rdev_get_drvdata(rdev), id,
				       MALIBU_CPM_RAIL_SET_ENABLED, enable, NULL);
}

static int malibu_cpm_usb2_rail_enable(struct regulator_dev *rdev)
{
	return malibu_cpm_usb2_rail_set_enabled(rdev, true);
}

static int malibu_cpm_usb2_rail_disable(struct regulator_dev *rdev)
{
	return malibu_cpm_usb2_rail_set_enabled(rdev, false);
}

static const struct regulator_ops malibu_cpm_usb2_switchable_ops = {
	.enable = malibu_cpm_usb2_rail_enable,
	.disable = malibu_cpm_usb2_rail_disable,
	.is_enabled = malibu_cpm_rail_is_enabled,
};

static const struct regulator_ops malibu_cpm_usb2_observe_ops = {
	.is_enabled = malibu_cpm_rail_is_enabled,
};

static const struct malibu_cpm_usb2_rail malibu_cpm_usb2_rails[] = {
	{
		.desc = {
			.name = "ldo_19m",
			.of_match = "ldo-19m",
			.regulators_node = "regulators",
			.id = MALIBU_CPM_LDO_19M,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &malibu_cpm_usb2_switchable_ops,
			.n_voltages = 1,
			.fixed_uV = 3300000,
		},
		.voltage_selector = 210,
	}, {
		.desc = {
			.name = "buck_12s",
			.of_match = "buck-12s",
			.regulators_node = "regulators",
			.id = 0x34,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &malibu_cpm_usb2_observe_ops,
			.n_voltages = 1,
			.fixed_uV = 1850000,
		},
		.voltage_selector = 105,
		.must_be_on = true,
	}, {
		.desc = {
			.name = "ldo_18s",
			.of_match = "ldo-18s",
			.regulators_node = "regulators",
			.id = MALIBU_CPM_LDO_18S,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &malibu_cpm_usb2_switchable_ops,
			.n_voltages = 1,
			.fixed_uV = 3100000,
		},
		.voltage_selector = 190,
		.optional = true,
	}, {
		.desc = {
			.name = "ldo_12s",
			.of_match = "ldo-12s",
			.regulators_node = "regulators",
			.id = 0x42,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &malibu_cpm_usb2_observe_ops,
			.n_voltages = 1,
			.fixed_uV = 1200000,
		},
		.voltage_selector = 160,
		.must_be_on = true,
	},
};

static int malibu_cpm_verify_usb2_rail(struct malibu_cpm *cpm,
				       const struct malibu_cpm_usb2_rail *rail)
{
	u32 selector;
	int ret;

	ret = malibu_cpm_rail_request(cpm, rail->desc.id, MALIBU_CPM_RAIL_GET_SELECTOR, 0,
				      &selector);
	if (ret)
		return ret;
	if (selector != rail->voltage_selector)
		return -ERANGE;

	ret = malibu_cpm_rail_state(cpm, rail->desc.id);
	if (ret < 0)
		return ret;
	if (!ret && rail->must_be_on)
		return -ENODEV;
	return 0;
}

static int malibu_cpm_register_usb2_rails(struct malibu_cpm *cpm)
{
	const struct regulator_config config = {
		.dev = cpm->dev,
		.driver_data = cpm,
	};
	struct device_node *regulators __free(device_node) =
		of_get_child_by_name(cpm->dev->of_node, "regulators");
	const struct malibu_cpm_usb2_rail *rail;
	struct regulator_dev *rdev;
	void *group;
	unsigned int present = 0;
	unsigned int i;
	int ret;

	if (!regulators || !of_device_is_available(regulators))
		return 0;

	for (i = 0; i < ARRAY_SIZE(malibu_cpm_usb2_rails); i++) {
		struct device_node *node __free(device_node) = NULL;

		rail = &malibu_cpm_usb2_rails[i];
		node = of_get_child_by_name(regulators, rail->desc.of_match);
		if (!node || !of_device_is_available(node)) {
			if (rail->optional)
				continue;
			return dev_err_probe(cpm->dev, -EINVAL, "missing USB2 rail %s\n",
					     rail->desc.name);
		}
		ret = malibu_cpm_verify_usb2_rail(cpm, rail);
		if (ret)
			return dev_err_probe(cpm->dev, ret, "unusable USB2 rail %s\n",
					     rail->desc.name);
		present |= BIT(i);
	}

	group = devres_open_group(cpm->dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(malibu_cpm_usb2_rails); i++) {
		if (!(present & BIT(i)))
			continue;
		rail = &malibu_cpm_usb2_rails[i];
		rdev = devm_regulator_register(cpm->dev, &rail->desc, &config);
		if (IS_ERR(rdev)) {
			devres_release_group(cpm->dev, group);
			return dev_err_probe(cpm->dev, PTR_ERR(rdev), "registering USB2 rail %s\n",
					     rail->desc.name);
		}
	}

	devres_remove_group(cpm->dev, group);
	return 0;
}

static int malibu_cpm_register_rail_group(struct malibu_cpm *cpm,
					  const char *node_name,
					  const struct regulator_desc *descs,
					  size_t count)
{
	const struct regulator_config config = {
		.dev = cpm->dev,
		.driver_data = cpm,
	};
	struct device_node *regulators __free(device_node) =
		of_get_child_by_name(cpm->dev->of_node, node_name);
	struct regulator_dev *rdev;
	void *group;
	size_t i;

	if (!regulators || !of_device_is_available(regulators))
		return 0;

	for (i = 0; i < count; i++) {
		struct device_node *node __free(device_node) =
			of_get_child_by_name(regulators, descs[i].of_match);

		if (!node || !of_device_is_available(node))
			return -EINVAL;
	}

	group = devres_open_group(cpm->dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	for (i = 0; i < count; i++) {
		rdev = devm_regulator_register(cpm->dev, &descs[i], &config);
		if (IS_ERR(rdev)) {
			devres_release_group(cpm->dev, group);
			return PTR_ERR(rdev);
		}
	}
	devres_remove_group(cpm->dev, group);
	return 0;
}

static int malibu_cpm_ufs_get_voltage_sel(struct regulator_dev *rdev)
{
	u32 selector;
	int ret;

	ret = malibu_cpm_rail_request(rdev_get_drvdata(rdev), rdev_get_id(rdev),
				      MALIBU_CPM_RAIL_GET_SELECTOR, 0, &selector);
	if (ret)
		return ret;
	if (selector > U8_MAX)
		return -EPROTO;

	return selector;
}

static int malibu_cpm_ufs_set_voltage_sel(struct regulator_dev *rdev, unsigned int selector)
{
	int id = rdev_get_id(rdev);

	/* The device GPIO switches the rails. Only their D1 voltages are writable. */
	switch (id) {
	case MALIBU_CPM_BUCK_11S:
		if (selector != 170)
			return -EINVAL;
		break;
	case MALIBU_CPM_BUCK_13S:
		if (selector != 192)
			return -EINVAL;
		break;
	default:
		return -EOPNOTSUPP;
	}

	return malibu_cpm_rail_request(rdev_get_drvdata(rdev), id,
				       MALIBU_CPM_RAIL_SET_SELECTOR, selector, NULL);
}

static const struct regulator_ops malibu_cpm_ufs_analog_ops = {
	.is_enabled = malibu_cpm_rail_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
	.get_voltage_sel = malibu_cpm_ufs_get_voltage_sel,
};

static const struct regulator_ops malibu_cpm_ufs_buck_ops = {
	.is_enabled = malibu_cpm_rail_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
	.get_voltage_sel = malibu_cpm_ufs_get_voltage_sel,
	.set_voltage_sel = malibu_cpm_ufs_set_voltage_sel,
};

static int malibu_cpm_ufs_rail_init(struct regulator_dev *rdev, struct regulator_config *config)
{
	/* Apply the board voltage only when the host asks for it. */
	rdev->constraints->apply_uV = false;
	if (rdev->desc->ops->set_voltage_sel)
		rdev->constraints->valid_ops_mask |= REGULATOR_CHANGE_VOLTAGE;

	return 0;
}

#define MALIBU_UFS_RAIL(_name, _match, _id, _min, _step, _type) {		\
	.name = (_name),							\
	.of_match = (_match),						\
	.regulators_node = "ufs-regulators",				\
	.id = (_id),							\
	.min_uV = (_min),							\
	.uV_step = (_step),						\
	.n_voltages = 256,						\
	.init_cb = malibu_cpm_ufs_rail_init,				\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.ops = &malibu_cpm_ufs_ ## _type ## _ops,				\
}

static const struct regulator_desc malibu_cpm_ufs_rails[] = {
	MALIBU_UFS_RAIL("ldo_1s", "ldo-1s", MALIBU_CPM_LDO_1S, 400000, 5000, analog),
	MALIBU_UFS_RAIL("ldo_24s", "ldo-24s", MALIBU_CPM_LDO_24S, 400000, 5000, analog),
	MALIBU_UFS_RAIL("buck_11s", "buck-11s", MALIBU_CPM_BUCK_11S, 800000, 10000, buck),
	MALIBU_UFS_RAIL("buck_13s", "buck-13s", MALIBU_CPM_BUCK_13S, 240000, 5000, buck),
};

static int malibu_cpm_register_ufs_rails(struct malibu_cpm *cpm)
{
	return malibu_cpm_register_rail_group(cpm, "ufs-regulators",
					      malibu_cpm_ufs_rails,
					      ARRAY_SIZE(malibu_cpm_ufs_rails));
}

static int malibu_cpm_touch_rail_set_enabled(struct regulator_dev *rdev,
					     bool enable)
{
	return malibu_cpm_rail_request(rdev_get_drvdata(rdev),
				       rdev_get_id(rdev),
				       MALIBU_CPM_RAIL_SET_ENABLED, enable,
				       NULL);
}

static int malibu_cpm_touch_rail_enable(struct regulator_dev *rdev)
{
	return malibu_cpm_touch_rail_set_enabled(rdev, true);
}

static int malibu_cpm_touch_rail_disable(struct regulator_dev *rdev)
{
	return malibu_cpm_touch_rail_set_enabled(rdev, false);
}

static const struct regulator_ops malibu_cpm_touch_rail_ops = {
	.enable = malibu_cpm_touch_rail_enable,
	.disable = malibu_cpm_touch_rail_disable,
	.is_enabled = malibu_cpm_rail_is_enabled,
};

#define MALIBU_TOUCH_RAIL(_name, _match, _id, _uv) {		\
	.name = (_name),					\
	.of_match = (_match),					\
	.regulators_node = "touch-regulators",			\
	.id = (_id),						\
	.type = REGULATOR_VOLTAGE,				\
	.owner = THIS_MODULE,					\
	.ops = &malibu_cpm_touch_rail_ops,			\
	.n_voltages = 1,					\
	.fixed_uV = (_uv),					\
}

static const struct regulator_desc malibu_cpm_touch_rails[] = {
	MALIBU_TOUCH_RAIL("ldo_26s", "ldo-26s", MALIBU_CPM_LDO_26S, 3300000),
	MALIBU_TOUCH_RAIL("ldo_27s", "ldo-27s", MALIBU_CPM_LDO_27S, 1800000),
};

static int malibu_cpm_register_touch_rails(struct malibu_cpm *cpm)
{
	return malibu_cpm_register_rail_group(cpm, "touch-regulators",
					      malibu_cpm_touch_rails,
					      ARRAY_SIZE(malibu_cpm_touch_rails));
}

static const struct regulator_desc malibu_cpm_camera_rails[] = {
	{
		.name = "ldo_22s",
		.of_match = "ldo-22s",
		.regulators_node = "camera-regulators",
		.id = MALIBU_CPM_LDO_22S,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.ops = &malibu_cpm_touch_rail_ops,
		.n_voltages = 1,
		.fixed_uV = 1850000,
	},
};

static int malibu_cpm_register_camera_rails(struct malibu_cpm *cpm)
{
	return malibu_cpm_register_rail_group(cpm, "camera-regulators",
					      malibu_cpm_camera_rails,
					      ARRAY_SIZE(malibu_cpm_camera_rails));
}

static int malibu_cpm_lpcm_request(struct malibu_cpm *cpm, u32 command, u32 arg,
				   unsigned int timeout_ms, s32 *status)
{
	const u32 payload[] = { command, arg, 0 };
	u32 reply[3];
	int ret;

	ret = malibu_cpm_request(cpm, MALIBU_CPM_LPCM_DESTINATION, payload, timeout_ms, 0, reply);
	if (!ret)
		*status = (s32)reply[0];
	return ret;
}

static int malibu_cpm_translate_error(s32 reply, bool clock)
{
	switch (reply) {
	case 0:
		return 0;
	case -1:
		return -ESERVERFAULT;
	case -3:
		return clock ? -ENODATA : -EPROTO;
	case -8:
		return -EINVAL;
	case -13:
		return -ETIMEDOUT;
	default:
		return -EPROTO;
	}
}

static u32 malibu_cpm_command(u8 service, u8 domain, u8 resource, u8 op)
{
	return ((u32)op << 24) | ((u32)resource << 16) | ((u32)domain << 8) | service;
}

static int malibu_cpm_clock_gate(struct malibu_cpm_clock *clock, unsigned int op)
{
	u32 command = malibu_cpm_command(MALIBU_CPM_CLOCK_SERVICE, clock->domain,
					clock->resource, op);
	s32 reply;
	int ret;

	ret = malibu_cpm_lpcm_request(clock->cpm, command, 1, MALIBU_CPM_CLOCK_TIMEOUT_MS, &reply);
	if (ret)
		return ret;
	return malibu_cpm_translate_error(reply, true);
}

static int malibu_cpm_clock_prepare(struct clk_hw *hw)
{
	return malibu_cpm_clock_gate(container_of(hw, struct malibu_cpm_clock, hw), 0);
}

static void malibu_cpm_clock_unprepare(struct clk_hw *hw)
{
	struct malibu_cpm_clock *clock = container_of(hw, struct malibu_cpm_clock, hw);
	int ret;

	ret = malibu_cpm_clock_gate(clock, 1);
	if (ret)
		dev_err_ratelimited(clock->cpm->dev, "failed to unprepare clock %s: %d\n",
				    clk_hw_get_name(hw), ret);
}

static unsigned long malibu_cpm_clock_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct malibu_cpm_clock *clock = container_of(hw, struct malibu_cpm_clock, hw);
	u32 command = malibu_cpm_command(MALIBU_CPM_CLOCK_SERVICE, clock->domain,
					clock->resource, 3);
	s32 reply;
	int ret;

	ret = malibu_cpm_lpcm_request(clock->cpm, command, 0, MALIBU_CPM_CLOCK_TIMEOUT_MS, &reply);
	if (!ret && reply >= 0)
		return reply;
	if (!ret)
		ret = malibu_cpm_translate_error(reply, true);
	dev_err_ratelimited(clock->cpm->dev, "failed to read clock %s rate: %d\n",
			    clk_hw_get_name(hw), ret);
	return 0;
}

static unsigned long malibu_cpm_display_clock_rate(struct clk_hw *hw,
						   unsigned long parent_rate)
{
	struct malibu_cpm_clock *clock = container_of(hw, struct malibu_cpm_clock, hw);
	u32 command = malibu_cpm_command(MALIBU_CPM_CLOCK_SERVICE, clock->domain,
					clock->resource, MALIBU_CPM_CLOCK_GET_RATE);
	s32 reply;
	int ret;

	ret = malibu_cpm_lpcm_request(clock->cpm, command, 0, MALIBU_CPM_CLOCK_TIMEOUT_MS, &reply);
	if (!ret && reply >= 0)
		return reply;
	return 0;
}

static int malibu_cpm_display_clock_determine_rate(struct clk_hw *hw,
						   struct clk_rate_request *req)
{
	struct malibu_cpm_clock *clock = container_of(hw, struct malibu_cpm_clock, hw);
	unsigned long best = 0;
	size_t i;

	if (!clock->num_rates)
		return -EINVAL;

	for (i = 0; i < clock->num_rates; i++) {
		unsigned long r = clock->rates[i];

		if (r < req->min_rate || r > req->max_rate)
			continue;
		best = r;
		if (r >= req->rate)
			break;
	}
	if (!best)
		return -EINVAL;
	req->rate = best;
	return 0;
}

static int malibu_cpm_display_clock_set_rate(struct clk_hw *hw, unsigned long rate,
					     unsigned long parent_rate)
{
	struct malibu_cpm_clock *clock = container_of(hw, struct malibu_cpm_clock, hw);
	u32 command = malibu_cpm_command(MALIBU_CPM_CLOCK_SERVICE, clock->domain,
					 clock->resource, MALIBU_CPM_CLOCK_SET_RATE);
	s32 reply;
	int ret;

	if (rate > U32_MAX)
		return -EINVAL;

	ret = malibu_cpm_lpcm_request(clock->cpm, command, (u32)rate,
				      MALIBU_CPM_CLOCK_TIMEOUT_MS, &reply);
	if (ret)
		return ret;
	return malibu_cpm_translate_error(reply, true);
}

static const struct clk_ops malibu_cpm_clock_ops = {
	.prepare = malibu_cpm_clock_prepare,
	.unprepare = malibu_cpm_clock_unprepare,
	.recalc_rate = malibu_cpm_clock_rate,
};

/* CPM sequences DPU LPCM/GPCM clock gating internally with MBFS power_req. */
static const struct clk_ops malibu_cpm_display_clock_ops = {
	.recalc_rate = malibu_cpm_display_clock_rate,
	.determine_rate = malibu_cpm_display_clock_determine_rate,
	.set_rate = malibu_cpm_display_clock_set_rate,
};

static const struct clk_ops malibu_cpm_mclk_clock_ops = {
	.prepare = malibu_cpm_clock_prepare,
	.unprepare = malibu_cpm_clock_unprepare,
	.recalc_rate = malibu_cpm_clock_rate,
	.determine_rate = malibu_cpm_display_clock_determine_rate,
	.set_rate = malibu_cpm_display_clock_set_rate,
};

static unsigned long malibu_cpm_ufs_mphy_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	return 38400000;
}

static const struct clk_ops malibu_cpm_ufs_clock_ops = {
	.prepare = malibu_cpm_clock_prepare,
	.unprepare = malibu_cpm_clock_unprepare,
};

static const struct clk_ops malibu_cpm_ufs_mphy_ops = {
	.prepare = malibu_cpm_clock_prepare,
	.unprepare = malibu_cpm_clock_unprepare,
	.recalc_rate = malibu_cpm_ufs_mphy_rate,
};

static bool malibu_cpm_reset_valid(unsigned long id)
{
	return id < ARRAY_SIZE(malibu_cpm_resets) && malibu_cpm_resets[id].domain;
}

static int malibu_cpm_reset_xlate(struct reset_controller_dev *rcdev,
				  const struct of_phandle_args *spec)
{
	if (spec->args_count != 1 || !malibu_cpm_reset_valid(spec->args[0]))
		return -EINVAL;
	return spec->args[0];
}

static int malibu_cpm_reset_set(struct reset_controller_dev *rcdev,
				unsigned long id, unsigned int op)
{
	struct malibu_cpm *cpm = container_of(rcdev, struct malibu_cpm, reset);
	u32 command;
	s32 reply;
	int ret;

	if (!malibu_cpm_reset_valid(id))
		return -EINVAL;
	command = malibu_cpm_command(MALIBU_CPM_RESET_SERVICE, malibu_cpm_resets[id].domain,
				     malibu_cpm_resets[id].resource, op);
	ret = malibu_cpm_lpcm_request(cpm, command, 0, MALIBU_CPM_RESET_TIMEOUT_MS, &reply);
	if (ret)
		return ret;
	return malibu_cpm_translate_error(reply, false);
}

static int malibu_cpm_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return malibu_cpm_reset_set(rcdev, id, 0);
}

static int malibu_cpm_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return malibu_cpm_reset_set(rcdev, id, 1);
}

static const struct reset_control_ops malibu_cpm_reset_ops = {
	.assert = malibu_cpm_reset_assert,
	.deassert = malibu_cpm_reset_deassert,
};

static int malibu_mbfs_request(struct malibu_cpm *cpm, const u32 *payload, u32 *reply)
{
	return malibu_cpm_request(cpm, MALIBU_MBFS_DESTINATION, payload,
				  MALIBU_MBFS_TIMEOUT_MS, 0, reply);
}

static int malibu_mbfs_lookup(struct malibu_cpm *cpm, u32 parent, const char *name, u32 *handle)
{
	char key[MALIBU_MBFS_NAME_SIZE] = {};
	u32 payload[3], reply[3];
	u32 tail_lo, tail_hi;
	int ret;

	if (strscpy(key, name, sizeof(key)) < 0)
		return -EINVAL;

	tail_lo = get_unaligned_le32(key + 8);
	tail_hi = get_unaligned_le32(key + 12);
	payload[0] = MALIBU_MBFS_LOOKUP | parent;
	payload[1] = get_unaligned_le32(key);
	payload[2] = get_unaligned_le32(key + 4);
	ret = malibu_mbfs_request(cpm, payload, reply);
	if (ret)
		return ret;
	if (FIELD_GET(MALIBU_MBFS_STATUS, reply[0]))
		return -ENOENT;
	if (reply[1] != tail_lo || reply[2] != tail_hi) {
		payload[0] = MALIBU_MBFS_LOOKUP_TAIL | FIELD_GET(MALIBU_MBFS_HANDLE, reply[0]);
		payload[1] = tail_lo;
		payload[2] = tail_hi;
		ret = malibu_mbfs_request(cpm, payload, reply);
		if (ret)
			return ret;
		if (FIELD_GET(MALIBU_MBFS_STATUS, reply[0]))
			return -ENOENT;
	}
	*handle = FIELD_GET(MALIBU_MBFS_HANDLE, reply[0]);
	return 0;
}

static int malibu_mbfs_root(struct malibu_cpm *cpm, u32 *root)
{
	static const char * const path[] = { "syspm", "clients", "vm1" };
	u32 payload[3] = {}, reply[3];
	int i, ret;

	ret = malibu_mbfs_request(cpm, payload, reply);
	if (ret)
		return ret;
	if (FIELD_GET(MALIBU_MBFS_STATUS, reply[0]) || !reply[1] || reply[1] > U16_MAX)
		return -ENODEV;

	payload[0] = MALIBU_MBFS_ROOT;
	ret = malibu_mbfs_request(cpm, payload, reply);
	if (ret)
		return ret;
	if (FIELD_GET(MALIBU_MBFS_STATUS, reply[0]))
		return -ENOENT;
	*root = FIELD_GET(MALIBU_MBFS_HANDLE, reply[0]);

	for (i = 0; i < ARRAY_SIZE(path); i++) {
		ret = malibu_mbfs_lookup(cpm, *root, path[i], root);
		if (ret)
			return ret;
	}
	return 0;
}

static int malibu_mbfs_read_domain(struct malibu_cpm_domain *domain, bool *on)
{
	const u32 payload[] = { MALIBU_MBFS_READ | domain->handle, 0, 0 };
	u32 reply[3];
	int ret;

	ret = malibu_mbfs_request(domain->cpm, payload, reply);
	if (ret)
		return ret;
	if (FIELD_GET(MALIBU_MBFS_STATUS, reply[0]))
		return -EREMOTEIO;
	if (reply[2] || reply[1] > 1)
		return -EPROTO;
	*on = reply[1];
	return 0;
}

static int malibu_mbfs_set_domain(struct malibu_cpm_domain *domain, bool on)
{
	unsigned long timeout = msecs_to_jiffies(MALIBU_MBFS_TRANSITION_MS);
	struct malibu_cpm *cpm = domain->cpm;
	const u32 payload[] = { MALIBU_MBFS_WRITE | domain->handle, on, 0 };
	u32 reply[3], status;
	bool actual;
	int ret;

	guard(mutex)(&cpm->transition_lock);
	if (READ_ONCE(cpm->shutting_down))
		return -ESHUTDOWN;
	if (cpm->transition_stalled)
		return -ETIMEDOUT;
	if (READ_ONCE(cpm->remote_reset))
		return -EPROTO;

	ret = malibu_cpm_request(cpm, MALIBU_MBFS_DESTINATION, payload,
				 MALIBU_MBFS_TIMEOUT_MS, domain->id, reply);
	if (!ret) {
		status = FIELD_GET(MALIBU_MBFS_STATUS, reply[0]);
		if (status == MALIBU_MBFS_DEFERRED) {
			if (!wait_for_completion_timeout(&cpm->transition_done, timeout)) {
				malibu_mba_poll_and_outstanding(cpm->rx);
				if (!try_wait_for_completion(&cpm->transition_done))
					ret = -ETIMEDOUT;
			}
		} else if (status) {
			ret = -EREMOTEIO;
		}
	}
	scoped_guard(spinlock_irqsave, &cpm->response_lock) {
		if (ret == -ETIMEDOUT && !cpm->awaiting_transition)
			ret = 0;
		cpm->awaiting_transition = false;
		if (!ret && cpm->remote_reset)
			ret = -EPROTO;
	}
	if (ret == -ETIMEDOUT && READ_ONCE(cpm->stalled))
		cpm->transition_stalled = true;
	if (ret)
		return ret;

	/* A notification carries a resource ID without a transaction token. */
	ret = malibu_mbfs_read_domain(domain, &actual);
	if (!ret && actual != on)
		ret = -EIO;
	if (ret && (ret != -ETIMEDOUT || READ_ONCE(cpm->stalled)))
		cpm->transition_stalled = true;
	return ret;
}

static bool display_be_selector4_gate;
module_param(display_be_selector4_gate, bool, 0400);
MODULE_PARM_DESC(display_be_selector4_gate, "Sample DPU LPCM selector 4 gate around BE votes");

static bool malibu_mbfs_trace_be_gate(const struct malibu_cpm_domain *domain)
{
	return display_be_selector4_gate && domain->id == MALIBU_MBFS_DISPLAY_BE_ID;
}

static int malibu_cpm_read_display_gate(struct malibu_cpm *cpm, u8 selector, s32 *reply)
{
	u32 command = malibu_cpm_command(MALIBU_CPM_CLOCK_SERVICE,
					 MALIBU_CPM_DISPLAY_DOMAIN, selector,
					 MALIBU_CPM_CLOCK_GET_STATUS);

	/* D1 status op 2 with bit 0 set compares this cell's gate acknowledgment. */
	return malibu_cpm_lpcm_request(cpm, command, BIT(0), MALIBU_CPM_CLOCK_TIMEOUT_MS, reply);
}

static int malibu_cpm_sample_be_gate(struct malibu_cpm *cpm, const char *phase)
{
	s32 reply;
	int ret;

	ret = malibu_cpm_read_display_gate(cpm, MALIBU_CPM_DISPLAY_BE_CLOCK, &reply);
	if (ret)
		dev_info(cpm->dev, "display-be-selector4-gate: %s transport=%d\n", phase, ret);
	else
		dev_info(cpm->dev, "display-be-selector4-gate: %s firmware=%d\n", phase, reply);
	return ret;
}

int malibu_cpm_check_be_csr(struct device *supplier)
{
	static const struct {
		const char *name;
		bool expected;
	} votes[] = {
		{ "dpu.v", true }, { "DpuBe.v", true },
		{ "DpuFe0.v", false }, { "DpuFe1.v", false },
		{ "DpuDsi0.v", false }, { "DpuDsi1.v", false },
		{ "DpuDp0.v", false },
	};
	struct malibu_cpm *cpm;
	unsigned int i;
	s32 gate;
	int ret;

	if (!display_be_selector4_gate ||
	    !of_machine_is_compatible("google,malibu") ||
	    !of_device_is_compatible(supplier->of_node, "google,malibu-cpm-io"))
		return -EOPNOTSUPP;

	guard(device)(supplier);
	cpm = dev_get_drvdata(supplier);
	if (!cpm || !cpm->mbfs_root)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(votes); i++) {
		u32 handle;
		bool on;

		ret = malibu_mbfs_lookup(cpm, cpm->mbfs_root, votes[i].name, &handle);
		if (!ret)
			ret = malibu_mbfs_read_domain(&(struct malibu_cpm_domain){
				.cpm = cpm,
				.handle = handle,
			}, &on);
		if (ret)
			return ret;
		dev_info(supplier, "display-be-csr: %s AP vote=%u\n", votes[i].name, on);
		if (on != votes[i].expected)
			return -EBUSY;
	}

	ret = malibu_cpm_read_display_gate(cpm, MALIBU_CPM_DISPLAY_BE_CLOCK, &gate);
	if (ret)
		return ret;
	dev_info(supplier, "display-be-csr: powered selector 4 gate=%d\n", gate);
	return gate == 1 ? 0 : -EIO;
}
EXPORT_SYMBOL_GPL(malibu_cpm_check_be_csr);

static int malibu_mbfs_reset_inherited_ufs_prep(struct malibu_cpm_domain *domain)
{
	struct malibu_cpm *cpm = domain->cpm;
	struct malibu_cpm_domain core = { .cpm = cpm };
	bool core_on = false;
	int ret;

	ret = malibu_mbfs_lookup(cpm, cpm->mbfs_root, "HsioSUfs.v", &core.handle);
	if (ret)
		return ret;
	ret = malibu_mbfs_read_domain(&core, &core_on);
	if (ret || core_on)
		return ret;

	/*
	 * ABL leaves HsioSUfsPrep.v inherited ON while HsioSUfs.v is OFF;
	 * cycle prep OFF so the 0x13 -> 0x12 transition powers the PHY cleanly.
	 * An acknowledged MBFS OFF precedes the physical wrapper/PHY PSM1
	 * settle (observed up to ~10 ms in c6cf13436), so allow 10-12 ms
	 * before re-enabling HsioSUfsPrep.v.
	 */
	ret = malibu_mbfs_set_domain(domain, false);
	if (ret)
		return ret;
	usleep_range(10000, 12000);
	return 0;
}

static int malibu_mbfs_power_on(struct generic_pm_domain *genpd)
{
	struct malibu_cpm_domain *domain = container_of(genpd, struct malibu_cpm_domain, genpd);
	bool trace_be_gate = malibu_mbfs_trace_be_gate(domain);
	bool on;
	int ret;

	if (!domain->lazy)
		return malibu_mbfs_set_domain(domain, true);

	/* Leave domains inherited from the bootloader in their original state. */
	ret = malibu_mbfs_lookup(domain->cpm, domain->cpm->mbfs_root, genpd->name,
				 &domain->handle);
	if (ret)
		return ret;
	ret = malibu_mbfs_read_domain(domain, &on);
	if (ret)
		return ret;
	if (on) {
		if (domain->id != 0x222)
			return 0;
		ret = malibu_mbfs_reset_inherited_ufs_prep(domain);
		if (ret)
			return ret;
		ret = malibu_mbfs_read_domain(domain, &on);
		if (ret || on)
			return ret;
	}

	if (trace_be_gate) {
		ret = malibu_cpm_sample_be_gate(domain->cpm, "before-on");
		if (ret)
			return ret;
	}
	ret = malibu_mbfs_set_domain(domain, true);
	if (!ret) {
		domain->powered_here = true;
		if (trace_be_gate)
			malibu_cpm_sample_be_gate(domain->cpm, "after-on");
	}
	return ret;
}

static int malibu_mbfs_power_off(struct generic_pm_domain *genpd)
{
	struct malibu_cpm_domain *domain = container_of(genpd, struct malibu_cpm_domain, genpd);
	bool trace_be_gate = malibu_mbfs_trace_be_gate(domain);
	int ret;

	if (domain->lazy && !domain->powered_here)
		return 0;
	/* Keep disp_smmu powered once dpu.v has been brought up. */
	if (domain->id == MALIBU_MBFS_DISPLAY_WRAPPER_ID)
		return 0;

	if (trace_be_gate)
		malibu_cpm_sample_be_gate(domain->cpm, "before-off");
	ret = malibu_mbfs_set_domain(domain, false);
	if (!ret) {
		domain->powered_here = false;
		if (trace_be_gate)
			malibu_cpm_sample_be_gate(domain->cpm, "after-off");
	}
	return ret;
}

static void malibu_cpm_remove_domain(void *data)
{
	struct malibu_cpm_domain *domain = data;

	WARN_ON(pm_genpd_remove(&domain->genpd));
}

static void malibu_cpm_remove_subdomain(void *data)
{
	struct malibu_cpm_domain *domain = data;

	WARN_ON(pm_genpd_remove_subdomain(&domain->parent->genpd, &domain->genpd));
}

static void malibu_cpm_remove_domains_provider(void *data)
{
	struct malibu_cpm_domains *provider = data;

	if (provider->published)
		of_genpd_del_provider(provider->node);
}

static int malibu_cpm_register_domains(struct malibu_cpm *cpm)
{
	static const struct {
		const char *name;
		u32 id;
		int parent;
		bool active_wakeup;
		bool lazy;
	} domains[] = {
		[MALIBU_CPM_PD_HSION] = { "hsio_n.v", 0x19, MALIBU_MBFS_NO_PARENT },
		[MALIBU_CPM_PD_USB_TOP] = { "HsioNUsb.v", 0x210, MALIBU_CPM_PD_HSION, true },
		[MALIBU_CPM_PD_USB_PSW] = { "HsioNUsbPsw.v", 0x211, MALIBU_CPM_PD_USB_TOP, true },
		[MALIBU_CPM_PD_LSIOE] = { "lsio_e.v", 0x1d, MALIBU_MBFS_NO_PARENT },
		[MALIBU_CPM_PD_LSIOE_CLI] = { "LsioECli.v", 0x230, MALIBU_CPM_PD_LSIOE },
		[MALIBU_CPM_PD_HSIOS] = {
			"hsio_s.v", 0x1a, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_UFS_PREP] = {
			"HsioSUfsPrep.v", 0x222, MALIBU_CPM_PD_HSIOS, .lazy = true,
		},
		[MALIBU_CPM_PD_UFS] = {
			"HsioSUfs.v", 0x220, MALIBU_CPM_PD_UFS_PREP, .lazy = true,
		},
		[MALIBU_CPM_PD_DPU_WRAPPER] = {
			"dpu.v", MALIBU_MBFS_DISPLAY_WRAPPER_ID, MALIBU_MBFS_NO_PARENT,
			.lazy = true,
		},
		[MALIBU_CPM_PD_DPU_BE] = {
			"DpuBe.v", MALIBU_MBFS_DISPLAY_BE_ID, MALIBU_CPM_PD_DPU_WRAPPER,
			.lazy = true,
		},
		[MALIBU_CPM_PD_DSI0] = {
			"DpuDsi0.v", MALIBU_MBFS_DISPLAY_DSI0_ID, MALIBU_CPM_PD_DPU_BE,
			.lazy = true,
		},
		[MALIBU_CPM_PD_AOSS_PG] = {
			"aoss_pg.v", 0x02, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_DPU_FE0] = {
			"DpuFe0.v", MALIBU_MBFS_DISPLAY_FE0_ID, MALIBU_CPM_PD_DPU_BE,
			.lazy = true,
		},
		[MALIBU_CPM_PD_DPU_FE1] = {
			"DpuFe1.v", MALIBU_MBFS_DISPLAY_FE1_ID, MALIBU_CPM_PD_DPU_FE0,
			.lazy = true,
		},
		[MALIBU_CPM_PD_DSI1] = {
			"DpuDsi1.v", MALIBU_MBFS_DISPLAY_DSI1_ID, MALIBU_CPM_PD_DPU_BE,
			.lazy = true,
		},
		[MALIBU_CPM_PD_PCIE] = {
			"pcie.v", 0x20, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_PCIE_TOP] = {
			"PcieTop.v", 0x252, MALIBU_CPM_PD_PCIE, .lazy = true,
		},
		[MALIBU_CPM_PD_PCIE_CTRL1] = {
			"PcieCtrl1.v", 0x251, MALIBU_CPM_PD_PCIE_TOP, .lazy = true,
		},
		[MALIBU_CPM_PD_PCIE_CTRL0] = {
			"PcieCtrl0.v", 0x250, MALIBU_CPM_PD_PCIE_TOP,
			.active_wakeup = true, .lazy = true,
		},
		[MALIBU_CPM_PD_AURDSP] = {
			"aurdsp.v", 0x03, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_GPU] = {
			"gpu.v", 0x17, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_LSIOS] = {
			"lsio_s.v", 0x1e, MALIBU_MBFS_NO_PARENT, .lazy = true,
		},
		[MALIBU_CPM_PD_LSIOS_CLI] = {
			"LsioSCli.v", 0x240, MALIBU_CPM_PD_LSIOS, .lazy = true,
		},
	};
	struct device *dev = cpm->dev;
	struct malibu_cpm_domains *provider;
	bool initially_on[MALIBU_MBFS_DOMAIN_COUNT] = {};
	unsigned int i;
	int ret;

	static_assert(ARRAY_SIZE(domains) == MALIBU_MBFS_DOMAIN_COUNT);

	if (!of_property_present(dev->of_node, "#power-domain-cells"))
		return 0;
	provider = devm_kzalloc(dev, sizeof(*provider), GFP_KERNEL);
	if (!provider)
		return -ENOMEM;

	ret = malibu_mbfs_root(cpm, &cpm->mbfs_root);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(domains); i++) {
		struct malibu_cpm_domain *domain = &provider->domain[i];

		domain->cpm = cpm;
		domain->id = domains[i].id;
		domain->lazy = domains[i].lazy;
		/* Optional domains perform their first lookup at power-on. */
		if (!domain->lazy) {
			ret = malibu_mbfs_lookup(cpm, cpm->mbfs_root, domains[i].name,
						 &domain->handle);
			if (ret)
				return ret;
			ret = malibu_mbfs_read_domain(domain, &initially_on[i]);
			if (ret)
				return ret;
		}

		domain->genpd.name = domains[i].name;
		domain->genpd.power_on = malibu_mbfs_power_on;
		domain->genpd.power_off = malibu_mbfs_power_off;
		if (domains[i].active_wakeup)
			domain->genpd.flags = GENPD_FLAG_ACTIVE_WAKEUP;
		ret = pm_genpd_init(&domain->genpd, NULL, !initially_on[i]);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, malibu_cpm_remove_domain, domain);
		if (ret)
			return ret;
		provider->genpds[i] = &domain->genpd;
	}
	/*
	 * Link subdomains in a second pass so parent genpds are always
	 * initialized even when a child domain uses a lower index (e.g.
	 * MALIBU_CPM_PD_PCIE_CTRL1 < MALIBU_CPM_PD_PCIE_TOP).
	 */
	for (i = 0; i < ARRAY_SIZE(domains); i++) {
		struct malibu_cpm_domain *domain = &provider->domain[i];
		int parent = domains[i].parent;

		if (parent == MALIBU_MBFS_NO_PARENT)
			continue;
		if (parent < 0 || parent >= ARRAY_SIZE(domains))
			return -EINVAL;
		if (initially_on[i] && !initially_on[parent])
			return -EPROTO;

		domain->parent = &provider->domain[parent];
		ret = pm_genpd_add_subdomain(&domain->parent->genpd, &domain->genpd);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, malibu_cpm_remove_subdomain, domain);
		if (ret)
			return ret;
	}
	provider->onecell.domains = provider->genpds;
	provider->onecell.num_domains = ARRAY_SIZE(domains);
	provider->node = dev->of_node;
	ret = devm_add_action_or_reset(dev, malibu_cpm_remove_domains_provider, provider);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_onecell(provider->node, &provider->onecell);
	if (!ret)
		provider->published = true;
	return ret;
}

static int malibu_cpm_register_clocks(struct malibu_cpm *cpm)
{
	static const unsigned long dpu_rates[] = {
		200000000, 356000000, 480000000, 672000000,
	};
	static const unsigned long dsi_pixel_rates[] = {
		50000000, 100000000, 150000000,
	};
	static const unsigned long dsi_phy_rates[] = {
		300000000,
	};
	static const unsigned long mclk_rates[] = {
		24576000, 38400000,
	};
	static const struct {
		const char *name;
		u8 domain;
		u8 resource;
		const struct clk_ops *ops;
		const unsigned long *rates;
		size_t num_rates;
	} gates[] = {
		[MALIBU_CPM_CLK_USBC_STICKY] = { "malibu-usbc-sticky", MALIBU_CPM_HSION_DOMAIN, 0 },
		[MALIBU_CPM_CLK_USBC_NON_STICKY] = {
			"malibu-usbc-non-sticky", MALIBU_CPM_HSION_DOMAIN, 1
		},
		[MALIBU_CPM_CLK_USB2_PHY] = { "malibu-usb2-phy", MALIBU_CPM_HSION_DOMAIN, 4 },
		[MALIBU_CPM_CLK_USB2_APB] = { "malibu-usb2-apb", MALIBU_CPM_HSION_DOMAIN, 7 },
		[MALIBU_CPM_CLK_I2C3] = { "malibu-i2c3", MALIBU_CPM_LSIOE_DOMAIN, 0x6 },
		[MALIBU_CPM_CLK_I2C3_APB] = { "malibu-i2c3-apb", MALIBU_CPM_LSIOE_DOMAIN, 0x14 },
		[MALIBU_CPM_CLK_I2C0] = { "malibu-i2c0", MALIBU_CPM_LSIOE_DOMAIN, 0x0 },
		[MALIBU_CPM_CLK_I2C0_APB] = { "malibu-i2c0-apb", MALIBU_CPM_LSIOE_DOMAIN, 0x0e },
		[MALIBU_CPM_CLK_UFS_GPIO_REF] = {
			"malibu-ufs-gpio-ref", MALIBU_CPM_HSIOS_DOMAIN, 0,
			&malibu_cpm_ufs_clock_ops,
		},
		[MALIBU_CPM_CLK_UFS_MPHY_REF] = {
			"malibu-ufs-mphy-ref", MALIBU_CPM_HSIOS_DOMAIN, 1, &malibu_cpm_ufs_mphy_ops,
		},
		[MALIBU_CPM_CLK_UFS_CORE] = {
			"malibu-ufs-core", MALIBU_CPM_HSIOS_DOMAIN, 3, &malibu_cpm_ufs_clock_ops,
		},
		[MALIBU_CPM_CLK_UFS_DEEP_H8] = {
			"malibu-ufs-deep-h8", MALIBU_CPM_HSIOS_DOMAIN, 4, &malibu_cpm_ufs_clock_ops,
		},
		[MALIBU_CPM_CLK_DSI0_PIXEL] = {
			"malibu-dsi0-pixel", MALIBU_CPM_DISPLAY_DOMAIN,
			MALIBU_CPM_DSI0_PIXEL_CLOCK,
			&malibu_cpm_display_clock_ops,
			dsi_pixel_rates, ARRAY_SIZE(dsi_pixel_rates),
		},
		[MALIBU_CPM_CLK_DSI_PHY] = {
			"malibu-dsi-phy", MALIBU_CPM_DISPLAY_DOMAIN,
			MALIBU_CPM_DSI_PHY_CLOCK,
			&malibu_cpm_display_clock_ops,
			dsi_phy_rates, ARRAY_SIZE(dsi_phy_rates),
		},
		[MALIBU_CPM_CLK_DISPLAY_BE] = {
			"malibu-display-be", MALIBU_CPM_DISPLAY_DOMAIN,
			MALIBU_CPM_DISPLAY_BE_CLOCK,
			&malibu_cpm_display_clock_ops,
			dpu_rates, ARRAY_SIZE(dpu_rates),
		},
		[MALIBU_CPM_CLK_DISPLAY_FE0] = {
			"malibu-display-fe0", MALIBU_CPM_DISPLAY_DOMAIN,
			MALIBU_CPM_DISPLAY_FE0_CLOCK,
			&malibu_cpm_display_clock_ops,
			dpu_rates, ARRAY_SIZE(dpu_rates),
		},
		[MALIBU_CPM_CLK_AOSS_SPI0] = {
			"malibu-aoss-spi0", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x1c,
		},
		[MALIBU_CPM_CLK_AOSS_SPI0_APB] = {
			"malibu-aoss-spi0-apb", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x0a,
		},
		[MALIBU_CPM_CLK_AOSS_SPI2] = {
			"malibu-aoss-spi2", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x1f,
		},
		[MALIBU_CPM_CLK_AOSS_SPI2_APB] = {
			"malibu-aoss-spi2-apb", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x0d,
		},
		[MALIBU_CPM_CLK_I2C4] = { "malibu-i2c4", MALIBU_CPM_LSIOE_DOMAIN, 0x8 },
		[MALIBU_CPM_CLK_I2C4_APB] = { "malibu-i2c4-apb", MALIBU_CPM_LSIOE_DOMAIN, 0x16 },
		[MALIBU_CPM_CLK_AOSS_I3C0] = {
			"malibu-aoss-i3c0", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x13,
		},
		[MALIBU_CPM_CLK_AOSS_I3C0_APB] = {
			"malibu-aoss-i3c0-apb", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x01,
		},
		[MALIBU_CPM_CLK_AOSS_UART0] = {
			"malibu-aoss-uart0", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x16,
		},
		[MALIBU_CPM_CLK_AOSS_UART0_APB] = {
			"malibu-aoss-uart0-apb", MALIBU_CPM_AOSS_PG_AMB_DOMAIN, 0x04,
		},
		[MALIBU_CPM_CLK_DISPLAY_FE1] = {
			"malibu-display-fe1", MALIBU_CPM_DISPLAY_DOMAIN,
			MALIBU_CPM_DISPLAY_FE1_CLOCK,
			&malibu_cpm_display_clock_ops,
			dpu_rates, ARRAY_SIZE(dpu_rates),
		},
		[MALIBU_CPM_CLK_DPU_CHNL] = {
			"malibu-dpu-chnl", MALIBU_CPM_GPCM_DPU_DOMAIN,
			MALIBU_CPM_DPU_CHNL_CLOCK,
			&malibu_cpm_display_clock_ops,
			dpu_rates, ARRAY_SIZE(dpu_rates),
		},
		[MALIBU_CPM_CLK_LSIOS_M2] = {
			"malibu-lsios-m2", MALIBU_CPM_LSIOS_DOMAIN, 0x03,
			&malibu_cpm_mclk_clock_ops,
			mclk_rates, ARRAY_SIZE(mclk_rates),
		},
		[MALIBU_CPM_CLK_LSIOS_M4] = {
			"malibu-lsios-m4", MALIBU_CPM_LSIOS_DOMAIN, 0x05,
			&malibu_cpm_mclk_clock_ops,
			mclk_rates, ARRAY_SIZE(mclk_rates),
		},
		[MALIBU_CPM_CLK_LSIOS_M5] = {
			"malibu-lsios-m5", MALIBU_CPM_LSIOS_DOMAIN, 0x06,
			&malibu_cpm_mclk_clock_ops,
			mclk_rates, ARRAY_SIZE(mclk_rates),
		},
		[MALIBU_CPM_CLK_LSIOS_M6] = {
			"malibu-lsios-m6", MALIBU_CPM_LSIOS_DOMAIN, 0x07,
			&malibu_cpm_mclk_clock_ops,
			mclk_rates, ARRAY_SIZE(mclk_rates),
		},
		[MALIBU_CPM_CLK_LSIOS_I2C1] = {
			"malibu-lsios-i2c1", MALIBU_CPM_LSIOS_DOMAIN, 0x0b,
		},
		[MALIBU_CPM_CLK_LSIOS_I2C1_APB] = {
			"malibu-lsios-i2c1-apb", MALIBU_CPM_LSIOS_DOMAIN, 0x1e,
		},
		[MALIBU_CPM_CLK_LSIOS_I3C2] = {
			"malibu-lsios-i3c2", MALIBU_CPM_LSIOS_DOMAIN, 0x0e,
		},
		[MALIBU_CPM_CLK_LSIOS_I3C2_APB] = {
			"malibu-lsios-i3c2-apb", MALIBU_CPM_LSIOS_DOMAIN, 0x21,
		},
		[MALIBU_CPM_CLK_LSIOS_I3C3] = {
			"malibu-lsios-i3c3", MALIBU_CPM_LSIOS_DOMAIN, 0x10,
		},
		[MALIBU_CPM_CLK_LSIOS_I3C3_APB] = {
			"malibu-lsios-i3c3-apb", MALIBU_CPM_LSIOS_DOMAIN, 0x23,
		},
		[MALIBU_CPM_CLK_LSIOE_I3C1] = {
			"malibu-lsioe-i3c1", MALIBU_CPM_LSIOE_DOMAIN, 0x03,
		},
		[MALIBU_CPM_CLK_LSIOE_I3C1_APB] = {
			"malibu-lsioe-i3c1-apb", MALIBU_CPM_LSIOE_DOMAIN, 0x11,
		},
		[MALIBU_CPM_CLK_LSIOE_I3C2] = {
			"malibu-lsioe-i3c2", MALIBU_CPM_LSIOE_DOMAIN, 0x05,
		},
		[MALIBU_CPM_CLK_LSIOE_I3C2_APB] = {
			"malibu-lsioe-i3c2-apb", MALIBU_CPM_LSIOE_DOMAIN, 0x13,
		},
	};
	struct clk_hw_onecell_data *clocks;
	unsigned int id;

	clocks = devm_kzalloc(cpm->dev, struct_size(clocks, hws, ARRAY_SIZE(gates)),
			      GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;
	clocks->num = ARRAY_SIZE(gates);

	for (id = 0; id < ARRAY_SIZE(gates); id++) {
		struct clk_init_data init = {
			.name = gates[id].name,
			.ops = gates[id].ops ?: &malibu_cpm_clock_ops,
			.flags = (!gates[id].ops ||
				  gates[id].ops == &malibu_cpm_display_clock_ops ||
				  gates[id].ops == &malibu_cpm_mclk_clock_ops) ?
				 CLK_GET_RATE_NOCACHE : 0,
		};
		struct malibu_cpm_clock *clock;
		int ret;

		if (!gates[id].name) {
			clocks->hws[id] = ERR_PTR(-ENOENT);
			continue;
		}
		clock = devm_kzalloc(cpm->dev, sizeof(*clock), GFP_KERNEL);
		if (!clock)
			return -ENOMEM;
		clock->cpm = cpm;
		clock->rates = gates[id].rates;
		clock->num_rates = gates[id].num_rates;
		clock->domain = gates[id].domain;
		clock->resource = gates[id].resource;
		clock->hw.init = &init;
		ret = devm_clk_hw_register(cpm->dev, &clock->hw);
		if (ret)
			return ret;
		clocks->hws[id] = &clock->hw;
	}
	if (READ_ONCE(cpm->stalled))
		return -ETIMEDOUT;
	if (READ_ONCE(cpm->remote_reset))
		return -EPROTO;
	return devm_of_clk_add_hw_provider(cpm->dev, of_clk_hw_onecell_get, clocks);
}

static void malibu_cpm_free_channel(void *data)
{
	mbox_free_channel(data);
}

static int malibu_cpm_get_channel(struct mbox_client *client, const char *name,
				  struct mbox_chan **out)
{
	struct mbox_chan *chan = mbox_request_channel_byname(client, name);
	int ret;

	if (IS_ERR(chan))
		return PTR_ERR(chan);
	ret = devm_add_action_or_reset(client->dev, malibu_cpm_free_channel, chan);
	if (!ret)
		*out = chan;
	return ret;
}

static struct lock_class_key malibu_cpm_irq_lock_class;
static struct lock_class_key malibu_cpm_irq_request_class;

static void malibu_cpm_irq_bus_lock(struct irq_data *data)
{
	struct malibu_cpm *cpm = irq_data_get_irq_chip_data(data);

	mutex_lock(&cpm->irq_bus_lock);
}

static void malibu_cpm_irq_bus_sync_unlock(struct irq_data *data)
{
	struct malibu_cpm *cpm = irq_data_get_irq_chip_data(data);
	unsigned int hwirq;

	for (hwirq = 0; hwirq < MALIBU_CPM_NUM_IRQS; hwirq++) {
		bool masked = test_bit(hwirq, cpm->irq_pending_mask);

		assign_bit(hwirq, cpm->irq_hw_masked, masked);
	}

	mutex_unlock(&cpm->irq_bus_lock);
}

static void malibu_cpm_irq_mask(struct irq_data *data)
{
	struct malibu_cpm *cpm = irq_data_get_irq_chip_data(data);
	irq_hw_number_t hwirq = irqd_to_hwirq(data);

	if (hwirq < MALIBU_CPM_NUM_IRQS)
		set_bit(hwirq, cpm->irq_pending_mask);
}

static void malibu_cpm_irq_unmask(struct irq_data *data)
{
	struct malibu_cpm *cpm = irq_data_get_irq_chip_data(data);
	irq_hw_number_t hwirq = irqd_to_hwirq(data);

	if (hwirq < MALIBU_CPM_NUM_IRQS)
		clear_bit(hwirq, cpm->irq_pending_mask);
}

static int malibu_cpm_irq_set_type(struct irq_data *data, unsigned int type)
{
	irq_hw_number_t hwirq = irqd_to_hwirq(data);
	unsigned int sense = type & IRQ_TYPE_SENSE_MASK;

	if (hwirq >= MALIBU_CPM_NUM_IRQS)
		return -EINVAL;

	switch (sense) {
	case IRQ_TYPE_NONE:
	case IRQ_TYPE_EDGE_RISING:
	case IRQ_TYPE_EDGE_FALLING:
	case IRQ_TYPE_EDGE_BOTH:
	case IRQ_TYPE_LEVEL_HIGH:
	case IRQ_TYPE_LEVEL_LOW:
		return 0;
	default:
		return -EINVAL;
	}
}

static int malibu_cpm_irq_set_wake(struct irq_data *data, unsigned int on)
{
	struct malibu_cpm *cpm = irq_data_get_irq_chip_data(data);

	if (cpm->rx_irq <= 0)
		return -ENXIO;

	/* Propagate wake to the CPM RX mailbox GIC line so s2idle can wake. */
	return irq_set_irq_wake(cpm->rx_irq, on);
}

static const struct irq_chip malibu_cpm_irq_chip = {
	.name = "malibu-cpm-irq",
	.irq_bus_lock = malibu_cpm_irq_bus_lock,
	.irq_bus_sync_unlock = malibu_cpm_irq_bus_sync_unlock,
	.irq_mask = malibu_cpm_irq_mask,
	.irq_unmask = malibu_cpm_irq_unmask,
	.irq_set_type = malibu_cpm_irq_set_type,
	.irq_set_wake = malibu_cpm_irq_set_wake,
};

static int malibu_cpm_irq_map(struct irq_domain *d, unsigned int irq,
			      irq_hw_number_t hwirq)
{
	irq_set_lockdep_class(irq, &malibu_cpm_irq_lock_class,
			      &malibu_cpm_irq_request_class);
	irq_set_chip_data(irq, d->host_data);
	irq_set_chip_and_handler(irq, &malibu_cpm_irq_chip, handle_simple_irq);
	return 0;
}

static const struct irq_domain_ops malibu_cpm_irq_domain_ops = {
	.map = malibu_cpm_irq_map,
	.xlate = irq_domain_xlate_twocell,
};

static void malibu_cpm_irq_domain_remove(void *data)
{
	irq_domain_remove(data);
}

static int malibu_cpm_register_irq(struct malibu_cpm *cpm)
{
	struct of_phandle_args mbox_spec;

	bitmap_fill(cpm->irq_pending_mask, MALIBU_CPM_NUM_IRQS);
	bitmap_fill(cpm->irq_hw_masked, MALIBU_CPM_NUM_IRQS);

	if (!of_parse_phandle_with_args(cpm->dev->of_node, "mboxes",
					"#mbox-cells", 1, &mbox_spec)) {
		int rx_irq = of_irq_get(mbox_spec.np, 0);

		of_node_put(mbox_spec.np);
		if (rx_irq > 0)
			cpm->rx_irq = rx_irq;
	}

	cpm->irq_domain = irq_domain_create_linear(dev_fwnode(cpm->dev),
						   MALIBU_CPM_NUM_IRQS,
						   &malibu_cpm_irq_domain_ops,
						   cpm);
	if (!cpm->irq_domain)
		return -ENOMEM;

	return devm_add_action_or_reset(cpm->dev, malibu_cpm_irq_domain_remove,
					cpm->irq_domain);
}

static int malibu_cpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned long remaining = msecs_to_jiffies(MALIBU_CPM_CLOCK_TIMEOUT_MS);
	struct malibu_cpm *cpm;
	int ret;

	cpm = devm_kzalloc(dev, sizeof(*cpm), GFP_KERNEL);
	if (!cpm)
		return -ENOMEM;
	cpm->dev = dev;
	cpm->sequence = 1;
	mutex_init(&cpm->request_lock);
	mutex_init(&cpm->transition_lock);
	mutex_init(&cpm->ntc_lock);
	mutex_init(&cpm->irq_bus_lock);
	spin_lock_init(&cpm->response_lock);
	init_completion(&cpm->tx_done);
	init_completion(&cpm->rx_done);
	init_completion(&cpm->transition_done);
	cpm->rx_client.dev = dev;
	cpm->rx_client.rx_callback = malibu_cpm_rx;
	cpm->tx_client.dev = dev;
	cpm->tx_client.tx_done = malibu_cpm_tx_done;

	ret = malibu_cpm_get_channel(&cpm->rx_client, "rx", &cpm->rx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get CPM response channel\n");
	ret = malibu_cpm_get_channel(&cpm->tx_client, "tx", &cpm->tx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get CPM request channel\n");

	/* The startup frame completes at TX retirement. */
	cpm->frame[0] = MALIBU_CPM_RESET_FRAME;
	ret = malibu_cpm_transmit(cpm, &remaining, 0);
	if (ret)
		return dev_err_probe(dev, ret, "CPM mailbox handshake failed\n");
	scoped_guard(spinlock_irqsave, &cpm->response_lock)
		cpm->running = true;

	ret = malibu_cpm_register_clocks(cpm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register CPM clocks\n");

	cpm->reset.ops = &malibu_cpm_reset_ops;
	cpm->reset.owner = THIS_MODULE;
	cpm->reset.of_node = dev->of_node;
	cpm->reset.of_reset_n_cells = 1;
	cpm->reset.of_xlate = malibu_cpm_reset_xlate;
	cpm->reset.nr_resets = ARRAY_SIZE(malibu_cpm_resets);
	ret = devm_reset_controller_register(dev, &cpm->reset);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register CPM resets\n");
	ret = malibu_cpm_register_domains(cpm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register CPM USB power domains\n");

	ret = malibu_cpm_register_usb2_rails(cpm);
	if (ret)
		dev_warn(dev, "USB2 regulator service unavailable: %pe\n", ERR_PTR(ret));
	ret = malibu_cpm_register_ufs_rails(cpm);
	if (ret)
		dev_warn(dev, "UFS regulator service unavailable: %pe\n", ERR_PTR(ret));
	ret = malibu_cpm_register_touch_rails(cpm);
	if (ret)
		dev_warn(dev, "Touch regulator service unavailable: %pe\n", ERR_PTR(ret));
	ret = malibu_cpm_register_camera_rails(cpm);
	if (ret)
		dev_warn(dev, "Camera regulator service unavailable: %pe\n", ERR_PTR(ret));
	ret = malibu_cpm_register_irq(cpm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register CPM IRQ domain\n");
	platform_set_drvdata(pdev, cpm);
	ret = devm_of_platform_populate(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to populate CPM children\n");
	return 0;
}

static int malibu_cpm_check_quiescent(struct malibu_cpm *cpm)
{
	u32 tx_out = malibu_mba_poll_and_outstanding(cpm->tx);
	u32 rx_out = malibu_mba_poll_and_outstanding(cpm->rx);

	if (READ_ONCE(cpm->stalled) || cpm->transition_stalled ||
	    READ_ONCE(cpm->remote_reset) || tx_out || rx_out) {
		dev_warn_ratelimited(cpm->dev,
				     "vetoing s2idle: stalled=%u trans=%u reset=%u tx=%#x rx=%#x\n",
				     READ_ONCE(cpm->stalled),
				     cpm->transition_stalled,
				     READ_ONCE(cpm->remote_reset),
				     tx_out, rx_out);
		return -EBUSY;
	}
	return 0;
}

static int malibu_cpm_pm_prepare(struct device *dev)
{
	struct malibu_cpm *cpm = dev_get_drvdata(dev);

	if (!cpm)
		return 0;
	guard(mutex)(&cpm->request_lock);
	return malibu_cpm_check_quiescent(cpm);
}

static int malibu_cpm_pm_suspend(struct device *dev)
{
	struct malibu_cpm *cpm = dev_get_drvdata(dev);
	int ret;

	if (!cpm)
		return 0;
	guard(mutex)(&cpm->request_lock);
	ret = malibu_cpm_check_quiescent(cpm);
	if (!ret)
		WRITE_ONCE(cpm->suspended, true);
	return ret;
}

static int malibu_cpm_pm_resume(struct device *dev)
{
	struct malibu_cpm *cpm = dev_get_drvdata(dev);

	if (cpm)
		WRITE_ONCE(cpm->suspended, false);
	return 0;
}

static int malibu_cpm_pm_suspend_noirq(struct device *dev)
{
	struct malibu_cpm *cpm = dev_get_drvdata(dev);
	int ret;

	if (!cpm)
		return 0;
	if (!mutex_trylock(&cpm->request_lock))
		return -EBUSY;
	ret = malibu_cpm_check_quiescent(cpm);
	mutex_unlock(&cpm->request_lock);
	if (ret)
		WRITE_ONCE(cpm->suspended, false);
	return ret;
}

static int malibu_cpm_pm_resume_noirq(struct device *dev)
{
	struct malibu_cpm *cpm = dev_get_drvdata(dev);

	if (!cpm)
		return 0;
	malibu_mba_poll_and_outstanding(cpm->tx);
	malibu_mba_poll_and_outstanding(cpm->rx);
	return 0;
}

static const struct dev_pm_ops malibu_cpm_pm_ops = {
	.prepare = pm_sleep_ptr(malibu_cpm_pm_prepare),
	SYSTEM_SLEEP_PM_OPS(malibu_cpm_pm_suspend, malibu_cpm_pm_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(malibu_cpm_pm_suspend_noirq,
				  malibu_cpm_pm_resume_noirq)
};

static void malibu_cpm_shutdown(struct platform_device *pdev)
{
	struct malibu_cpm *cpm = platform_get_drvdata(pdev);
	unsigned int i;
	bool locked = false;

	if (!cpm)
		return;

	WRITE_ONCE(cpm->shutting_down, true);
	for (i = 0; i < 250; i++) {
		malibu_mba_poll_and_outstanding(cpm->tx);
		malibu_mba_poll_and_outstanding(cpm->rx);
		if (!locked)
			locked = mutex_trylock(&cpm->request_lock);
		if (locked && !malibu_mba_poll_and_outstanding(cpm->tx) &&
		    !malibu_mba_poll_and_outstanding(cpm->rx))
			break;
		usleep_range(1000, 1500);
	}
	if (READ_ONCE(cpm->awaiting_transition)) {
		for (i = 0; i < 100; i++) {
			malibu_mba_poll_and_outstanding(cpm->rx);
			if (!READ_ONCE(cpm->awaiting_transition))
				break;
			usleep_range(1000, 1500);
		}
	}
	if (locked)
		mutex_unlock(&cpm->request_lock);
}

static const struct of_device_id malibu_cpm_of_match[] = {
	{ .compatible = "google,malibu-cpm-io" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_cpm_of_match);

static struct platform_driver malibu_cpm_driver = {
	.probe = malibu_cpm_probe,
	.shutdown = malibu_cpm_shutdown,
	.driver = {
		.name = "google-malibu-cpm-io",
		.of_match_table = malibu_cpm_of_match,
		.pm = pm_sleep_ptr(&malibu_cpm_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(malibu_cpm_driver);

MODULE_DESCRIPTION("Google Malibu CPM I/O clock, reset and power domain provider");
MODULE_LICENSE("GPL");
