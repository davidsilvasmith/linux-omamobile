// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Clean-room Tensor G5 (Laguna) platform glue for PowerVR Volcanic
 * (DXT-48-1536, BVNC 71.2.2448.1212).
 */

#include "pvr_ccb.h"
#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_free_list.h"
#include "pvr_fw.h"
#include "pvr_gem.h"
#include "pvr_hwrt.h"
#include "pvr_job.h"
#include "pvr_laguna.h"
#include "pvr_power.h"
#include "pvr_queue.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_rogue_fwif.h"
#include "pvr_rogue_fwif_client.h"
#include "pvr_rogue_fwif_common.h"
#include "pvr_rogue_heap_config.h"
#include "pvr_rogue_meta.h"
#include "pvr_vm.h"
#include "pvr_volcanic_defs.h"

#include <drm/drm_managed.h>
#include <drm/drm_mm.h>
#include <drm/drm_print.h>

#include <linux/align.h>
#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cred.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <soc/google/lga_gpu_pf_state.h>
#include <soc/google/mbu_gpu_pf_state.h>

#if IS_ENABLED(CONFIG_TRUSTY_VIRTIO_IPC)
#include <linux/trusty/trusty_ipc.h>
#endif

/* Core-logic power-on/off CSRs (verified in Stage G0 probe on mustang/rango). */
#define PVR_LAGUNA_GPU_CTRL_POWER_OFF_ACK	BIT(0)

static unsigned int laguna_cdm_tasks_stride;
module_param_named(cdm_tasks_stride, laguna_cdm_tasks_stride, uint, 0644);
MODULE_PARM_DESC(cdm_tasks_stride,
		 "Volcanic CDM per-workgroup local/common-store task stride override in bytes (default 0 uses hardware dynamic allocation)");

static unsigned int laguna_cdm_csf4_layout;
module_param_named(cdm_csf4_layout, laguna_cdm_csf4_layout, uint, 0644);
MODULE_PARM_DESC(cdm_csf4_layout,
		 "Volcanic CSF4 CDM command layout: 0=auto (v2 144 B on abi>=0x29, v1 136 B otherwise), 1=v1 (136 B), 2=v2 (144 B)");
#define PVR_LAGUNA_GPU_CTRL_POWER_GATE_ACK	BIT(1)
#define PVR_LAGUNA_GPU_CTRL_ACK_MASK		(PVR_LAGUNA_GPU_CTRL_POWER_OFF_ACK | \
						 PVR_LAGUNA_GPU_CTRL_POWER_GATE_ACK)
#define PVR_LAGUNA_GPU_CTRL_POWER_ON_VAL	0x0U
#define PVR_LAGUNA_GPU_CTRL_POWER_OFF_VAL	0x8U

#define PVR_LAGUNA_GPU_DTS_PWRSWITCH_CTRL	0x00U
#define PVR_LAGUNA_GPU_DTS_ISO_EN		0x04U
#define PVR_LAGUNA_GPU_DTS_PWRSTATE		0x08U

#define PVR_LAGUNA_GPU_PVTC_CLK_SYNTH		0x10U
#define PVR_LAGUNA_GPU_PVTC_SDIF_DISABLE	0x20U
#define PVR_LAGUNA_GPU_PVTC_SDIF_STATUS		0x24U
#define PVR_LAGUNA_GPU_PVTC_SDIF		0x28U
#define PVR_LAGUNA_GPU_PVTC_PWR_STATUS		0x23CU

#define PVR_LAGUNA_GPU_PVTC_PWROFF_REQ		0x00U
#define PVR_LAGUNA_GPU_PVTC_PWROFF_ACK		0x04U

/* SLC PBHA LUT CSR geometry: 128 entries at 32-byte stride (0 = SLC bypass). */
#define PVR_LAGUNA_REQ_PBHA_LUT_STRIDE		0x20U
#define PVR_LAGUNA_REQ_PBHA_LUT_SIZE		0x1000U

/* PFSM CSR offsets (0x34813000, size 0xc). */
#define PVR_LAGUNA_PFSM_CTRL_OFF		0x00U
#define PVR_LAGUNA_PFSM_STATE_OFF		0x04U
#define PVR_LAGUNA_PFSM_STATUS_OFF		0x08U

/* Trusty IPC timeouts (ms). */
#define PVR_LAGUNA_TZ_CON_TIMEOUT_MS		30000U
#define PVR_LAGUNA_TZ_BUF_TIMEOUT_MS		30000U
#define PVR_LAGUNA_TZ_MSG_TIMEOUT_MS		30000U

/* Firmware trailer constants (DDK 25.x layout table at body_end - 4 KiB). */
#define PVR_LAGUNA_FW_BLOCK_SIZE		SZ_4K
#define PVR_LAGUNA_FW_LAYOUT_MAX_ENTRIES	16U
#define PVR_LAGUNA_FW_BUILD_ID_LEN		24U

enum pvr_laguna_fw_sec_type {
	PVR_LAGUNA_FW_SEC_NONE = 0,
	PVR_LAGUNA_FW_SEC_CODE = 1,
	PVR_LAGUNA_FW_SEC_RWDATA = 2,
	PVR_LAGUNA_FW_SEC_RODATA = 3,
	PVR_LAGUNA_FW_SEC_COREMEM_CODE = 4,
	PVR_LAGUNA_FW_SEC_COREMEM_DATA = 5,
};

struct pvr_laguna_fw_footer_hdr {
	__le32 fwabi_version;
	__le32 magic;
	__le32 footer_version;
	__le32 pa_range_count;
	char fw_build_id[PVR_LAGUNA_FW_BUILD_ID_LEN];
} __packed;

struct pvr_laguna_fw_info_hdr {
	__le32 info_version;
	__le32 header_len;
	__le32 layout_entry_num;
	__le32 layout_entry_size;
	__le64 bvnc;
	__le32 fw_page_size;
	__le32 flags;
} __packed;

struct pvr_laguna_fw_layout_entry {
	__le32 id;
	__le32 type;
	__le32 base_addr;
	__le32 max_size;
	__le32 alloc_size;
	__le32 alloc_offset;
} __packed;

struct pvr_laguna_tz_req_base {
	u32 command;
	u32 version;
};

struct pvr_laguna_tz_rsp_base {
	u32 command;
	u32 result;
};

struct pvr_laguna_tz_mem {
	u64 pa;
	u32 fw_va;
	u32 size;
};

struct pvr_laguna_tz_req_fw {
	struct pvr_laguna_tz_req_base base;
	struct pvr_laguna_tz_mem image_body;
	struct pvr_laguna_tz_mem image_header;
	struct pvr_laguna_tz_mem section[PVR_LAGUNA_GPU_SECURE_SEC_COUNT];
	u32 use_tf_a;
	u32 host_page_shift;
	u8 reserved[384];
} __packed __aligned(8);

static_assert(sizeof(struct pvr_laguna_tz_req_fw) ==
	      PVR_LAGUNA_GPU_SECURE_MAX_MSG_SIZE / 2);
static_assert(sizeof(struct pvr_laguna_tz_rsp_base) == 8);
static_assert(PVR_LAGUNA_FW_CODE_HEAP_SIZE +
	      PVR_LAGUNA_FW_PRIV_DATA_HEAP_SIZE +
	      PVR_LAGUNA_FW_RODATA_HEAP_SIZE ==
	      PVR_LAGUNA_SECURE_FW_MEM_SIZE);
static_assert(PVR_LAGUNA_FW_PRIV_DATA_HEAP_OFFSET ==
	      PVR_LAGUNA_FW_CODE_HEAP_SIZE);
static_assert(PVR_LAGUNA_FW_RODATA_HEAP_OFFSET ==
	      PVR_LAGUNA_FW_CODE_HEAP_SIZE + PVR_LAGUNA_FW_PRIV_DATA_HEAP_SIZE);
static_assert(PVR_MALIBU_FW_CODE_HEAP_SIZE +
	      PVR_MALIBU_FW_PRIV_DATA_HEAP_SIZE +
	      PVR_MALIBU_FW_RODATA_HEAP_SIZE ==
	      PVR_LAGUNA_SECURE_FW_MEM_SIZE);
static_assert(PVR_MALIBU_FW_PRIV_DATA_HEAP_OFFSET ==
	      PVR_MALIBU_FW_CODE_HEAP_SIZE);
static_assert(PVR_MALIBU_FW_RODATA_HEAP_OFFSET ==
	      PVR_MALIBU_FW_CODE_HEAP_SIZE + PVR_MALIBU_FW_PRIV_DATA_HEAP_SIZE);

static int pvr_laguna_pvtc_sdif_cmd(struct pvr_laguna_data *laguna,
				    u8 addr, u32 data)
{
	u32 status;
	u32 cmd = BIT(31) | BIT(27) | ((u32)(addr & 0x7U) << 24) |
		  (data & 0xffffffU);

	writel(cmd, laguna->pvtc + PVR_LAGUNA_GPU_PVTC_SDIF);
	return readl_poll_timeout(laguna->pvtc + PVR_LAGUNA_GPU_PVTC_SDIF_STATUS,
				  status, (status & BIT(0)) == 0, 0, 1000);
}

static int pvr_laguna_set_pvtc_pwroff(struct pvr_laguna_data *laguna,
				      bool power_on)
{
	u32 req = power_on ? 0 : 1;
	u32 ack;

	writel(req, laguna->pvtc_pwroff + PVR_LAGUNA_GPU_PVTC_PWROFF_REQ);
	return readl_poll_timeout(laguna->pvtc_pwroff +
				  PVR_LAGUNA_GPU_PVTC_PWROFF_ACK,
				  ack, ack == req, 0, 1000);
}

static int pvr_laguna_core_logic_power_on(struct pvr_laguna_data *laguna)
{
	u32 ack, pwr_status;
	int ret;

	if (!laguna->gpu_control)
		return 0;

	writel(PVR_LAGUNA_GPU_CTRL_POWER_ON_VAL, laguna->gpu_control);
	ret = readl_poll_timeout(laguna->gpu_control, ack,
				 ack & PVR_LAGUNA_GPU_CTRL_ACK_MASK,
				 0, 10000);
	if (ret)
		return ret;

	if (laguna->dts) {
		writel(0x1, laguna->dts + PVR_LAGUNA_GPU_DTS_PWRSWITCH_CTRL);
		writel(0x0, laguna->dts + PVR_LAGUNA_GPU_DTS_ISO_EN);
	}

	if ((ack & PVR_LAGUNA_GPU_CTRL_POWER_OFF_ACK) && laguna->pvtc) {
		writel(BIT(24) | (1U << 16) | (1U << 8) | 1U,
		       laguna->pvtc + PVR_LAGUNA_GPU_PVTC_CLK_SYNTH);
		writel(0x7E, laguna->pvtc + PVR_LAGUNA_GPU_PVTC_SDIF_DISABLE);
		ret = readl_poll_timeout(laguna->pvtc +
					 PVR_LAGUNA_GPU_PVTC_PWR_STATUS,
					 pwr_status, pwr_status == 1, 10, 1000);
		if (ret)
			return ret;

		ret = pvr_laguna_pvtc_sdif_cmd(laguna, 0x1, 0xF0000);
		if (ret)
			return ret;
		ret = pvr_laguna_pvtc_sdif_cmd(laguna, 0x4, 0x7);
		if (ret)
			return ret;
		ret = pvr_laguna_pvtc_sdif_cmd(laguna, 0x5, 0x200);
		if (ret)
			return ret;
		ret = pvr_laguna_pvtc_sdif_cmd(laguna, 0x0, 0x508);
		if (ret)
			return ret;
	} else if ((ack & PVR_LAGUNA_GPU_CTRL_POWER_GATE_ACK) &&
		   laguna->pvtc_pwroff) {
		ret = pvr_laguna_set_pvtc_pwroff(laguna, true);
		if (ret)
			return ret;
	}

	return 0;
}

static void pvr_laguna_core_logic_power_off(struct pvr_laguna_data *laguna)
{
	u32 ack;

	if (!laguna->gpu_control)
		return;

	if (laguna->pvtc_pwroff)
		pvr_laguna_set_pvtc_pwroff(laguna, false);
	if (laguna->dts)
		writel(0x1, laguna->dts + PVR_LAGUNA_GPU_DTS_PWRSTATE);

	writel(PVR_LAGUNA_GPU_CTRL_POWER_OFF_VAL, laguna->gpu_control);
	readl_poll_timeout(laguna->gpu_control, ack,
			   ack & PVR_LAGUNA_GPU_CTRL_ACK_MASK, 0, 10000);
}

/**
 * pvr_laguna_slc_program_lut() - Reset Laguna SLC PBHA LUT to clean bypass
 * @pvr_dev: Target PowerVR device.
 *
 * Clears all 128 entries of req_pbha_lut (0x34e08000, 32-byte CSR stride,
 * 32-bit writes only) to 0 (clean SLC bypass without unallocated PTID tags)
 * and leaves ra_lut_{0..2} untouched. Must be called after GPU power-on.
 */
void pvr_laguna_slc_program_lut(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna || !laguna->req_pbha_lut)
		return;

	for (u32 off = 0; off < PVR_LAGUNA_REQ_PBHA_LUT_SIZE;
	     off += PVR_LAGUNA_REQ_PBHA_LUT_STRIDE)
		writel(0, laguna->req_pbha_lut + off);
}

static void pvr_laguna_mba_clear_irq(struct pvr_laguna_data *laguna)
{
	u32 itr;

	if (!laguna->mba_glue ||
	    laguna->mba_glue_size < laguna->mba_glue_intr_off + sizeof(u32))
		return;

	itr = readl(laguna->mba_glue + laguna->mba_glue_intr_off);
	if (itr)
		writel(itr, laguna->mba_glue + laguna->mba_glue_intr_off);
}

/**
 * pvr_laguna_mba_send_msg() - Write a sideband message to a Laguna GPU MBA client
 * @pvr_dev: Target PowerVR device.
 * @client_idx: Client slot index (0..3, 0x1000 stride).
 * @msg: 32-bit COMMON_MSG payload.
 *
 * Returns:
 *  * 0 on success,
 *  * -%ENODEV if MBA client MMIO is unavailable, or
 *  * -%EINVAL if @client_idx is out of range.
 */
int pvr_laguna_mba_send_msg(struct pvr_device *pvr_dev, u32 client_idx, u32 msg)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u32 offset;

	if (!laguna || !laguna->mba_client)
		return -ENODEV;

	if (client_idx >= PVR_LAGUNA_MBA_CLIENT_MAX)
		return -EINVAL;

	offset = client_idx * PVR_LAGUNA_MBA_CLIENT_STRIDE +
		 PVR_LAGUNA_MBA_CLIENT_COMMON_MSG_OFF;
	writel(msg, laguna->mba_client + offset);

	return 0;
}

unsigned long pvr_laguna_get_core_clk_rate(const struct pvr_device *pvr_dev)
{
	const struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (laguna && laguna->pf_state_clk) {
		unsigned long rate = clk_get_rate(laguna->pf_state_clk);

		if (rate)
			return rate;
	}

	if (laguna && laguna->core_freq_hz)
		return laguna->core_freq_hz;

	return PVR_LAGUNA_GPU_INIT_FREQ_HZ;
}

#if IS_ENABLED(CONFIG_TRUSTY_VIRTIO_IPC)
static struct tipc_msg_buf *pvr_laguna_tz_handle_msg(void *data,
						     struct tipc_msg_buf *rxbuf)
{
	struct pvr_laguna_tz *tz = data;
	size_t len = mb_avail_data(rxbuf);

	mutex_lock(&tz->rsp_lock);
	if (!tz->rsp_buf) {
		dev_err(tz->dev, "pixel_gpu TZ: unexpected message, dropped\n");
	} else if (len > tz->rsp_size) {
		dev_err(tz->dev, "pixel_gpu TZ: reply too large (%zu > %zu)\n",
			len, tz->rsp_size);
		tz->rsp_res = -EMSGSIZE;
	} else {
		memcpy(tz->rsp_buf, mb_get_data(rxbuf, len), len);
		tz->rsp_res = (int)len;
	}
	mutex_unlock(&tz->rsp_lock);
	complete(&tz->reply);

	return rxbuf;
}

static void pvr_laguna_tz_handle_event(void *data, int event)
{
	struct pvr_laguna_tz *tz = data;

	WRITE_ONCE(tz->last_event, event);
	complete(&tz->reply);
}

static const struct tipc_chan_ops pvr_laguna_tz_ops = {
	.handle_msg = pvr_laguna_tz_handle_msg,
	.handle_event = pvr_laguna_tz_handle_event,
};

static void pvr_laguna_tz_close(struct pvr_laguna_tz *tz)
{
	if (tz->chan) {
		tipc_chan_shutdown(tz->chan);
		tipc_chan_destroy(tz->chan);
		tz->chan = NULL;
	}
}

static int pvr_laguna_tz_connect(struct pvr_laguna_tz *tz)
{
	struct tipc_chan *chan;
	int ret;

	chan = tipc_create_channel(NULL, &pvr_laguna_tz_ops, tz);
	if (IS_ERR(chan))
		return PTR_ERR(chan);

	WRITE_ONCE(tz->last_event, 0);
	reinit_completion(&tz->reply);
	ret = tipc_chan_connect(chan, tz->port);
	if (ret < 0)
		goto err_destroy;

	if (!wait_for_completion_timeout(&tz->reply,
					 msecs_to_jiffies(PVR_LAGUNA_TZ_CON_TIMEOUT_MS))) {
		ret = -ETIMEDOUT;
		tipc_chan_shutdown(chan);
		goto err_destroy;
	}

	if (READ_ONCE(tz->last_event) != TIPC_CHANNEL_CONNECTED) {
		ret = -ECONNREFUSED;
		tipc_chan_shutdown(chan);
		goto err_destroy;
	}

	tz->chan = chan;
	return 0;

err_destroy:
	tipc_chan_destroy(chan);
	return ret;
}

static int pvr_laguna_tz_xchg(struct pvr_laguna_tz *tz,
			      const void *req, size_t req_len,
			      void *rsp, size_t rsp_size)
{
	struct tipc_msg_buf *txbuf;
	bool retried = false;
	int ret;

	mutex_lock(&tz->req_lock);
again:
	if (!tz->chan) {
		ret = pvr_laguna_tz_connect(tz);
		if (ret)
			goto out_unlock;
	}

	txbuf = tipc_chan_get_txbuf_timeout(tz->chan,
					    PVR_LAGUNA_TZ_BUF_TIMEOUT_MS);
	if (IS_ERR(txbuf)) {
		ret = PTR_ERR(txbuf);
		goto out_unlock;
	}
	if (mb_avail_space(txbuf) < req_len) {
		dev_err(tz->dev,
			"pixel_gpu TZ: txbuf too small (%zu < %zu)\n",
			mb_avail_space(txbuf), req_len);
		tipc_chan_put_txbuf(tz->chan, txbuf);
		ret = -EMSGSIZE;
		goto out_unlock;
	}
	memcpy(mb_put_data(txbuf, req_len), req, req_len);

	mutex_lock(&tz->rsp_lock);
	tz->rsp_buf = rsp;
	tz->rsp_size = rsp_size;
	tz->rsp_res = -ENOMSG;
	mutex_unlock(&tz->rsp_lock);

	reinit_completion(&tz->reply);
	tz->msg_sent = true;
	ret = tipc_chan_queue_msg(tz->chan, txbuf);
	if (ret < 0) {
		tipc_chan_put_txbuf(tz->chan, txbuf);
		pvr_laguna_tz_close(tz);
		if (!retried) {
			retried = true;
			goto again;
		}
		goto detach;
	}

	if (!wait_for_completion_timeout(&tz->reply,
					 msecs_to_jiffies(PVR_LAGUNA_TZ_MSG_TIMEOUT_MS))) {
		pvr_laguna_tz_close(tz);
		ret = -ETIMEDOUT;
		goto detach;
	}

	ret = 0;
detach:
	mutex_lock(&tz->rsp_lock);
	if (!ret)
		ret = tz->rsp_res;
	tz->rsp_buf = NULL;
	tz->rsp_size = 0;
	mutex_unlock(&tz->rsp_lock);
	if (READ_ONCE(tz->last_event) != TIPC_CHANNEL_CONNECTED) {
		pvr_laguna_tz_close(tz);
		if (ret == -ENOMSG)
			ret = -ECONNRESET;
	}
out_unlock:
	mutex_unlock(&tz->req_lock);
	return ret;
}
#else
static void pvr_laguna_tz_close(struct pvr_laguna_tz *tz)
{
}

static int pvr_laguna_tz_xchg(struct pvr_laguna_tz *tz,
			      const void *req, size_t req_len,
			      void *rsp, size_t rsp_size)
{
	return -EOPNOTSUPP;
}
#endif

static void pvr_laguna_tz_init(struct pvr_laguna_tz *tz, struct device *dev)
{
	tz->dev = dev;
	tz->port = PVR_LAGUNA_TRUSTY_GPU_PORT;
	mutex_init(&tz->req_lock);
	mutex_init(&tz->rsp_lock);
	init_completion(&tz->reply);
}

static int pvr_laguna_smc_gpu_control(struct pvr_device *pvr_dev,
				      unsigned long subcmd)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct arm_smccc_1_2_regs args = {
		.a0 = PVR_LAGUNA_SMC_OEM_GPU_CONTROL,
		.a1 = subcmd,
	};
	struct arm_smccc_1_2_regs res = {
		.a0 = 0xFFFFFFFFUL,
	};

	arm_smccc_1_2_smc(&args, &res);

	if (res.a0) {
		drm_err(drm_dev,
			"TF-A SMC_OEM_GPU_CONTROL subcmd=%lu failed (%#lx)\n",
			subcmd, res.a0);
		return -EIO;
	}

	return 0;
}

struct pvr_laguna_fw_parsed {
	u32 hdr_file_off;
	u32 hdr_size;
	u32 hdr_magic_off;
	u32 body_file_off;
	u32 body_size;
	u32 abi_version;
	u32 code_alloc_size;
	u32 data_alloc_size;
	u32 rodata_alloc_size;
	u32 coremem_code_alloc_size;
	u32 coremem_data_alloc_size;
	u64 coremem_code_carveout_off;
	u64 coremem_data_carveout_off;
	u64 body_carveout_off;
	u64 hdr_carveout_off;
	u64 bvnc;
};

static int pvr_laguna_detect_signed_hdr(const u8 *entry, u32 entry_len,
					u32 *hdr_size_out, u32 *magic_off_out)
{
	__le32 magic, version;

	if (entry_len < PVR_LAGUNA_SIGNED_FW_WHI_HDR_SIZE)
		return -EINVAL;

	memcpy(&magic, entry + PVR_LAGUNA_SIGNED_FW_WHI_MAGIC_OFF, sizeof(magic));
	if (le32_to_cpu(magic) == PVR_LAGUNA_SIGNED_FW_MAGIC) {
		*hdr_size_out = PVR_LAGUNA_SIGNED_FW_WHI_HDR_SIZE;
		*magic_off_out = PVR_LAGUNA_SIGNED_FW_WHI_MAGIC_OFF;
		return 0;
	}

	memcpy(&version, entry, sizeof(version));
	switch (le32_to_cpu(version)) {
	case PVR_LAGUNA_SIGNED_FW_LGA_VERSION:
		if (entry_len < PVR_LAGUNA_SIGNED_FW_LGA_HDR_SIZE)
			return -EINVAL;
		memcpy(&magic, entry + PVR_LAGUNA_SIGNED_FW_LGA_MAGIC_OFF,
		       sizeof(magic));
		if (le32_to_cpu(magic) != PVR_LAGUNA_SIGNED_FW_MAGIC)
			return -EINVAL;
		*hdr_size_out = PVR_LAGUNA_SIGNED_FW_LGA_HDR_SIZE;
		*magic_off_out = PVR_LAGUNA_SIGNED_FW_LGA_MAGIC_OFF;
		return 0;

	case PVR_LAGUNA_SIGNED_FW_MBU_VERSION:
		if (entry_len < PVR_LAGUNA_SIGNED_FW_MBU_HDR_SIZE)
			return -EINVAL;
		memcpy(&magic, entry + PVR_LAGUNA_SIGNED_FW_MBU_MAGIC_OFF,
		       sizeof(magic));
		if (le32_to_cpu(magic) != PVR_LAGUNA_SIGNED_FW_MAGIC)
			return -EINVAL;
		*hdr_size_out = PVR_LAGUNA_SIGNED_FW_MBU_HDR_SIZE;
		*magic_off_out = PVR_LAGUNA_SIGNED_FW_MBU_MAGIC_OFF;
		return 0;

	default:
		return -EINVAL;
	}
}

static int pvr_laguna_parse_fw_layout(const struct pvr_laguna_data *laguna,
				      const u8 *body, u32 body_size,
				      struct pvr_laguna_fw_parsed *out)
{
	struct pvr_laguna_fw_info_hdr info;
	u32 hdr_len, entry_num, entry_size;
	u64 code_sz = 0, data_sz = 0, rodata_sz = 0;
	u64 coremem_code_sz = 0, coremem_data_sz = 0;
	u64 code_alloc, data_alloc, rodata_alloc;
	u64 coremem_code_alloc, coremem_data_alloc;
	u64 coremem_code_off, coremem_data_off;
	u64 body_off, hdr_off, end_off;
	const u8 *trailer;

	if (body_size <= PVR_LAGUNA_FW_BLOCK_SIZE)
		return -EINVAL;

	trailer = body + body_size - PVR_LAGUNA_FW_BLOCK_SIZE;
	memcpy(&info, trailer, sizeof(info));

	if (le32_to_cpu(info.info_version) == 0)
		return -EINVAL;

	hdr_len = le32_to_cpu(info.header_len);
	entry_num = le32_to_cpu(info.layout_entry_num);
	entry_size = le32_to_cpu(info.layout_entry_size);

	if (hdr_len < sizeof(info) || hdr_len > PVR_LAGUNA_FW_BLOCK_SIZE ||
	    entry_size < sizeof(struct pvr_laguna_fw_layout_entry) ||
	    entry_num == 0 || entry_num > PVR_LAGUNA_FW_LAYOUT_MAX_ENTRIES ||
	    (u64)hdr_len + (u64)entry_num * entry_size > PVR_LAGUNA_FW_BLOCK_SIZE)
		return -EINVAL;

	for (u32 i = 0; i < entry_num; i++) {
		struct pvr_laguna_fw_layout_entry ent;
		u32 alloc_sz;

		memcpy(&ent, trailer + hdr_len + i * entry_size, sizeof(ent));
		alloc_sz = le32_to_cpu(ent.alloc_size);
		if (!alloc_sz)
			continue;

		switch (le32_to_cpu(ent.type)) {
		case PVR_LAGUNA_FW_SEC_CODE:
			code_sz += alloc_sz;
			break;
		case PVR_LAGUNA_FW_SEC_RWDATA:
			data_sz += alloc_sz;
			break;
		case PVR_LAGUNA_FW_SEC_RODATA:
			rodata_sz += alloc_sz;
			break;
		case PVR_LAGUNA_FW_SEC_COREMEM_CODE:
			coremem_code_sz += alloc_sz;
			break;
		case PVR_LAGUNA_FW_SEC_COREMEM_DATA:
			coremem_data_sz += alloc_sz;
			break;
		default:
			return -EINVAL;
		}
	}

	if (!code_sz || !data_sz)
		return -EINVAL;

	code_alloc = PAGE_ALIGN(code_sz);
	data_alloc = PAGE_ALIGN(data_sz);
	rodata_alloc = PAGE_ALIGN(rodata_sz);
	coremem_code_alloc = PAGE_ALIGN(coremem_code_sz);
	coremem_data_alloc = PAGE_ALIGN(coremem_data_sz);

	if (code_alloc + coremem_code_alloc > laguna->fw_code_heap_size ||
	    data_alloc + coremem_data_alloc > laguna->fw_priv_data_heap_size ||
	    rodata_alloc > laguna->fw_rodata_heap_size)
		return -EFBIG;

	/*
	 * Place COREMEM_CODE right after CODE in FW_CODE_HEAP, COREMEM_DATA
	 * right after DATA in FW_PRIV_DATA_HEAP, and stage image_body and
	 * image_header page-aligned after COREMEM_CODE inside FW_CODE_HEAP
	 * within the 2 MiB TZ carveout so Trusty validates both inside the
	 * TZ region without overlapping any firmware section.
	 */
	coremem_code_off = PVR_LAGUNA_FW_CODE_HEAP_OFFSET + code_alloc;
	coremem_data_off = laguna->fw_priv_data_heap_off + data_alloc;
	body_off = coremem_code_off + coremem_code_alloc;
	hdr_off = body_off + PAGE_ALIGN((u64)body_size);
	end_off = hdr_off + PAGE_ALIGN((u64)out->hdr_size);
	if (end_off > PVR_LAGUNA_FW_CODE_HEAP_OFFSET + laguna->fw_code_heap_size ||
	    end_off >= SZ_2M)
		return -EFBIG;

	out->code_alloc_size = (u32)code_alloc;
	out->data_alloc_size = (u32)data_alloc;
	out->rodata_alloc_size = (u32)rodata_alloc;
	out->coremem_code_alloc_size = (u32)coremem_code_alloc;
	out->coremem_data_alloc_size = (u32)coremem_data_alloc;
	out->coremem_code_carveout_off = coremem_code_off;
	out->coremem_data_carveout_off = coremem_data_off;
	out->body_carveout_off = body_off;
	out->hdr_carveout_off = hdr_off;
	out->bvnc = le64_to_cpu(info.bvnc);

	return 0;
}

static int pvr_laguna_parse_signed_entry(const struct pvr_laguna_data *laguna,
					 const u8 *entry, u32 entry_len,
					 u32 entry_file_off, u32 abi_version,
					 struct pvr_laguna_fw_parsed *out)
{
	u32 hdr_size = 0, magic_off = 0;
	int err;

	err = pvr_laguna_detect_signed_hdr(entry, entry_len,
					   &hdr_size, &magic_off);
	if (err)
		return err;

	if (entry_len <= hdr_size)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	out->hdr_file_off = entry_file_off;
	out->hdr_size = hdr_size;
	out->hdr_magic_off = magic_off;
	out->body_file_off = entry_file_off + hdr_size;
	out->body_size = entry_len - hdr_size;
	out->abi_version = abi_version;

	return pvr_laguna_parse_fw_layout(laguna, entry + hdr_size,
					  entry_len - hdr_size, out);
}

static int pvr_laguna_validate_signed_fw(struct pvr_device *pvr_dev,
					 const struct firmware *fw,
					 struct pvr_laguna_fw_parsed *out)
{
	const struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u64 target_bvnc = pvr_gpu_id_to_packed_bvnc(&pvr_dev->gpu_id);
	struct pvr_laguna_fw_parsed fallback = { 0 };
	bool have_fallback = false;
	size_t pos = 0;
	int err;

	if (!fw || !fw->data || fw->size == 0 || fw->size > SZ_8M)
		return -EINVAL;

	/*
	 * Production rgx.fw.signed is a catalogue of one or more length-prefixed
	 * signed firmware images (u32 LE entry_len followed by entry bytes with
	 * a 2 KiB Pixel footer at entry_end - 0x800).
	 */
	while (pos + sizeof(__le32) <= fw->size) {
		struct pvr_laguna_fw_footer_hdr footer;
		struct pvr_laguna_fw_parsed cand;
		const u8 *entry;
		__le32 raw_len;
		u32 entry_len;

		memcpy(&raw_len, fw->data + pos, sizeof(raw_len));
		entry_len = le32_to_cpu(raw_len);
		if (entry_len < PVR_LAGUNA_FW_FOOTER_OFF_FROM_END ||
		    !IS_ALIGNED(entry_len, sizeof(u32)) ||
		    entry_len > fw->size - (pos + sizeof(raw_len)))
			break;

		entry = fw->data + pos + sizeof(raw_len);
		memcpy(&footer,
		       entry + entry_len - PVR_LAGUNA_FW_FOOTER_OFF_FROM_END,
		       sizeof(footer));

		if (le32_to_cpu(footer.magic) != PVR_LAGUNA_FW_FOOTER_MAGIC ||
		    le32_to_cpu(footer.footer_version) != PVR_LAGUNA_FW_FOOTER_VERSION ||
		    le32_to_cpu(footer.pa_range_count) > PVR_LAGUNA_FW_FOOTER_MAX_PA_RANGES)
			break;

		err = pvr_laguna_parse_signed_entry(laguna, entry, entry_len,
						    (u32)(pos + sizeof(raw_len)),
						    le32_to_cpu(footer.fwabi_version),
						    &cand);
		if (!err) {
			if (cand.bvnc == target_bvnc) {
				*out = cand;
				return 0;
			}
			if (!have_fallback) {
				fallback = cand;
				have_fallback = true;
			}
		}

		pos += sizeof(raw_len) + entry_len;
	}

	if (have_fallback) {
		*out = fallback;
		return 0;
	}

	/* Fallback: standalone signed image without 4-byte catalogue prefix. */
	return pvr_laguna_parse_signed_entry(laguna, fw->data, (u32)fw->size,
					     0, 0, out);
}

static void pvr_laguna_release_firmware(void *data)
{
	struct pvr_device *pvr_dev = data;

	release_firmware(pvr_dev->fw_dev.firmware);
	pvr_dev->fw_dev.firmware = NULL;
}

/**
 * pvr_laguna_request_signed_firmware() - Load and validate runtime rgx.fw.signed
 * @pvr_dev: Target PowerVR device.
 *
 * Firmware is supplied offline at runtime under /lib/firmware/google/rgx.fw.signed
 * and is never embedded in kernel sources.
 *
 * Returns:
 *  * 0 on success, or negative errno on failure.
 */
int pvr_laguna_request_signed_firmware(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct pvr_laguna_fw_parsed parsed;
	const struct firmware *fw;
	int err;

	if (!laguna)
		return -ENODEV;

	err = request_firmware(&fw, PVR_LAGUNA_SIGNED_FW_NAME, drm_dev->dev);
	if (err) {
		drm_err(drm_dev, "failed to load signed firmware %s (err=%d)\n",
			PVR_LAGUNA_SIGNED_FW_NAME, err);
		return err;
	}

	err = pvr_laguna_validate_signed_fw(pvr_dev, fw, &parsed);
	if (err) {
		drm_err(drm_dev,
			"invalid signed firmware %s (size=%zu, err=%d)\n",
			PVR_LAGUNA_SIGNED_FW_NAME, fw->size, err);
		release_firmware(fw);
		return err;
	}

	if (!pvr_laguna_fw_abi_supported(laguna->is_malibu, parsed.abi_version)) {
		drm_err(drm_dev,
			"unsupported signed firmware ABI %#x in %s (expected %#x; DDK 25.3 required)\n",
			parsed.abi_version, PVR_LAGUNA_SIGNED_FW_NAME,
			laguna->is_malibu ? PVR_MALIBU_FW_ABI_VERSION :
					    PVR_LAGUNA_FW_ABI_VERSION);
		release_firmware(fw);
		return -EINVAL;
	}

	laguna->fw_hdr_file_off = parsed.hdr_file_off;
	laguna->fw_hdr_size = parsed.hdr_size;
	laguna->fw_hdr_magic_off = parsed.hdr_magic_off;
	laguna->fw_body_file_off = parsed.body_file_off;
	laguna->fw_body_size = parsed.body_size;
	laguna->fw_abi_version = parsed.abi_version;
	laguna->fw_code_alloc_size = parsed.code_alloc_size;
	laguna->fw_data_alloc_size = parsed.data_alloc_size;
	laguna->fw_rodata_alloc_size = parsed.rodata_alloc_size;
	laguna->fw_coremem_code_alloc_size = parsed.coremem_code_alloc_size;
	laguna->fw_coremem_data_alloc_size = parsed.coremem_data_alloc_size;
	laguna->fw_coremem_code_carveout_off = parsed.coremem_code_carveout_off;
	laguna->fw_coremem_data_carveout_off = parsed.coremem_data_carveout_off;
	laguna->fw_body_carveout_off = parsed.body_carveout_off;
	laguna->fw_hdr_carveout_off = parsed.hdr_carveout_off;
	pvr_dev->fw_dev.firmware = fw;

	drm_info(drm_dev,
		 "validated signed Volcanic firmware %s (size=%zu, hdr=%#x@%#x, GPUF@%#x, body=%#x@%#x, abi=%#x, code=%#x, data=%#x, rodata=%#x, cm_code=%#x, cm_data=%#x)\n",
		 PVR_LAGUNA_SIGNED_FW_NAME, fw->size,
		 parsed.hdr_size, parsed.hdr_file_off,
		 parsed.hdr_file_off + parsed.hdr_magic_off,
		 parsed.body_size, parsed.body_file_off, parsed.abi_version,
		 parsed.code_alloc_size, parsed.data_alloc_size,
		 parsed.rodata_alloc_size, parsed.coremem_code_alloc_size,
		 parsed.coremem_data_alloc_size);

	return devm_add_action_or_reset(drm_dev->dev,
					pvr_laguna_release_firmware, pvr_dev);
}

static int pvr_laguna_stage_signed_fw(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	const struct firmware *fw = pvr_dev->fw_dev.firmware;
	size_t stage_map_size;
	u8 *carveout;

	if (!laguna || !fw || !laguna->fw_body_size || !laguna->fw_hdr_size)
		return -EINVAL;

	stage_map_size = max_t(size_t, PVR_LAGUNA_SECURE_FW_MEM_SIZE,
			       PAGE_ALIGN(laguna->fw_hdr_carveout_off +
					  PAGE_ALIGN((u64)laguna->fw_hdr_size)));
	if (laguna->fw_carveout_size < stage_map_size)
		return -EFBIG;

	carveout = memremap(laguna->fw_carveout_phys,
			    stage_map_size, MEMREMAP_WC);
	if (!carveout) {
		drm_err(drm_dev, "failed to remap gpu_fw carveout for staging\n");
		return -ENOMEM;
	}

	memset(carveout, 0, stage_map_size);
	memcpy(carveout + laguna->fw_body_carveout_off,
	       fw->data + laguna->fw_body_file_off, laguna->fw_body_size);
	memcpy(carveout + laguna->fw_hdr_carveout_off,
	       fw->data + laguna->fw_hdr_file_off, laguna->fw_hdr_size);

	/* Ensure staged firmware and zeroed sections reach DRAM before Trusty IPC. */
	wmb();
	memunmap(carveout);

	return 0;
}

static int pvr_laguna_trusty_send_fw(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct pvr_laguna_tz_req_fw req = { 0 };
	struct pvr_laguna_tz_rsp_base rsp = { 0 };
	u64 base = (u64)laguna->fw_carveout_phys;
	int ret;

	req.base.command = PVR_LAGUNA_GPU_SECURE_CMD_SEND_FW;
	req.base.version = PVR_LAGUNA_GPU_SECURE_FW_VER_25_2;

	req.image_body.pa = base + laguna->fw_body_carveout_off;
	req.image_body.fw_va = 0;
	req.image_body.size = laguna->fw_body_size;

	req.image_header.pa = base + laguna->fw_hdr_carveout_off;
	req.image_header.fw_va = 0;
	req.image_header.size = laguna->fw_hdr_size;

	req.section[PVR_LAGUNA_GPU_SECURE_SEC_CODE].pa =
		base + PVR_LAGUNA_FW_CODE_HEAP_OFFSET;
	req.section[PVR_LAGUNA_GPU_SECURE_SEC_CODE].fw_va = 0;
	req.section[PVR_LAGUNA_GPU_SECURE_SEC_CODE].size =
		laguna->fw_code_alloc_size;

	req.section[PVR_LAGUNA_GPU_SECURE_SEC_DATA].pa =
		base + laguna->fw_priv_data_heap_off;
	req.section[PVR_LAGUNA_GPU_SECURE_SEC_DATA].fw_va = 0;
	req.section[PVR_LAGUNA_GPU_SECURE_SEC_DATA].size =
		laguna->fw_data_alloc_size;

	if (laguna->fw_rodata_alloc_size) {
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_RODATA].pa =
			base + laguna->fw_rodata_heap_off;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_RODATA].fw_va = 0;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_RODATA].size =
			laguna->fw_rodata_alloc_size;
	}

	u32 coremem_va_base = pvr_laguna_is_meta_fw(pvr_dev) ?
			      VOLCANIC_METAFW_COREMEM_BASE :
			      PVR_LAGUNA_RISCV_FW_HEAP_BASE;

	if (laguna->fw_coremem_code_alloc_size) {
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_CODE].pa =
			base + laguna->fw_coremem_code_carveout_off;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_CODE].fw_va =
			coremem_va_base +
			(u32)laguna->fw_coremem_code_carveout_off;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_CODE].size =
			laguna->fw_coremem_code_alloc_size;
	}

	if (laguna->fw_coremem_data_alloc_size) {
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_DATA].pa =
			base + laguna->fw_coremem_data_carveout_off;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_DATA].fw_va =
			coremem_va_base +
			(u32)laguna->fw_coremem_data_carveout_off;
		req.section[PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_DATA].size =
			laguna->fw_coremem_data_alloc_size;
	}

	req.use_tf_a = 1;
	req.host_page_shift = PAGE_SHIFT;

	ret = pvr_laguna_tz_xchg(&laguna->tz, &req, sizeof(req),
				 &rsp, sizeof(rsp));
	if (ret < 0) {
		drm_err(drm_dev, "Trusty %s SEND_FIRMWARE_IMAGE failed (%d)\n",
			PVR_LAGUNA_TRUSTY_GPU_PORT, ret);
		return ret;
	}

	if (ret != sizeof(rsp) || rsp.command != req.base.command ||
	    rsp.result != 0) {
		drm_err(drm_dev,
			"Trusty %s rejected FW (len=%d, cmd=%u, result=%u)\n",
			PVR_LAGUNA_TRUSTY_GPU_PORT, ret,
			rsp.command, rsp.result);
		return -EACCES;
	}

	laguna->fw_authenticated = true;
	drm_info(drm_dev, "Trusty %s authenticated Volcanic firmware\n",
		 PVR_LAGUNA_TRUSTY_GPU_PORT);
	return 0;
}

static int pvr_laguna_fw_auth(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	int err;

	if (laguna->fw_authenticated)
		return 0;

	if (!laguna->tz_carveout_res)
		return -EBUSY;

	/*
	 * Stage and authenticate once per boot: Trusty locks the 2 MiB secure
	 * carveout, populates the FW page tables in FW_PT_HEAP, and invokes
	 * TF-A OEM_GPU_CONTROL_SETUP during SEND_FIRMWARE_IMAGE.
	 */
	err = pvr_laguna_stage_signed_fw(pvr_dev);
	if (err)
		return err;

	err = pvr_laguna_trusty_send_fw(pvr_dev);
	if (laguna->tz.msg_sent || !err)
		laguna->tz_carveout_locked = true;

	return err;
}

int pvr_laguna_fw_start(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	int err;

	if (!laguna)
		return -ENODEV;

	if (READ_ONCE(laguna->fw_wedged))
		return -EIO;

	err = pvr_laguna_fw_auth(pvr_dev);
	if (err)
		return err;

	err = pvr_laguna_smc_gpu_control(pvr_dev,
					 PVR_LAGUNA_OEM_GPU_CONTROL_START);
	if (err)
		return err;

	if (!READ_ONCE(laguna->fw_running))
		drm_info(from_pvr_device(pvr_dev),
			 "TF-A SMC_OEM_GPU_CONTROL START succeeded\n");

	WRITE_ONCE(laguna->fw_running, true);
	return 0;
}

#define PVR_LAGUNA_FW_BOOT_TIMEOUT_US		1000000U
#define PVR_LAGUNA_FW_HEALTH_TIMEOUT_US		100000U
#define PVR_LAGUNA_FW_POW_OFF_TIMEOUT_US	500000U
#define PVR_LAGUNA_RESTART_BURST_MAX		3U
#define PVR_LAGUNA_RESTART_WINDOW_SEC		5U
#define PVR_LAGUNA_HCS_DEFAULT_DEADLINE_MS	U32_MAX
#define PVR_LAGUNA_WDG_DEFAULT_PERIOD_US	2000000U
#define PVR_LAGUNA_CTX_MAX_DEADLINE_MS		30000U
#define PVR_LAGUNA_FAULT_PAGE_SIZE		SZ_4K
#define PVR_LAGUNA_FAULT_PAGE_POISON		0xdeadbee0U
#define PVR_LAGUNA_BVNC_STRING			"71.2.2448.1212"

void *pvr_laguna_fw_shared_vaddr(struct pvr_device *pvr_dev, u32 fw_offset)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna || !laguna->fw_shared_cpu ||
	    fw_offset < PVR_LAGUNA_FW_SHARED_HEAP_OFFSET ||
	    fw_offset >= PVR_LAGUNA_FW_SHARED_HEAP_OFFSET +
			 PVR_LAGUNA_FW_SHARED_HEAP_SIZE)
		return NULL;

	return (u8 *)laguna->fw_shared_cpu +
	       (fw_offset - PVR_LAGUNA_FW_SHARED_HEAP_OFFSET);
}

phys_addr_t pvr_laguna_fw_shared_paddr(struct pvr_device *pvr_dev,
				       u32 fw_offset)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna ||
	    fw_offset < PVR_LAGUNA_FW_SHARED_HEAP_OFFSET ||
	    fw_offset >= PVR_LAGUNA_FW_SHARED_HEAP_OFFSET +
			 PVR_LAGUNA_FW_SHARED_HEAP_SIZE)
		return 0;

	return laguna->fw_carveout_phys + fw_offset;
}

bool pvr_laguna_use_abi_v29(const struct pvr_device *pvr_dev)
{
	const struct pvr_laguna_data *laguna = pvr_dev ? pvr_dev->laguna : NULL;

	return laguna && (laguna->fw_abi_version >= PVR_LAGUNA_FWIF_ABI_29 ||
			  (!laguna->fw_abi_version && laguna->is_malibu));
}

bool pvr_laguna_is_meta_fw(const struct pvr_device *pvr_dev)
{
	return pvr_dev && PVR_HAS_FEATURE(pvr_dev, meta);
}

bool pvr_laguna_fw_ready(const struct pvr_device *pvr_dev)
{
	return pvr_dev->laguna && pvr_dev->laguna->fw_authenticated &&
	       pvr_dev->laguna->fwif_sysinit &&
	       !READ_ONCE(pvr_dev->laguna->fw_wedged);
}

bool pvr_laguna_kccb_ready(const struct pvr_device *pvr_dev)
{
	return pvr_dev->laguna && !READ_ONCE(pvr_dev->laguna->fw_wedged) &&
	       READ_ONCE(pvr_dev->laguna->fw_kccb_ready);
}

bool pvr_laguna_is_wedged(const struct pvr_device *pvr_dev)
{
	return pvr_dev->laguna && READ_ONCE(pvr_dev->laguna->fw_wedged);
}

bool pvr_laguna_power_is_idle(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna || !READ_ONCE(laguna->fw_kccb_ready) || !laguna->fwif_sysdata)
		return true;

	return READ_ONCE(laguna->fwif_sysdata->pow_state) == ROGUE_FWIF_POW_IDLE &&
	       pvr_laguna_kccb_is_idle(pvr_dev);
}

bool pvr_laguna_needs_reset(const struct pvr_device *pvr_dev)
{
	const struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u32 hwr_flags;

	if (!laguna || !laguna->fwif_sysdata)
		return false;

	hwr_flags = READ_ONCE(laguna->fwif_sysdata->hwr_state_flags);
	return (hwr_flags & (ROGUE_FWIF_HWR_FW_FAULT |
			     ROGUE_FWIF_HWR_RESTART_REQUESTED)) != 0;
}

void pvr_laguna_clear_hwr_flags(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna || !laguna->fwif_sysdata)
		return;

	laguna->fwif_sysdata->hwr_state_flags &=
		~(ROGUE_FWIF_HWR_FW_FAULT | ROGUE_FWIF_HWR_RESTART_REQUESTED);
	wmb(); /* Ensure cleared HWR flags reach WC carveout before FW restart. */
}

static void pvr_laguna_restart_worker(struct work_struct *work)
{
	struct pvr_laguna_data *laguna =
		container_of(work, struct pvr_laguna_data, restart_work);
	struct pvr_device *pvr_dev = laguna->pvr_dev;
	int err;

	if (!pvr_dev || pvr_dev->lost)
		return;

	if (READ_ONCE(laguna->fw_wedged)) {
		pvr_device_lost(pvr_dev);
		return;
	}

	if (!READ_ONCE(pvr_dev->fw_dev.initialised))
		return;

	drm_warn(from_pvr_device(pvr_dev),
		 "Laguna executing async GPU restart recovery\n");
	err = pvr_power_reset(pvr_dev, false);
	if (err)
		drm_err(from_pvr_device(pvr_dev),
			"Laguna async GPU restart failed (%d)\n", err);
}

void pvr_laguna_schedule_restart(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	unsigned long flags;
	bool allow = true;

	if (!laguna || !pvr_dev->sched_wq || pvr_dev->lost ||
	    READ_ONCE(laguna->fw_wedged))
		return;

	spin_lock_irqsave(&laguna->restart_lock, flags);
	if (!laguna->restart_burst_count ||
	    time_after(jiffies, laguna->restart_window_jiffies +
		       PVR_LAGUNA_RESTART_WINDOW_SEC * HZ)) {
		laguna->restart_window_jiffies = jiffies;
		laguna->restart_burst_count = 0;
	}
	if (laguna->restart_burst_count >= PVR_LAGUNA_RESTART_BURST_MAX)
		allow = false;
	else
		laguna->restart_burst_count++;
	spin_unlock_irqrestore(&laguna->restart_lock, flags);

	if (!allow) {
		drm_err_ratelimited(from_pvr_device(pvr_dev),
				    "Laguna GPU restart rate-limited (%u restarts in %us)\n",
				    PVR_LAGUNA_RESTART_BURST_MAX,
				    PVR_LAGUNA_RESTART_WINDOW_SEC);
		return;
	}

	queue_work(pvr_dev->sched_wq, &laguna->restart_work);
}

static const char *pvr_laguna_mmu_level_name(u32 level)
{
	switch (level) {
	case 0:
		return "PT";
	case 1:
		return "PD";
	case 2:
		return "PC";
	case 3:
		return "CatBase";
	default:
		return "unknown";
	}
}

static const char *pvr_laguna_mmu_req_name(u32 jones_bif_id, u32 bank,
					   u32 req_id, bool fbm, bool writeback)
{
	if (fbm)
		return writeback ? "FBM-hdr" : "FBM";

	if (bank == jones_bif_id) {
		if (req_id == 0)
			return "IPP";
		if (req_id <= 14)
			return "DCE";
		if (req_id <= 19)
			return "TDM";
		if (req_id == 20)
			return "PM";
		if (req_id <= 31)
			return "CDM";
		if (req_id == 32)
			return "FW";
		if (req_id == 33)
			return "FW_DMA";
		if (req_id <= 49)
			return "TE";
		if (req_id <= 52)
			return "RCE";
		return "Jones";
	}

	if (bank < jones_bif_id)
		return (bank & 1U) ? "SPU-BIFB" : "SPU-BIFA";

	return writeback ? "WB" : "unknown";
}

static void pvr_laguna_log_mmu_fault(struct pvr_device *pvr_dev,
				     const char *tag, u64 status1, u64 status2)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u32 jones_bif_id = (laguna && laguna->is_malibu) ?
			   VOLCANIC_CXTP_48_1536_JONES_BIF_ID :
			   VOLCANIC_DXT_48_1536_JONES_BIF_ID;
	u32 level, req_id, pc_ctx, ftype, bank, tag_sb;
	bool valid, rnw, fbm, wb;
	u64 va;

	if (!status1 && !status2)
		return;

	valid = !!(status1 & VOLCANIC_CR_MMU_FAULT_STATUS1_FAULT_EN);
	ftype = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS1_TYPE_MASK, status1);
	rnw = !!(status1 & VOLCANIC_CR_MMU_FAULT_STATUS1_RNW_EN);
	va = status1 & VOLCANIC_CR_MMU_FAULT_STATUS1_ADDRESS_MASK;
	pc_ctx = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS1_CONTEXT_MASK, status1);
	req_id = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS1_REQ_ID_MASK, status1);
	level = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS1_LEVEL_MASK, status1);
	bank = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS2_BIF_ID_MASK, status2);
	wb = !!(status2 & VOLCANIC_CR_MMU_FAULT_STATUS2_WRITEBACK_EN);
	fbm = !!(status2 & VOLCANIC_CR_MMU_FAULT_STATUS2_FBM_FAULT_EN);
	tag_sb = FIELD_GET(VOLCANIC_CR_MMU_FAULT_STATUS2_TAG_SB_MASK, status2);

	drm_err(from_pvr_device(pvr_dev),
		"Laguna MMU fault [%s]: valid=%u %s va=%#llx level=%s(%u) pc=%u bank=%u req=%s(%#x) sb=%#x type=%u last_cdm(cs=%#llx ctx=%#llx stk=%#llx flg=%#x)\n",
		tag, valid ? 1U : 0U, rnw ? "read" : "write", va,
		pvr_laguna_mmu_level_name(level), level, pc_ctx, bank,
		pvr_laguna_mmu_req_name(jones_bif_id, bank, req_id, fbm, wb),
		req_id, tag_sb, ftype,
		laguna ? READ_ONCE(laguna->last_cdm_cs_base) : 0ULL,
		laguna ? READ_ONCE(laguna->last_cdm_ctx_state_base) : 0ULL,
		laguna ? READ_ONCE(laguna->last_cdm_stack_base) : 0ULL,
		laguna ? READ_ONCE(laguna->last_cdm_flags) : 0U);
}

void pvr_laguna_dump_fw_state(struct pvr_device *pvr_dev, const char *reason)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u32 k_woff = 0, k_roff = 0, fw_woff = 0, fw_roff = 0;
	u32 exec = 0, irq_cnt = 0, pow_st = 0, faults = 0, hwr_flags = 0;
	u32 fw_state = 0, os_state = 0, alive_fw = 0, alive_os = 0, os_id_st = 0;
	u32 cr_poll_addr = 0, cr_poll_mask = 0;
	u32 irq_os0 = 0, ev_stat = 0, scratch14 = 0, spu_en = 0;
	u32 mts_intctx = 0, mts_bgctx = 0, dm4_en = 0, mba_itr = 0;
	u64 mmu1 = 0, mmu2 = 0, mmu_meta = 0, clk_ctrl0 = 0;
	bool regs_active;

	if (!laguna)
		return;

	if (laguna->kccb_ctl) {
		k_woff = READ_ONCE(laguna->kccb_ctl->write_offset);
		k_roff = READ_ONCE(laguna->kccb_ctl->read_offset);
	}
	if (laguna->fwccb_ctl) {
		fw_woff = READ_ONCE(laguna->fwccb_ctl->write_offset);
		fw_roff = READ_ONCE(laguna->fwccb_ctl->read_offset);
	}
	if (laguna->fwif_connection_ctl) {
		fw_state = READ_ONCE(laguna->fwif_connection_ctl->connection_fw_state);
		os_state = READ_ONCE(laguna->fwif_connection_ctl->connection_os_state);
		alive_fw = READ_ONCE(laguna->fwif_connection_ctl->alive_fw_token);
		alive_os = READ_ONCE(laguna->fwif_connection_ctl->alive_os_token);
	}
	if (laguna->fwif_runtime_cfg)
		os_id_st = READ_ONCE(laguna->fwif_runtime_cfg->os_id_status);
	if (laguna->fwif_osdata) {
		exec = READ_ONCE(laguna->fwif_osdata->kccb_cmds_executed);
		irq_cnt = READ_ONCE(laguna->fwif_osdata->interrupt_count);
	}
	if (laguna->fwif_sysdata) {
		pow_st = READ_ONCE(laguna->fwif_sysdata->pow_state);
		faults = READ_ONCE(laguna->fwif_sysdata->fw_faults);
		cr_poll_addr = READ_ONCE(laguna->fwif_sysdata->cr_poll_addr);
		cr_poll_mask = READ_ONCE(laguna->fwif_sysdata->cr_poll_mask);
		hwr_flags = READ_ONCE(laguna->fwif_sysdata->hwr_state_flags);
	}

	regs_active = pvr_dev->regs && READ_ONCE(laguna->fw_running) &&
		      !READ_ONCE(laguna->fw_wedged) &&
		      !pm_runtime_status_suspended(drm_dev->dev);
	if (regs_active) {
		irq_os0 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_STATUS);
		ev_stat = pvr_cr_read32(pvr_dev, VOLCANIC_CR_EVENT_STATUS);
		scratch14 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SCRATCH14);
		spu_en = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_ENABLE);
		mts_intctx = pvr_cr_read32(pvr_dev, VOLCANIC_CR_MTS_INTCTX);
		mts_bgctx = pvr_cr_read32(pvr_dev, VOLCANIC_CR_MTS_BGCTX);
		dm4_en = pvr_cr_read32(pvr_dev, VOLCANIC_CR_MTS_DM4_INTERRUPT_ENABLE);
		if (laguna->mba_glue &&
		    laguna->mba_glue_size >= laguna->mba_glue_intr_off + sizeof(u32))
			mba_itr = readl(laguna->mba_glue + laguna->mba_glue_intr_off);
		clk_ctrl0 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_CLK_CTRL0);
		mmu1 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS1);
		mmu2 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS2);
		mmu_meta = pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS_META);
	}

	drm_warn(drm_dev,
		 "Laguna FW state [%s]: kccb=%u/%u(sz=%u) fwccb=%u/%u(sz=%u) exec=%u irq_cnt=%u done=%llu/%u conn=%u/%u(tok=%u/%u os_id=%#x) pow=%u faults=%u hwr=%#x poll=%#x/%#x regs=%u irq=%#x ev=%#x mts=%#x/%#x dm4=%#x mba=%#x s14=%u spu=%#x clk0=%#llx mmu=%#llx/%#llx/%#llx\n",
		 reason, k_woff, k_roff, laguna->kccb_cmd_size,
		 fw_woff, fw_roff, laguna->fwccb_cmd_size, exec, irq_cnt,
		 (u64)atomic64_read(&laguna->jobs_completed),
		 READ_ONCE(laguna->last_completed_seqno),
		 fw_state, os_state, alive_fw, alive_os, os_id_st,
		 pow_st, faults, hwr_flags, cr_poll_addr, cr_poll_mask,
		 regs_active ? 1U : 0U, irq_os0, ev_stat, mts_intctx,
		 mts_bgctx, dm4_en, mba_itr, scratch14, spu_en,
		 clk_ctrl0, mmu1, mmu2, mmu_meta);
	if (regs_active) {
		u64 cdm_cs_cr = pvr_cr_read64(pvr_dev, VOLCANIC_CR_CDM_CTRL_STREAM_BASE);
		u32 cdm_csw = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_CONTEXT_STORE_STATUS);
		u32 cdm_dir = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_DIRECT_STREAM);
		u64 tpu_tag = pvr_cr_read64(pvr_dev, VOLCANIC_CR_TPU_TAG_CDM_CTRL);
		u32 cr4360 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_USC_TASKS_STRIDE);
		u32 cr4378 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_MULTI_SPU);
		u32 usrm0 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_USRM_0);
		u32 usrm1 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_USRM_1);
		u32 usrm2 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_CDM_USRM_2);
		u32 spu_p0 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_POWER_0);
		u32 spu_p1 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_POWER_1);
		u32 spu_p2 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_POWER_2);
		u32 spu_p3 = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_POWER_3);
		u64 usc_s0 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_USC_SLOTS_0);
		u64 usc_s1 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_USC_SLOTS_1);
		u64 usc_s2 = pvr_cr_read64(pvr_dev, VOLCANIC_CR_USC_SLOTS_2);
		u64 pds_csum[VOLCANIC_DXT_48_1536_NUM_SPUS];
		u64 usc_csum[VOLCANIC_DXT_48_1536_NUM_USCS];
		u32 usc_st[VOLCANIC_DXT_48_1536_NUM_USCS];
		u32 saved_spu_sel, saved_usc_sel;

		saved_spu_sel = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_PDS_INDIRECT);
		for (u32 i = 0; i < VOLCANIC_DXT_48_1536_NUM_SPUS; i++) {
			pvr_cr_write32(pvr_dev, VOLCANIC_CR_SPU_PDS_INDIRECT, i);
			(void)pvr_cr_read32(pvr_dev, VOLCANIC_CR_SPU_PDS_INDIRECT);
			pds_csum[i] = pvr_cr_read64(pvr_dev, VOLCANIC_CR_PDS_CDM_CHECKSUM);
		}
		pvr_cr_write32(pvr_dev, VOLCANIC_CR_SPU_PDS_INDIRECT, saved_spu_sel);

		saved_usc_sel = pvr_cr_read32(pvr_dev, VOLCANIC_CR_USC_INDIRECT);
		for (u32 i = 0; i < VOLCANIC_DXT_48_1536_NUM_USCS; i++) {
			pvr_cr_write32(pvr_dev, VOLCANIC_CR_USC_INDIRECT, i);
			(void)pvr_cr_read32(pvr_dev, VOLCANIC_CR_USC_INDIRECT);
			usc_st[i] = pvr_cr_read32(pvr_dev, VOLCANIC_CR_USC_STATUS);
			usc_csum[i] = pvr_cr_read64(pvr_dev, VOLCANIC_CR_USC_CHECKSUM);
		}
		pvr_cr_write32(pvr_dev, VOLCANIC_CR_USC_INDIRECT, saved_usc_sel);

		drm_warn(drm_dev,
			 "Laguna CDM/SPU [%s]: cs=%#llx csw=%#x dir=%#x tpu_tag=%#llx cr4360=%#x cr4378=%#x usrm=%#x/%#x/%#x spu_p=%#x/%#x/%#x/%#x\n",
			 reason, cdm_cs_cr, cdm_csw, cdm_dir, tpu_tag,
			 cr4360, cr4378, usrm0, usrm1, usrm2,
			 spu_p0, spu_p1, spu_p2, spu_p3);
		drm_warn(drm_dev,
			 "Laguna USC slots [%s]: 0=%#018llx 1=%#018llx 2=%#018llx\n",
			 reason, usc_s0, usc_s1, usc_s2);
		drm_warn(drm_dev,
			 "Laguna PDS/USC hwr [%s]: pds_cdm=%#llx/%#llx usc_st=%#x/%#x/%#x/%#x/%#x/%#x\n",
			 reason, pds_csum[0], pds_csum[1],
			 usc_st[0], usc_st[1], usc_st[2],
			 usc_st[3], usc_st[4], usc_st[5]);
		u64 cr_timer_now = pvr_cr_read64(pvr_dev, VOLCANIC_CR_TIMER);
		u32 pm_pr_en = pvr_cr_read32(pvr_dev, VOLCANIC_CR_PM_PARTIAL_RENDER_ENABLE);
		u32 geom_ph = pvr_cr_read32(pvr_dev, VOLCANIC_CR_PERF_PHASE_GEOM);
		u32 geom_cyc = pvr_cr_read32(pvr_dev, VOLCANIC_CR_PERF_CYCLE_GEOM_TOTAL);
		u32 frag_ph = pvr_cr_read32(pvr_dev, VOLCANIC_CR_PERF_PHASE_FRAG);
		u32 frag_cyc = pvr_cr_read32(pvr_dev, VOLCANIC_CR_PERF_CYCLE_FRAG_TOTAL);

		drm_warn(drm_dev,
			 "Laguna USC csum [%s]: %#llx %#llx %#llx %#llx %#llx %#llx\n",
			 reason, usc_csum[0], usc_csum[1], usc_csum[2],
			 usc_csum[3], usc_csum[4], usc_csum[5]);
		drm_warn(drm_dev,
			 "Laguna GEOM/3D CSR [%s]: timer=%#llx pm_pr=%#x geom_ph=%#x geom_cyc=%u frag_ph=%#x frag_cyc=%u\n",
			 reason, cr_timer_now, pm_pr_en, geom_ph, geom_cyc,
			 frag_ph, frag_cyc);
	}
	if (mmu1 || mmu2)
		pvr_laguna_log_mmu_fault(pvr_dev, reason, mmu1, mmu2);
	if (mmu_meta & VOLCANIC_CR_MMU_FAULT_STATUS1_FAULT_EN)
		pvr_laguna_log_mmu_fault(pvr_dev, "meta-fw", mmu_meta, 0);

	if (faults && laguna->fwif_sysdata) {
		u32 count = min_t(u32, faults, 4U);
		u32 start = faults - count;

		for (u32 i = start; i < faults; i++) {
			const struct pvr_laguna_fwif_fault_info *fi =
				&laguna->fwif_sysdata->fault_info[i % PVR_LAGUNA_FWFAULTINFO_MAX];
			u64 fault_data = READ_ONCE(fi->data);
			u32 shared_off = (u32)(fault_data &
					       (PVR_LAGUNA_FW_HEAP_RAW_SIZE - 1U));
			const u32 *words;

			drm_err(drm_dev,
				"Laguna FW fault[%u] [%s]: %.200s:%u %.200s (data=%#llx cr_t=%llu)\n",
				i, reason, fi->assert_path,
				READ_ONCE(fi->line_num), fi->assert_info,
				fault_data, READ_ONCE(fi->cr_timer));

			if (i == faults - 1U &&
			    IS_ALIGNED(shared_off, sizeof(u32)) &&
			    ((pvr_laguna_is_meta_fw(pvr_dev) &&
			      ((fault_data & ~0x01ffffffULL) == 0x10000000ULL ||
			       (fault_data & ~0x01ffffffULL) == 0x70000000ULL ||
			       (fault_data & ~0x01ffffffULL) == 0xf0000000ULL)) ||
			     (!pvr_laguna_is_meta_fw(pvr_dev) &&
			      (fault_data & 0x7e000000ULL) ==
			      VOLCANIC_RISCVFW_SHARED_UNCACHED_DATA0_BASE)) &&
			    shared_off >= PVR_LAGUNA_FW_SHARED_HEAP_OFFSET &&
			    shared_off + 8U * sizeof(u32) <=
			    PVR_LAGUNA_FW_SHARED_HEAP_OFFSET +
			    PVR_LAGUNA_FW_SHARED_HEAP_SIZE) {
				words = pvr_laguna_fw_shared_vaddr(pvr_dev, shared_off);
				if (words) {
					drm_err(drm_dev,
						"Laguna FW fault data @%#x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
						shared_off,
						words[0], words[1], words[2], words[3],
						words[4], words[5], words[6], words[7]);
				}
			}
		}
	}

	if (laguna->fwif_hwrinfobuf) {
		struct pvr_laguna_fwif_hwrinfobuf *hwr = laguna->fwif_hwrinfobuf;
		u32 hwr_cnt = READ_ONCE(hwr->hwr_counter);
		u32 wr_idx = READ_ONCE(hwr->write_index);

		drm_warn(drm_dev,
			 "Laguna HWR [%s]: cnt=%u wr_idx=%u lockup(gp=%u tdm=%u geom=%u 3d=%u cdm=%u) cdm_overrun=%u cdm_rej=%u\n",
			 reason, hwr_cnt, wr_idx,
			 READ_ONCE(hwr->dm_lockup_cnt[PVR_LAGUNA_DM_GP]),
			 READ_ONCE(hwr->dm_lockup_cnt[PVR_LAGUNA_DM_TDM]),
			 READ_ONCE(hwr->dm_lockup_cnt[PVR_LAGUNA_DM_GEOM]),
			 READ_ONCE(hwr->dm_lockup_cnt[PVR_LAGUNA_DM_3D]),
			 READ_ONCE(hwr->dm_lockup_cnt[PVR_LAGUNA_DM_CDM]),
			 READ_ONCE(hwr->dm_overrun_cnt[PVR_LAGUNA_DM_CDM]),
			 READ_ONCE(hwr->dm_rejected_cnt[PVR_LAGUNA_DM_CDM]));

		if (hwr_cnt > 0U) {
			u32 max_entries = PVR_LAGUNA_HWRINFOBUF_MAX_ENTRIES;
			u32 max_idx = max_entries - 1U;
			u32 slot = (wr_idx == max_entries && hwr_cnt > max_entries) ?
				   max_idx :
				   (wr_idx ? min_t(u32, wr_idx - 1U, max_idx) : 0U);
			const struct pvr_laguna_fwif_hwr_info *hi = &hwr->hwr_info[slot];
			u64 cr_t = READ_ONCE(hi->cr_timer);
			u64 cr_start = READ_ONCE(hi->cr_timer_start);
			u64 hwr_cyc = (cr_start && cr_t >= cr_start) ?
				      ((cr_t - cr_start) << 8) : 0ULL;

			drm_warn(drm_dev,
				 "Laguna HWR[%u] [%s]: num=%u dm=%u type=%u flags=%#x ev=%#x hwrt=%#x hw_err=%#x cr768=%#x cr648=%#x pid=%u frame=%u proc=%.16s\n",
				 slot, reason, READ_ONCE(hi->hwr_number),
				 READ_ONCE(hi->dm), READ_ONCE(hi->hwr_type),
				 READ_ONCE(hi->recovery_flags),
				 READ_ONCE(hi->cr_event_status),
				 READ_ONCE(hi->active_hwr_cmd),
				 READ_ONCE(hi->pad_54),
				 READ_ONCE(hi->cr_0768), READ_ONCE(hi->cr_0648),
				 READ_ONCE(hi->pid), READ_ONCE(hi->frame_num),
				 hi->proc_name);
			drm_warn(drm_dev,
				 "Laguna HWR[%u] data [%s]: %08x %08x %08x %08x %08x %08x %08x %08x cr_t=%#llx cr_start=%#llx cyc=%llu os_t=%#llx\n",
				 slot, reason,
				 READ_ONCE(hi->data[0]), READ_ONCE(hi->data[1]),
				 READ_ONCE(hi->data[2]), READ_ONCE(hi->data[3]),
				 READ_ONCE(hi->data[4]), READ_ONCE(hi->data[5]),
				 READ_ONCE(hi->data[6]), READ_ONCE(hi->data[7]),
				 cr_t, cr_start, hwr_cyc,
				 READ_ONCE(hi->os_timer));
		}
	}

	if (laguna->fwif_tracebuf) {
		struct pvr_laguna_fwif_tracebuf_space *tb = &laguna->fwif_tracebuf->tracebuf;

		if (tb->assert_path[0] || tb->assert_info[0]) {
			drm_err(drm_dev,
				"Laguna FW ASSERT [%s]: %.200s:%u %.200s\n",
				reason, tb->assert_path,
				READ_ONCE(tb->assert_line), tb->assert_info);
		} else {
			drm_warn(drm_dev,
				 "Laguna FW trace [%s]: ptr=%u wrap=%u (no assert)\n",
				 reason, READ_ONCE(tb->trace_pointer),
				 READ_ONCE(tb->wrap_count));
		}
	}
}

u32 pvr_laguna_kccb_used_slot_count_locked(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u32 wr_offset, rd_offset;

	lockdep_assert_held(&pvr_dev->kccb.ccb.lock);

	if (!laguna || !laguna->kccb_ctl)
		return 0;

	wr_offset = READ_ONCE(laguna->kccb_ctl->write_offset);
	rd_offset = READ_ONCE(laguna->kccb_ctl->read_offset);

	if (wr_offset >= PVR_LAGUNA_KCCB_NUMCMDS ||
	    rd_offset >= PVR_LAGUNA_KCCB_NUMCMDS) {
		drm_err_once(from_pvr_device(pvr_dev),
			     "Corrupt Laguna KCCB indices (rd=%u, wr=%u)\n",
			     rd_offset, wr_offset);
		return pvr_dev->kccb.slot_count - 1U;
	}

	if (wr_offset >= rd_offset)
		return wr_offset - rd_offset;

	return wr_offset + pvr_dev->kccb.slot_count - rd_offset;
}

bool pvr_laguna_kccb_is_idle(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	bool idle;

	if (!laguna || !laguna->kccb_ctl)
		return true;

	mutex_lock(&pvr_dev->kccb.ccb.lock);
	idle = READ_ONCE(laguna->kccb_ctl->write_offset) ==
	       READ_ONCE(laguna->kccb_ctl->read_offset);
	mutex_unlock(&pvr_dev->kccb.ccb.lock);

	return idle;
}

u32 pvr_laguna_translate_cccb_cmd_type(u32 rogue_cmd_type)
{
	switch (rogue_cmd_type) {
	case ROGUE_FWIF_CCB_CMD_TYPE_GEOM:
		return PVR_LAGUNA_CCB_CMD_TYPE_TA;
	case ROGUE_FWIF_CCB_CMD_TYPE_TQ_3D:
		return PVR_LAGUNA_CCB_CMD_TYPE_TQ_3D;
	case ROGUE_FWIF_CCB_CMD_TYPE_FRAG:
		return PVR_LAGUNA_CCB_CMD_TYPE_3D;
	case ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR:
		return PVR_LAGUNA_CCB_CMD_TYPE_3D_PR;
	case ROGUE_FWIF_CCB_CMD_TYPE_CDM:
		return PVR_LAGUNA_CCB_CMD_TYPE_CDM;
	case ROGUE_FWIF_CCB_CMD_TYPE_TQ_TDM:
		return PVR_LAGUNA_CCB_CMD_TYPE_TQ_TDM;
	case ROGUE_FWIF_CCB_CMD_TYPE_NULL:
		return PVR_LAGUNA_CCB_CMD_TYPE_NULL;
	case ROGUE_FWIF_CCB_CMD_TYPE_FENCE:
		return PVR_LAGUNA_CCB_CMD_TYPE_FENCE;
	case ROGUE_FWIF_CCB_CMD_TYPE_UPDATE:
		return PVR_LAGUNA_CCB_CMD_TYPE_UPDATE;
	case ROGUE_FWIF_CCB_CMD_TYPE_FENCE_PR:
		return PVR_LAGUNA_CCB_CMD_TYPE_FENCE_PR;
	case ROGUE_FWIF_CCB_CMD_TYPE_PADDING:
		return PVR_LAGUNA_CCB_CMD_TYPE_PADDING;
	default:
		return rogue_cmd_type;
	}
}

static void
pvr_laguna_copy_kick_data(struct pvr_laguna_kccb_cmd_kick *dst,
			  const struct rogue_fwif_kccb_cmd_kick_data *src)
{
	u32 count = min_t(u32, src->num_cleanup_ctl, ARRAY_SIZE(dst->cleanup_ctl));

	dst->context_fw_addr = src->context_fw_addr;
	dst->cwoff_update = src->client_woff_update;
	dst->cwrap_mask_update = src->client_wrap_mask_update;
	dst->num_cleanup_ctl = count;
	for (u32 i = 0; i < count; i++)
		dst->cleanup_ctl[i] = src->cleanup_ctl_fw_addr[i];
}

static int pvr_laguna_translate_kccb_cmd(const struct rogue_fwif_kccb_cmd *in,
					 struct pvr_laguna_fwif_kccb_cmd *out)
{
	memset(out, 0, sizeof(*out));
	out->kccb_flags = in->kccb_flags;

	switch (in->cmd_type) {
	case ROGUE_FWIF_KCCB_CMD_KICK:
		out->cmd_type = PVR_LAGUNA_KCCB_CMD_KICK;
		pvr_laguna_copy_kick_data(&out->data.kick,
					  &in->cmd_data.cmd_kick_data);
		return 0;

	case ROGUE_FWIF_KCCB_CMD_COMBINED_GEOM_FRAG_KICK: {
		const struct rogue_fwif_kccb_cmd_combined_geom_frag_kick_data *src =
			&in->cmd_data.combined_geom_frag_cmd_kick_data;

		out->cmd_type = PVR_LAGUNA_KCCB_CMD_COMBINED_TA_3D_KICK;
		pvr_laguna_copy_kick_data(&out->data.combined_kick.geom,
					  &src->geom_cmd_kick_data);
		pvr_laguna_copy_kick_data(&out->data.combined_kick.frag,
					  &src->frag_cmd_kick_data);
		return 0;
	}

	case ROGUE_FWIF_KCCB_CMD_FREELIST_GROW_UPDATE: {
		const struct rogue_fwif_freelist_gs_data *src =
			&in->cmd_data.free_list_gs_data;

		out->cmd_type = PVR_LAGUNA_KCCB_CMD_FREELIST_GROW_UPDATE;
		out->data.freelist_gs.freelist_fw_addr = src->freelist_fw_addr;
		out->data.freelist_gs.delta_pages = src->delta_pages;
		out->data.freelist_gs.new_pages = src->new_pages;
		out->data.freelist_gs.ready_pages = src->ready_pages;
		return 0;
	}

	case ROGUE_FWIF_KCCB_CMD_FREELISTS_RECONSTRUCTION_UPDATE: {
		const struct rogue_fwif_freelists_reconstruction_data *src =
			&in->cmd_data.free_lists_reconstruction_data;
		u32 count = min_t(u32, src->freelist_count,
				  ARRAY_SIZE(out->data.fl_reconstruct.freelist_ids));

		out->cmd_type = PVR_LAGUNA_KCCB_CMD_FREELISTS_RECONSTRUCTION_UPDATE;
		out->data.fl_reconstruct.freelist_count = count;
		for (u32 i = 0; i < count; i++) {
			u32 id = src->freelist_ids[i];
			u64 v29_id = id & ~ROGUE_FWIF_FREELISTS_RECONSTRUCTION_FAILED_FLAG;

			if (id & ROGUE_FWIF_FREELISTS_RECONSTRUCTION_FAILED_FLAG)
				v29_id |= PVR_LAGUNA_FL_RECONSTRUCT_FAIL_BIT;
			out->data.fl_reconstruct.freelist_ids[i] = v29_id;
		}
		return 0;
	}

	case ROGUE_FWIF_KCCB_CMD_MMUCACHE: {
		u32 in_flags = in->cmd_data.mmu_cache_data.cache_flags;
		u32 out_flags = 0;

		if (in_flags & ROGUE_FWIF_MMUCACHEDATA_FLAGS_PT)
			out_flags |= PVR_LAGUNA_MMUCACHE_FLAGS_PT;
		if (in_flags & ROGUE_FWIF_MMUCACHEDATA_FLAGS_PD)
			out_flags |= PVR_LAGUNA_MMUCACHE_FLAGS_PD;
		if (in_flags & ROGUE_FWIF_MMUCACHEDATA_FLAGS_PC)
			out_flags |= PVR_LAGUNA_MMUCACHE_FLAGS_PC;
		if (!(out_flags & (PVR_LAGUNA_MMUCACHE_FLAGS_PT |
				   PVR_LAGUNA_MMUCACHE_FLAGS_PD |
				   PVR_LAGUNA_MMUCACHE_FLAGS_PC))) {
			out_flags |= PVR_LAGUNA_MMUCACHE_FLAGS_PT |
				     PVR_LAGUNA_MMUCACHE_FLAGS_PD |
				     PVR_LAGUNA_MMUCACHE_FLAGS_PC;
		}
		/*
		 * Always request a host IRQ on MMU cache flushes so waiters in
		 * pvr_mmu_flush_exec() and bind IRQ health checks wake promptly.
		 */
		out_flags |= PVR_LAGUNA_MMUCACHE_FLAGS_INTERRUPT;

		out->cmd_type = PVR_LAGUNA_KCCB_CMD_MMUCACHE;
		out->data.mmucache.cache_flags = out_flags;
		out->data.mmucache.mmu_cache_sync_fw_addr =
			in->cmd_data.mmu_cache_data.mmu_cache_sync_fw_addr;
		out->data.mmucache.mmu_cache_sync_update_value =
			in->cmd_data.mmu_cache_data.mmu_cache_sync_update_value;
		return 0;
	}

	case ROGUE_FWIF_KCCB_CMD_CLEANUP:
		out->cmd_type = PVR_LAGUNA_KCCB_CMD_CLEANUP;
		switch (in->cmd_data.cleanup_data.cleanup_type) {
		case ROGUE_FWIF_CLEANUP_FWCOMMONCONTEXT:
			out->data.cleanup.cleanup_type =
				PVR_LAGUNA_CLEANUP_FWCOMMONCONTEXT;
			out->data.cleanup.resource_fw_addr =
				in->cmd_data.cleanup_data.cleanup_data.context_fw_addr;
			return 0;
		case ROGUE_FWIF_CLEANUP_HWRTDATA:
			out->data.cleanup.cleanup_type = PVR_LAGUNA_CLEANUP_HWRTDATA;
			out->data.cleanup.resource_fw_addr =
				in->cmd_data.cleanup_data.cleanup_data.hwrt_data_fw_addr;
			return 0;
		case ROGUE_FWIF_CLEANUP_FREELIST:
			out->data.cleanup.cleanup_type = PVR_LAGUNA_CLEANUP_FREELIST;
			out->data.cleanup.resource_fw_addr =
				in->cmd_data.cleanup_data.cleanup_data.freelist_fw_addr;
			return 0;
		default:
			return -EINVAL;
		}

	case ROGUE_FWIF_KCCB_CMD_HEALTH_CHECK:
		out->cmd_type = PVR_LAGUNA_KCCB_CMD_HEALTH_CHECK;
		return 0;

	case ROGUE_FWIF_KCCB_CMD_POW:
		out->cmd_type = PVR_LAGUNA_KCCB_CMD_POW;
		out->data.pow.pow_type = in->cmd_data.pow_data.pow_type;
		switch (in->cmd_data.pow_data.pow_type) {
		case ROGUE_FWIF_POW_OFF_REQ:
			out->data.pow.arg0 =
				in->cmd_data.pow_data.power_req_data.forced ? 1U : 0U;
			return 0;
		case ROGUE_FWIF_POW_FORCED_IDLE_REQ:
			out->data.pow.arg0 =
				in->cmd_data.pow_data.power_req_data.pow_request_type;
			return 0;
		case ROGUE_FWIF_POW_NUM_UNITS_CHANGE:
			out->data.pow.arg0 =
				in->cmd_data.pow_data.power_req_data.num_of_dusts;
			return 0;
		default:
			return -EINVAL;
		}

	default:
		return -EOPNOTSUPP;
	}
}

void pvr_laguna_kccb_send_cmd_reserved_powered(struct pvr_device *pvr_dev,
					       struct rogue_fwif_kccb_cmd *cmd,
					       u32 *kccb_slot)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct pvr_laguna_fwif_ccb_ctl *ctrl;
	struct pvr_laguna_fwif_kccb_cmd fw_cmd;
	u32 old_woff, new_woff, rd_offset;
	int err;

	WARN_ON(pvr_dev->lost);

	mutex_lock(&pvr_dev->kccb.ccb.lock);

	if (WARN_ON(!pvr_dev->kccb.reserved_count))
		goto out_unlock;

	if (!laguna || READ_ONCE(laguna->fw_wedged) ||
	    !laguna->kccb_ctl || !laguna->kccb || !laguna->kccb_rtn ||
	    !laguna->kccb_cmd_size) {
		pvr_dev->kccb.reserved_count--;
		goto out_unlock;
	}

	ctrl = laguna->kccb_ctl;
	old_woff = READ_ONCE(ctrl->write_offset);
	rd_offset = READ_ONCE(ctrl->read_offset);
	if (old_woff >= PVR_LAGUNA_KCCB_NUMCMDS ||
	    rd_offset >= PVR_LAGUNA_KCCB_NUMCMDS) {
		drm_err_once(from_pvr_device(pvr_dev),
			     "Corrupt Laguna KCCB indices on send (rd=%u, wr=%u)\n",
			     rd_offset, old_woff);
		if (kccb_slot)
			*kccb_slot = 0;
		pvr_dev->kccb.reserved_count--;
		goto out_unlock;
	}

	new_woff = (old_woff + 1U) & (PVR_LAGUNA_KCCB_NUMCMDS - 1U);

	if (WARN_ON(rd_offset == new_woff)) {
		pvr_dev->kccb.reserved_count--;
		goto out_unlock;
	}

	err = pvr_laguna_translate_kccb_cmd(cmd, &fw_cmd);
	if (err) {
		drm_warn_once(from_pvr_device(pvr_dev),
			      "Unsupported Laguna KCCB cmd_type=%#x (err=%d)\n",
			      cmd->cmd_type, err);
		if (kccb_slot) {
			*kccb_slot = old_woff;
			WRITE_ONCE(laguna->kccb_rtn[old_woff],
				   PVR_LAGUNA_KCCB_RTN_CMD_EXECUTED);
		}
		pvr_dev->kccb.reserved_count--;
		goto out_unlock;
	}

	WRITE_ONCE(laguna->kccb_rtn[old_woff],
		   PVR_LAGUNA_KCCB_RTN_NO_RESPONSE);
	if (kccb_slot)
		*kccb_slot = old_woff;
	memcpy(laguna->kccb + (size_t)old_woff * laguna->kccb_cmd_size,
	       &fw_cmd, min_t(size_t, sizeof(fw_cmd), laguna->kccb_cmd_size));
	/* Ensure command payload and return slot reset reach DRAM before woff. */
	wmb();
	WRITE_ONCE(ctrl->write_offset, new_woff);
	/* Publish updated write_offset before kicking MTS_SCHEDULE. */
	wmb();
	pvr_dev->kccb.reserved_count--;

	pvr_fw_mts_schedule(pvr_dev,
			    PVR_FWIF_DM_GP & ~ROGUE_CR_MTS_SCHEDULE_DM_CLRMSK);

out_unlock:
	mutex_unlock(&pvr_dev->kccb.ccb.lock);
}

struct pvr_laguna_ctx_put_work {
	struct work_struct work;
	struct pvr_context *ctx;
};

static void pvr_laguna_ctx_put_worker(struct work_struct *work)
{
	struct pvr_laguna_ctx_put_work *item =
		container_of(work, struct pvr_laguna_ctx_put_work, work);

	pvr_context_put(item->ctx);
	kfree(item);
}

static void pvr_laguna_put_ctx_from_irq(struct pvr_device *pvr_dev,
					struct pvr_context *ctx)
{
	struct pvr_laguna_ctx_put_work *item;

	/*
	 * Fast path: if userspace still holds a reference, drop ours inline
	 * without risking pvr_context_release() KCCB waits inside IRQ thread.
	 */
	if (refcount_dec_not_one(&ctx->ref_count.refcount))
		return;

	if (pvr_dev->sched_wq) {
		item = kzalloc_obj(*item, GFP_ATOMIC);
		if (item) {
			INIT_WORK(&item->work, pvr_laguna_ctx_put_worker);
			item->ctx = ctx;
			queue_work(pvr_dev->sched_wq, &item->work);
			return;
		}
	}

	pvr_context_put(ctx);
}

static bool pvr_laguna_reset_reason_is_guilty(u32 reason)
{
	switch (reason) {
	case ROGUE_CONTEXT_RESET_REASON_GUILTY_LOCKUP:
	case ROGUE_CONTEXT_RESET_REASON_GUILTY_OVERRUNING:
	case ROGUE_CONTEXT_RESET_REASON_WGP_CHECKSUM:
	case ROGUE_CONTEXT_RESET_REASON_TRP_CHECKSUM:
	case ROGUE_CONTEXT_RESET_REASON_GPU_ECC_HWR:
	case ROGUE_CONTEXT_RESET_REASON_FW_ECC_ERR:
	case ROGUE_CONTEXT_RESET_REASON_FW_WATCHDOG:
	case ROGUE_CONTEXT_RESET_REASON_FW_PAGEFAULT:
	case ROGUE_CONTEXT_RESET_REASON_FW_EXEC_ERR:
	case ROGUE_CONTEXT_RESET_REASON_HOST_WDG_FW_ERR:
		return true;
	default:
		return false;
	}
}

static void
pvr_laguna_handle_context_reset(struct pvr_device *pvr_dev,
				const struct pvr_laguna_fwif_fwccb_ctx_reset *data)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct pvr_context *ctx;

	drm_err(from_pvr_device(pvr_dev),
		"Laguna FW context reset (ctx=%u, dm=%u, reason=%u, job_ref=%u, pc=%#llx, mmu=%#llx/%#llx, cdm_cs=%#llx)\n",
		data->server_common_context_id, data->dm, data->reset_reason,
		data->reset_job_ref, data->pc_address, data->mmu_status[0],
		data->mmu_status[1],
		laguna ? READ_ONCE(laguna->last_cdm_cs_base) : 0ULL);

	pvr_laguna_log_mmu_fault(pvr_dev, "ctx-reset",
				 data->mmu_status[0], data->mmu_status[1]);

	ctx = pvr_context_lookup_id(pvr_dev, data->server_common_context_id);
	if (ctx) {
		/*
		 * Fence off guilty reset contexts immediately so a back-to-back
		 * submit on the same context fails cleanly with -EIO instead of
		 * re-kicking a reset FW context into hardware (gnoc_error).
		 */
		if (pvr_laguna_reset_reason_is_guilty(data->reset_reason))
			atomic_set(&ctx->faulty, 1);

		if (data->mmu_status[0] & VOLCANIC_CR_MMU_FAULT_STATUS1_FAULT_EN) {
			u64 fault_va = data->mmu_status[0] &
				       VOLCANIC_CR_MMU_FAULT_STATUS1_ADDRESS_MASK;

			pvr_vm_dump_va(ctx->vm_ctx, fault_va, "ctx-reset");
		}

		pvr_laguna_put_ctx_from_irq(pvr_dev, ctx);
	}

	pvr_laguna_dump_fw_state(pvr_dev, "ctx-reset");
}

void pvr_laguna_fwccb_process(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct pvr_laguna_fwif_ccb_ctl *ctrl;

	if (!laguna || !laguna->fwccb_ctl || !laguna->fwccb ||
	    !laguna->fwccb_cmd_size)
		return;

	ctrl = laguna->fwccb_ctl;
	mutex_lock(&pvr_dev->fwccb.lock);

	for (u32 processed = 0; processed < PVR_LAGUNA_FWCCB_NUMCMDS; processed++) {
		u32 rd_offset = READ_ONCE(ctrl->read_offset);
		u32 wr_offset = READ_ONCE(ctrl->write_offset);
		struct pvr_laguna_fwif_fwccb_cmd cmd;

		if (rd_offset == wr_offset)
			break;

		if (rd_offset >= PVR_LAGUNA_FWCCB_NUMCMDS ||
		    wr_offset >= PVR_LAGUNA_FWCCB_NUMCMDS) {
			drm_err_once(from_pvr_device(pvr_dev),
				     "Corrupt Laguna FWCCB indices (rd=%u, wr=%u)\n",
				     rd_offset, wr_offset);
			break;
		}

		memset(&cmd, 0, sizeof(cmd));
		memcpy(&cmd,
		       laguna->fwccb + (size_t)rd_offset * laguna->fwccb_cmd_size,
		       min_t(size_t, sizeof(cmd), laguna->fwccb_cmd_size));

		WRITE_ONCE(ctrl->read_offset,
			   (rd_offset + 1U) & (PVR_LAGUNA_FWCCB_NUMCMDS - 1U));
		wmb(); /* Publish updated FWCCB read offset to FW. */

		mutex_unlock(&pvr_dev->fwccb.lock);

		switch (cmd.cmd_type) {
		case PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_BACKING:
			drm_dbg(from_pvr_device(pvr_dev),
				"Laguna FWCCB ZSBUFFER_BACKING (id=%u)\n",
				cmd.data.zsbuf.zs_buffer_id);
			break;
		case PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_UNBACKING:
			drm_dbg(from_pvr_device(pvr_dev),
				"Laguna FWCCB ZSBUFFER_UNBACKING (id=%u)\n",
				cmd.data.zsbuf.zs_buffer_id);
			break;
		case PVR_LAGUNA_FWCCB_CMD_FREELIST_GROW: {
			struct rogue_fwif_fwccb_cmd_freelist_gs_data req = {
				.freelist_id = (u32)cmd.data.fl_grow.freelist_id,
			};

			drm_dbg(from_pvr_device(pvr_dev),
				"Laguna FWCCB FREELIST_GROW (id=%u)\n",
				req.freelist_id);
			pvr_free_list_process_grow_req(pvr_dev, &req);
			break;
		}
		case PVR_LAGUNA_FWCCB_CMD_FREELISTS_RECONSTRUCT: {
			struct rogue_fwif_fwccb_cmd_freelists_reconstruction_data req = { 0 };
			u32 count = min_t(u32,
					  cmd.data.fl_reconstruct.freelist_count,
					  min_t(u32,
						ARRAY_SIZE(cmd.data.fl_reconstruct.freelist_ids),
						ARRAY_SIZE(req.freelist_ids)));

			req.freelist_count = count;
			for (u32 i = 0; i < count; i++)
				req.freelist_ids[i] =
					(u32)(cmd.data.fl_reconstruct.freelist_ids[i] &
					      GENMASK_ULL(31, 0));

			drm_warn(from_pvr_device(pvr_dev),
				 "Laguna FWCCB FREELISTS_RECONSTRUCT (count=%u)\n",
				 req.freelist_count);
			pvr_free_list_process_reconstruct_req(pvr_dev, &req);
			break;
		}
		case PVR_LAGUNA_FWCCB_CMD_CONTEXT_RESET:
			pvr_laguna_handle_context_reset(pvr_dev,
							&cmd.data.ctx_reset);
			break;
		case PVR_LAGUNA_FWCCB_CMD_DEBUG_DUMP:
			drm_warn(from_pvr_device(pvr_dev),
				 "Laguna FWCCB DEBUG_DUMP requested\n");
			pvr_laguna_dump_fw_state(pvr_dev, "fw-debug-dump");
			break;
		case PVR_LAGUNA_FWCCB_CMD_UPDATE_STATS:
			break;
		case PVR_LAGUNA_FWCCB_CMD_CORECLK_RATE_CHANGE:
			drm_dbg(from_pvr_device(pvr_dev),
				"Laguna FWCCB CORECLK_RATE_CHANGE (rate=%u)\n",
				cmd.data.coreclk.core_clk_rate);
			break;
		case PVR_LAGUNA_FWCCB_CMD_REQUEST_GPU_RESTART:
			drm_warn(from_pvr_device(pvr_dev),
				 "Laguna FW requested GPU restart\n");
			pvr_laguna_dump_fw_state(pvr_dev, "gpu-restart");
			pvr_laguna_schedule_restart(pvr_dev);
			break;
		case PVR_LAGUNA_FWCCB_CMD_FW_PAGEFAULT:
			drm_err(from_pvr_device(pvr_dev),
				"Laguna FW pagefault at %#llx\n",
				cmd.data.fw_pf.fw_fault_addr);
			pvr_laguna_dump_fw_state(pvr_dev, "fw-pagefault");
			break;
		default:
			drm_warn(from_pvr_device(pvr_dev),
				 "Laguna FWCCB unknown command (type=%#x, flags=%#x)\n",
				 cmd.cmd_type, cmd.fwccb_flags);
			break;
		}

		mutex_lock(&pvr_dev->fwccb.lock);
	}

	mutex_unlock(&pvr_dev->fwccb.lock);
}

void pvr_laguna_record_job_completed(struct pvr_device *pvr_dev, u32 job_type,
				     u32 seqno, u32 ufo_val)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u64 done;

	if (!laguna)
		return;

	done = (u64)atomic64_inc_return(&laguna->jobs_completed);
	WRITE_ONCE(laguna->last_completed_type, job_type);
	WRITE_ONCE(laguna->last_completed_seqno, seqno);
	drm_info_once(from_pvr_device(pvr_dev),
		      "Laguna FW job completion observed (type=%u, seqno=%u, ufo=%u, completed=%llu)\n",
		      job_type, seqno, ufo_val, done);
}

static u32 pvr_laguna_dm_from_job_type(enum drm_pvr_job_type type)
{
	switch (type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return PVR_LAGUNA_DM_GEOM;
	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return PVR_LAGUNA_DM_3D;
	case DRM_PVR_JOB_TYPE_COMPUTE:
		return PVR_LAGUNA_DM_CDM;
	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		return PVR_LAGUNA_DM_3D;
	}

	return PVR_LAGUNA_DM_GP;
}

void pvr_laguna_init_fw_common_context(struct pvr_queue *queue, void *fw_ctx_map)
{
	struct pvr_context *ctx = queue->ctx;
	struct pvr_device *pvr_dev = ctx->pvr_dev;
	struct pvr_fw_object *fw_mem_ctx_obj = pvr_vm_get_fw_mem_context(ctx->vm_ctx);
	struct pvr_cccb *cccb = &queue->cccb;
	u32 dm = pvr_laguna_dm_from_job_type(queue->type);
	u32 uid = from_kuid_munged(current_user_ns(), current_uid());
	u32 pid = task_tgid_nr(current);

	if (pvr_laguna_use_abi_v29(pvr_dev)) {
		struct pvr_laguna_fwif_fwcommoncontext_v29 *cctx_v29 =
			fw_ctx_map + queue->ctx_offset;

		cctx_v29->cccb_ctl_fw_addr = cccb->ctrl_fw_addr;
		cctx_v29->cccb_fw_addr = cccb->cccb_fw_addr;
		cctx_v29->ccb_meta_dma_addr.dev_addr =
			pvr_fw_obj_get_gpu_addr(cccb->cccb_obj);
		cctx_v29->priority = ctx->priority;
		cctx_v29->priority_seq_num = 0;
		cctx_v29->compat_flags = PVR_LAGUNA_CTX_COMPAT_HAS_DEFER_COUNT;
		cctx_v29->max_deadline_ms = PVR_LAGUNA_CTX_MAX_DEADLINE_MS;
		cctx_v29->server_common_context_id = ctx->ctx_id;
		cctx_v29->pid = pid;
		cctx_v29->uid = uid;
		strscpy(cctx_v29->proc_name, current->comm,
			sizeof(cctx_v29->proc_name));
		cctx_v29->dm = dm;

		pvr_fw_object_get_fw_addr(fw_mem_ctx_obj,
					  &cctx_v29->fw_mem_context_fw_addr);
		pvr_fw_object_get_fw_addr(queue->reg_state_obj,
					  &cctx_v29->context_state_fw_addr);
		return;
	}

	{
		struct pvr_laguna_fwif_fwcommoncontext *cctx_fw =
			fw_ctx_map + queue->ctx_offset;

		cctx_fw->cccb_ctl_fw_addr = cccb->ctrl_fw_addr;
		cctx_fw->cccb_fw_addr = cccb->cccb_fw_addr;
		cctx_fw->ccb_meta_dma_addr.dev_addr =
			pvr_fw_obj_get_gpu_addr(cccb->cccb_obj);
		cctx_fw->ccb_meta_dma_addr.fw_addr = cccb->cccb_fw_addr;
		cctx_fw->priority = ctx->priority;
		cctx_fw->priority_seq_num = 0;
		cctx_fw->compat_flags = PVR_LAGUNA_CTX_COMPAT_HAS_DEFER_COUNT;
		cctx_fw->max_deadline_ms = PVR_LAGUNA_CTX_MAX_DEADLINE_MS;
		cctx_fw->server_common_context_id = ctx->ctx_id;
		cctx_fw->pid = pid;
		cctx_fw->uid = uid;
		strscpy(cctx_fw->proc_name, current->comm,
			sizeof(cctx_fw->proc_name));
		cctx_fw->dm = dm;

		pvr_fw_object_get_fw_addr(fw_mem_ctx_obj,
					  &cctx_fw->fw_mem_context_fw_addr);
		pvr_fw_object_get_fw_addr(queue->reg_state_obj,
					  &cctx_fw->context_state_fw_addr);
	}
}

void pvr_laguna_copy_cdm_cswitch_regs(const struct pvr_device *pvr_dev,
				      void *fw_ctx_map,
				      const struct rogue_fwif_cdm_registers_cswitch *src)
{
	struct pvr_laguna_fwif_cdm_regs_cswitch *dst;

	if (pvr_laguna_use_abi_v29(pvr_dev)) {
		struct pvr_laguna_fwif_fwcomputecontext_v29 *fw_comp_v29 =
			fw_ctx_map;

		dst = &fw_comp_v29->cdm_context.dm_specific.comp.ctxswitch_regs;
	} else {
		struct pvr_laguna_fwif_fwcomputecontext *fw_comp = fw_ctx_map;

		dst = &fw_comp->cdm_context.dm_specific.comp.ctxswitch_regs;
	}

	dst->cdm_context_pds0 = src->cdmreg_cdm_context_pds0;
	dst->cdm_context_pds1 = src->cdmreg_cdm_context_pds1;
	dst->cdm_terminate_pds = src->cdmreg_cdm_terminate_pds;
	dst->cdm_terminate_pds1 = src->cdmreg_cdm_terminate_pds1;
	dst->cdm_resume_pds0 = src->cdmreg_cdm_resume_pds0;
	dst->cdm_context_pds0_b = src->cdmreg_cdm_context_pds0_b;
	dst->cdm_resume_pds0_b = src->cdmreg_cdm_resume_pds0_b;
}

void pvr_laguna_copy_geom_cswitch_regs(const struct pvr_device *pvr_dev,
				       void *fw_ctx_map,
				       const struct rogue_fwif_geom_registers_caswitch *src)
{
	struct pvr_laguna_fwif_fwrendercontext *fw_ren;
	struct pvr_laguna_fwif_geom_regs_cswitch *dst;

	if (pvr_laguna_use_abi_v29(pvr_dev)) {
		struct pvr_laguna_fwif_fwrendercontext_v29 *fw_ren_v29 =
			fw_ctx_map;
		struct pvr_volcanic_geom_cswitch_data *volc_dst =
			(struct pvr_volcanic_geom_cswitch_data *)
			fw_ren_v29->geom_context.dm_specific.raw;
		u64 ipp_state_va = src->geom_reg_vdm_context_state_resume_addr;

		memset(volc_dst, 0, sizeof(*volc_dst));
		volc_dst->dce_context_state_base_addr =
			src->geom_reg_vdm_context_state_base_addr & ~0x1fULL;
		volc_dst->ta_context_state_base_addr =
			src->geom_reg_ta_context_state_base_addr & ~0xfULL;
		memcpy(fw_ren_v29->frag_context.dm_specific.raw +
		       PVR_VOLCANIC_FRAG_CTX_IPP_STATE_OFF,
		       &ipp_state_va, sizeof(ipp_state_va));

		for (u32 i = 0; i < ARRAY_SIZE(volc_dst->rt_state); i++) {
			struct pvr_volcanic_geom_cswitch_rt_state *rt =
				&volc_dst->rt_state[i];

			rt->store_task0[0] =
				src->geom_state[i].geom_reg_vdm_context_store_task0;
			rt->store_task0[1] =
				src->geom_state[i].geom_reg_vdm_context_store_task1;
			rt->store_task0[2] =
				src->geom_state[i].geom_reg_vdm_context_store_task2;
			rt->resume_task0[0] =
				src->geom_state[i].geom_reg_vdm_context_resume_task0;
			rt->resume_task0[1] =
				src->geom_state[i].geom_reg_vdm_context_resume_task1;
			rt->resume_task0[2] =
				src->geom_state[i].geom_reg_vdm_context_resume_task2;

			if (rt->store_task0[0] &
			    PVR_VOLCANIC_DCE_SHADER_STAGE_AUX_FLAG)
				memcpy(rt->store_task1, rt->store_task0,
				       sizeof(rt->store_task1));
			if (rt->resume_task0[0] &
			    PVR_VOLCANIC_DCE_SHADER_STAGE_AUX_FLAG)
				memcpy(rt->resume_task1, rt->resume_task0,
				       sizeof(rt->resume_task1));
		}
		return;
	}

	fw_ren = fw_ctx_map;
	dst = &fw_ren->geom_context.dm_specific.geom.ctxswitch_regs;

	dst->vdm_context_state_base_addr = src->geom_reg_vdm_context_state_base_addr;
	dst->vdm_context_state_resume_addr = src->geom_reg_vdm_context_state_resume_addr;
	dst->ta_context_state_base_addr = src->geom_reg_ta_context_state_base_addr;
	for (u32 i = 0; i < ARRAY_SIZE(dst->geom_state); i++) {
		dst->geom_state[i].vdm_context_store_task0 =
			src->geom_state[i].geom_reg_vdm_context_store_task0;
		dst->geom_state[i].vdm_context_store_task1 =
			src->geom_state[i].geom_reg_vdm_context_store_task1;
		dst->geom_state[i].vdm_context_store_task2 =
			src->geom_state[i].geom_reg_vdm_context_store_task2;
		dst->geom_state[i].vdm_context_resume_task0 =
			src->geom_state[i].geom_reg_vdm_context_resume_task0;
		dst->geom_state[i].vdm_context_resume_task1 =
			src->geom_state[i].geom_reg_vdm_context_resume_task1;
		dst->geom_state[i].vdm_context_resume_task2 =
			src->geom_state[i].geom_reg_vdm_context_resume_task2;
		dst->geom_state[i].vdm_context_store_task3 =
			src->geom_state[i].geom_reg_vdm_context_store_task3;
		dst->geom_state[i].vdm_context_store_task4 =
			src->geom_state[i].geom_reg_vdm_context_store_task4;
		dst->geom_state[i].vdm_context_resume_task3 =
			src->geom_state[i].geom_reg_vdm_context_resume_task3;
		dst->geom_state[i].vdm_context_resume_task4 =
			src->geom_state[i].geom_reg_vdm_context_resume_task4;
	}
}

int pvr_laguna_frag_ctx_state_size(struct pvr_device *pvr_dev)
{
	u32 num_spus;
	u32 num_pbes_per_spu;
	u32 total_pbes;
	int err;

	err = PVR_FEATURE_VALUE(pvr_dev, num_spus, &num_spus);
	if (err)
		return err;

	/*
	 * Stock-D1 _Create3DContext sizes Fw3DContextState as
	 * 16 + (num_spus * num_pbes_per_spu) * 16, where DXT/CXTP-48-1536 has
	 * 2 PBEs per SPU (total capped at 24).
	 */
	num_pbes_per_spu = 2U;
	total_pbes = num_spus * num_pbes_per_spu;
	if (!total_pbes || total_pbes > PVR_LAGUNA_3D_CTX_STATE_MAX_PBES)
		return -EINVAL;

	return PVR_LAGUNA_3D_CTX_STATE_HDR_SIZE +
	       total_pbes * PVR_LAGUNA_3D_CTX_STATE_ENTRY_SIZE;
}

static int pvr_laguna_translate_cmd_geom_v29(struct pvr_job *job)
{
	const struct rogue_fwif_cmd_geom *src = job->cmd;
	struct pvr_hwrt_dataset *hwrt = job->hwrt->hwrt_dataset;
	struct pvr_volcanic_fwif_cmd_ta *dst;
	u64 multisample_ctl;
	u32 ta_flags = 0;

	if (job->pvr_dev->gpu_id.b != PVR_VOLCANIC_CMD_3D_70_BVNC_B) {
		drm_warn_once(from_pvr_device(job->pvr_dev),
			      "Laguna abi=0x29 GEOM CMDTA unsupported for BVNC %u.x\n",
			      job->pvr_dev->gpu_id.b);
		return -EOPNOTSUPP;
	}

	if (!hwrt)
		return -EINVAL;

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->cmd_shared = src->cmd_shared;
	dst->rgn_header_dev_addr = job->hwrt->data.rgn_header_dev_addr;
	dst->dce_resident_desc0 = src->regs.vdm_ctrl_stream_base;
	dst->dce_resident_desc1 = PVR_VOLCANIC_CMDTA_DCE_DESC1_DEFAULT;
	if (hwrt->max_rts > 1U) {
		u32 rgn_pages;

		if (hwrt->common.rgn_header_size >
		    (U32_MAX - (ROGUE_PM_PAGE_SIZE - 1U)) / 64U) {
			kfree(dst);
			return -EINVAL;
		}
		dst->vheap_table_dev_addr =
			job->hwrt->data.vheap_table_dev_addr;
		dst->rtc_dev_addr = job->hwrt->data.rtc_dev_addr;
		rgn_pages = DIV_ROUND_UP((u64)hwrt->common.rgn_header_size * 64ULL,
					 ROGUE_PM_PAGE_SIZE);
		dst->te_rgn_tpc_stride =
			(rgn_pages << 16) | (hwrt->common.tpc_stride & 0xffffU);
	}
	dst->tpu_border_colour_table = src->regs.tpu_border_colour_table;
	if (src->regs.tpu_border_colour_table)
		dst->tpu_yuv_csc = src->regs.tpu_border_colour_table +
				   PVR_VOLCANIC_YUV_CSC_BORDER_OFFSET;
	multisample_ctl = hwrt->common.multi_sample_ctl;
	dst->ppp_multisample_ctl = multisample_ctl ?
				   multisample_ctl :
				   PVR_VOLCANIC_DEFAULT_MULTISAMPLE_CTL;
	dst->dce_ctrl = 1U;
	dst->ta_ctrl_flags = PVR_VOLCANIC_CMDTA_CTRL_FLAGS_DEFAULT;
	dst->render_target_index_0 = src->regs.view_idx;
	dst->render_target_index_1 = src->regs.view_idx;
	dst->screen_pixel_max = hwrt->common.screen_pixel_max;
	dst->te_aa = hwrt->common.teaa;

	if (src->flags & ROGUE_GEOM_FLAGS_FIRSTKICK)
		ta_flags |= PVR_VOLCANIC_TAFLAG_FIRSTKICK;
	if (src->flags & ROGUE_GEOM_FLAGS_LASTKICK)
		ta_flags |= PVR_VOLCANIC_TAFLAG_LASTKICK;
	dst->flags = ta_flags;
	if ((ta_flags & (PVR_VOLCANIC_TAFLAG_FIRSTKICK |
			 PVR_VOLCANIC_TAFLAG_LASTKICK)) ==
	    (PVR_VOLCANIC_TAFLAG_FIRSTKICK | PVR_VOLCANIC_TAFLAG_LASTKICK))
		dst->first_and_last_kick = 1U;

	dst->pr_fence_ufo_fw_addr = src->partial_render_geom_frag_fence.addr;
	dst->pr_fence_value = src->partial_render_geom_frag_fence.value;

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

static u32 pvr_volcanic_frag_flags(u32 rogue_flags)
{
	u32 flags = 0;

	if (rogue_flags & ROGUE_FRAG_FLAGS_GET_VIS_RESULTS)
		flags |= PVR_VOLCANIC_3DFLAG_GETVISRESULTS;
	if (rogue_flags & ROGUE_FRAG_FLAGS_DEPTHBUFFER)
		flags |= PVR_VOLCANIC_3DFLAG_DEPTHBUFFER;
	if (rogue_flags & ROGUE_FRAG_FLAGS_STENCILBUFFER)
		flags |= PVR_VOLCANIC_3DFLAG_STENCILBUFFER;
	if (rogue_flags & ROGUE_FRAG_FLAGS_DISABLE_PIXELMERGE)
		flags |= PVR_VOLCANIC_3DFLAG_DISABLE_PIXELMERGE;
	if (rogue_flags & ROGUE_FRAG_FLAGS_SCRATCHBUFFER)
		flags |= PVR_VOLCANIC_3DFLAG_SCRATCHBUFFER;
	if (rogue_flags & ROGUE_FRAG_FLAGS_PREVENT_CDM_OVERLAP)
		flags |= PVR_VOLCANIC_3DFLAG_PREVENT_CDM_OVERLAP;

	return flags;
}

static int pvr_laguna_translate_cmd_frag_v29(struct pvr_job *job)
{
	const struct rogue_fwif_cmd_frag *src = job->cmd;
	struct pvr_hwrt_dataset *hwrt = job->hwrt->hwrt_dataset;
	struct pvr_volcanic_fwif_cmd_3d_70 *dst;
	u64 multisample_ctl;

	if (job->pvr_dev->gpu_id.b != PVR_VOLCANIC_CMD_3D_70_BVNC_B) {
		drm_warn_once(from_pvr_device(job->pvr_dev),
			      "Laguna abi=0x29 FRAG CMD3D unsupported for BVNC %u.x\n",
			      job->pvr_dev->gpu_id.b);
		return -EOPNOTSUPP;
	}

	if (!hwrt)
		return -EINVAL;

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->cmd_shared = src->cmd_shared;
	dst->usc_pixel_output_ctrl = src->regs.usc_pixel_output_ctrl;
	memcpy(dst->usc_clear_register, src->regs.usc_clear_register,
	       sizeof(dst->usc_clear_register));
	dst->isp_bgobjdepth = src->regs.isp_bgobjdepth;
	dst->isp_bgobjvals = src->regs.isp_bgobjvals;
	dst->isp_msaa_mode = src->regs.isp_aa ?
			     (src->regs.isp_aa & 0x3U) :
			     min_t(u32, ilog2(max(hwrt->samples, 1U)), 3U);
	/* BIT(0) must remain clear on Volcanic 3D ISP_CTL base; keep BIT(1). */
	dst->isp_xtp_pipe_enable = PVR_VOLCANIC_3D_ISP_CTL_BASE_MASK |
				   (src->regs.isp_xtp_pipe_enable & 2U);
	dst->isp_ctl = src->regs.isp_ctl;
	dst->event_pixel_pds_data = src->regs.event_pixel_pds_data;
	dst->render_target_index = src->regs.view_idx;
	dst->isp_zlsctl = (u32)src->regs.isp_zlsctl;
	dst->isp_oclqry_stride = src->regs.isp_oclqry_stride;
	dst->isp_screen = hwrt->common.screen_pixel_max;
	if (hwrt->max_rts > 1U) {
		if (hwrt->common.rgn_header_size >
		    (U32_MAX - (ROGUE_PM_PAGE_SIZE - 1U)) / 64U) {
			kfree(dst);
			return -EINVAL;
		}
		dst->isp_rgn_stride =
			ALIGN((u64)hwrt->common.rgn_header_size * 64ULL,
			      ROGUE_PM_PAGE_SIZE);
	}
	dst->isp_merge_lower_x = hwrt->common.isp_merge_lower_x;
	dst->isp_merge_lower_y = hwrt->common.isp_merge_lower_y;
	dst->isp_merge_upper_x = hwrt->common.isp_merge_upper_x;
	dst->isp_merge_upper_y = hwrt->common.isp_merge_upper_y;
	dst->isp_merge_scale_x = hwrt->common.isp_merge_scale_x;
	dst->isp_merge_scale_y = hwrt->common.isp_merge_scale_y;
	dst->pm_region_slot_base = job->hwrt->data.rgn_header_dev_addr;
	dst->isp_scissor_base = src->regs.isp_scissor_base;
	dst->isp_dbias_base = src->regs.isp_dbias_base;
	dst->isp_oclqry_base = src->regs.isp_oclqry_base;
	dst->isp_zload_base = src->regs.isp_zload_store_base;
	dst->isp_zstore_base = src->regs.isp_zload_store_base;
	dst->isp_sload_base = src->regs.isp_stencil_load_store_base;
	dst->isp_sstore_base = src->regs.isp_stencil_load_store_base;
	dst->zls_ext[0] = 0ULL;
	memcpy(&dst->zls_ext[1], job->zls_words, sizeof(job->zls_words));
	memcpy(dst->pbe_word, src->regs.pbe_word, sizeof(dst->pbe_word));
	dst->tpu_border_colour_table = src->regs.tpu_border_colour_table;
	if (src->regs.tpu_border_colour_table)
		dst->tpu_yuv_csc = src->regs.tpu_border_colour_table +
				   PVR_VOLCANIC_YUV_CSC_BORDER_OFFSET;
	memcpy(dst->pds_bgnd, src->regs.pds_bgnd, sizeof(dst->pds_bgnd));
	memcpy(dst->pds_pr_bgnd, src->regs.pds_pr_bgnd,
	       sizeof(dst->pds_pr_bgnd));
	multisample_ctl = hwrt->common.multi_sample_ctl;
	dst->isp_multisample_ctl = multisample_ctl ?
				   multisample_ctl :
				   PVR_VOLCANIC_DEFAULT_MULTISAMPLE_CTL;
	dst->flags = pvr_volcanic_frag_flags(src->flags);
	dst->zls_z_stride = src->zls_stride;
	dst->zls_s_stride = src->sls_stride;

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

int pvr_laguna_translate_cmd_geom(struct pvr_job *job)
{
	struct pvr_laguna_data *laguna = job->pvr_dev->laguna;
	const struct rogue_fwif_cmd_geom *src = job->cmd;
	struct pvr_laguna_fwif_cmd_geom *dst;
	u32 flags;

	if (!laguna || !src || !job->hwrt || !job->hwrt->fw_obj ||
	    job->cmd_len < sizeof(*src))
		return -EINVAL;

	if (pvr_laguna_use_abi_v29(job->pvr_dev))
		return pvr_laguna_translate_cmd_geom_v29(job);

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->cmd_shared = src->cmd_shared;
	dst->regs.vdm_ctrl_stream_base = src->regs.vdm_ctrl_stream_base;
	dst->regs.tpu_border_colour_table = src->regs.tpu_border_colour_table;
	dst->regs.vdm_draw_indirect0 = src->regs.vdm_draw_indirect0;
	dst->regs.vdm_draw_indirect1 = src->regs.vdm_draw_indirect1;
	dst->regs.ppp_ctrl = src->regs.ppp_ctrl;
	dst->regs.te_psg = src->regs.te_psg;
	dst->regs.tpu = src->regs.tpu;
	dst->regs.vdm_context_resume_task0_size =
		src->regs.vdm_context_resume_task0_size;
	dst->regs.vdm_context_resume_task3_size =
		src->regs.vdm_context_resume_task3_size;
	dst->regs.view_idx = src->regs.view_idx;
	dst->regs.pds_coeff_free_prog = src->regs.pds_coeff_free_prog;

	flags = src->flags;
	if (!PVR_HAS_FEATURE(job->pvr_dev, gpu_multicore_support))
		flags &= ~ROGUE_GEOM_FLAGS_SINGLE_CORE;
	dst->flags = flags;
	dst->partial_render_geom_frag_fence = src->partial_render_geom_frag_fence;
	dst->te_psgregion_addr = src->dummy_rgnhdr_init_geom_regs.te_psgregion_addr;
	dst->brn61484_66333_live_rt = src->brn61484_66333_live_rt;

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

void pvr_laguna_set_geom_pr_fence(struct pvr_job *job, u32 ufo_fw_addr, u32 seqno)
{
	if (pvr_laguna_use_abi_v29(job->pvr_dev)) {
		struct pvr_volcanic_fwif_cmd_ta *cmd = job->cmd;

		if (WARN_ON(!cmd || job->cmd_len != sizeof(*cmd)))
			return;

		cmd->pr_fence_ufo_fw_addr = ufo_fw_addr;
		cmd->pr_fence_value = seqno;
		/*
		 * Paired FRAG carries scissor/dbias bases in drm_pvr UAPI; copy
		 * them into CMDTA now that job->paired_job is linked.
		 */
		if (job->paired_job && job->paired_job->cmd &&
		    job->paired_job->cmd_len ==
		    sizeof(struct pvr_volcanic_fwif_cmd_3d_70)) {
			const struct pvr_volcanic_fwif_cmd_3d_70 *frag =
				job->paired_job->cmd;

			cmd->ppp_scissor_base = frag->isp_scissor_base;
			cmd->ppp_dbias_base = frag->isp_dbias_base;
		}
		return;
	}

	{
		struct pvr_laguna_fwif_cmd_geom *cmd = job->cmd;

		if (WARN_ON(!cmd || job->cmd_len < sizeof(*cmd)))
			return;

		cmd->partial_render_geom_frag_fence.addr = ufo_fw_addr;
		cmd->partial_render_geom_frag_fence.value = seqno;
	}
}

int pvr_laguna_translate_cmd_frag(struct pvr_job *job)
{
	struct pvr_laguna_data *laguna = job->pvr_dev->laguna;
	const struct rogue_fwif_cmd_frag *src = job->cmd;
	struct pvr_laguna_fwif_cmd_frag *dst;
	u32 flags;

	if (!laguna || !src || !job->hwrt || !job->hwrt->fw_obj ||
	    job->cmd_len < sizeof(*src))
		return -EINVAL;

	if (pvr_laguna_use_abi_v29(job->pvr_dev))
		return pvr_laguna_translate_cmd_frag_v29(job);

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->cmd_shared = src->cmd_shared;
	dst->regs.usc_pixel_output_ctrl = src->regs.usc_pixel_output_ctrl;
	memcpy(dst->regs.usc_clear_register, src->regs.usc_clear_register,
	       sizeof(dst->regs.usc_clear_register));
	dst->regs.isp_bgobjdepth = src->regs.isp_bgobjdepth;
	dst->regs.isp_bgobjvals = src->regs.isp_bgobjvals;
	dst->regs.isp_aa = src->regs.isp_aa;
	dst->regs.isp_xtp_pipe_enable = src->regs.isp_xtp_pipe_enable;
	dst->regs.isp_ctl = src->regs.isp_ctl;
	dst->regs.tpu = src->regs.tpu;
	dst->regs.event_pixel_pds_info = src->regs.event_pixel_pds_info;
	dst->regs.pixel_phantom = src->regs.pixel_phantom;
	dst->regs.view_idx = src->regs.view_idx;
	dst->regs.event_pixel_pds_data = src->regs.event_pixel_pds_data;
	dst->regs.brn65101_event_pixel_pds_data =
		src->regs.brn65101_event_pixel_pds_data;
	dst->regs.isp_oclqry_stride = src->regs.isp_oclqry_stride;
	dst->regs.isp_zls_pixels = src->regs.isp_zls_pixels;
	dst->regs.rgx_cr_blackpearl_fix = src->regs.rgx_cr_blackpearl_fix;
	dst->regs.isp_scissor_base = src->regs.isp_scissor_base;
	dst->regs.isp_dbias_base = src->regs.isp_dbias_base;
	dst->regs.isp_oclqry_base = src->regs.isp_oclqry_base;
	dst->regs.isp_zlsctl = src->regs.isp_zlsctl;
	dst->regs.isp_zload_store_base = src->regs.isp_zload_store_base;
	dst->regs.isp_stencil_load_store_base = src->regs.isp_stencil_load_store_base;
	dst->regs.fb_cdc_zls = src->regs.fb_cdc_zls;
	memcpy(dst->regs.pbe_word, src->regs.pbe_word,
	       sizeof(dst->regs.pbe_word));
	dst->regs.tpu_border_colour_table = src->regs.tpu_border_colour_table;
	memcpy(dst->regs.pds_bgnd, src->regs.pds_bgnd,
	       sizeof(dst->regs.pds_bgnd));
	memcpy(dst->regs.pds_bgnd_brn65101, src->regs.pds_bgnd_brn65101,
	       sizeof(dst->regs.pds_bgnd_brn65101));
	memcpy(dst->regs.pds_pr_bgnd, src->regs.pds_pr_bgnd,
	       sizeof(dst->regs.pds_pr_bgnd));
	dst->regs.isp_dummy_stencil_store_base =
		src->regs.isp_dummy_stencil_store_base;
	dst->regs.isp_dummy_depth_store_base =
		src->regs.isp_dummy_depth_store_base;
	dst->regs.rgnhdr_single_rt_size = src->regs.rgnhdr_single_rt_size;
	dst->regs.rgnhdr_scratch_offset = src->regs.rgnhdr_scratch_offset;

	flags = src->flags;
	if (!PVR_HAS_FEATURE(job->pvr_dev, gpu_multicore_support))
		flags &= ~ROGUE_FRAG_FLAGS_SINGLE_CORE;
	dst->flags = flags;
	dst->zls_stride = src->zls_stride;
	dst->sls_stride = src->sls_stride;

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

int pvr_laguna_translate_cmd_transfer(struct pvr_job *job)
{
	struct pvr_laguna_data *laguna = job->pvr_dev->laguna;
	const struct rogue_fwif_cmd_transfer *src = job->cmd;
	struct pvr_laguna_fwif_cmd_transfer *dst;
	u32 flags;

	if (!laguna || !src || job->cmd_len < sizeof(*src))
		return -EINVAL;

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->common = src->common;
	dst->regs.isp_bgobjvals = src->regs.isp_bgobjvals;
	dst->regs.usc_pixel_output_ctrl = src->regs.usc_pixel_output_ctrl;
	dst->regs.usc_clear_register[0] = src->regs.usc_clear_register0;
	dst->regs.usc_clear_register[1] = src->regs.usc_clear_register1;
	dst->regs.usc_clear_register[2] = src->regs.usc_clear_register2;
	dst->regs.usc_clear_register[3] = src->regs.usc_clear_register3;
	dst->regs.isp_mtile_size = src->regs.isp_mtile_size;
	dst->regs.isp_render_origin = src->regs.isp_render_origin;
	dst->regs.isp_ctl = src->regs.isp_ctl;
	dst->regs.isp_xtp_pipe_enable = src->regs.isp_xtp_pipe_enable;
	dst->regs.isp_aa = src->regs.isp_aa;
	dst->regs.event_pixel_pds_info = src->regs.event_pixel_pds_info;
	dst->regs.event_pixel_pds_code = src->regs.event_pixel_pds_code;
	dst->regs.event_pixel_pds_data = src->regs.event_pixel_pds_data;
	dst->regs.isp_render = src->regs.isp_render;
	dst->regs.isp_rgn = src->regs.isp_rgn;
	dst->regs.frag_screen = src->regs.frag_screen;
	dst->regs.pds_bgnd0_base = src->regs.pds_bgnd0_base;
	dst->regs.pds_bgnd1_base = src->regs.pds_bgnd1_base;
	dst->regs.pds_bgnd3_sizeinfo = src->regs.pds_bgnd3_sizeinfo;
	dst->regs.isp_mtile_base = src->regs.isp_mtile_base;
	memcpy(dst->regs.pbe_wordx_mrty, src->regs.pbe_wordx_mrty,
	       sizeof(dst->regs.pbe_wordx_mrty));

	flags = src->flags;
	if (!PVR_HAS_FEATURE(job->pvr_dev, gpu_multicore_support))
		flags &= ~ROGUE_TRANSFER_FLAGS_SINGLE_CORE;
	dst->flags = flags;

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

#define PVR_LAGUNA_DIRECT_CDM_MIN_LEN	36U
#define PVR_LAGUNA_DIRECT_CDM_MAX_LEN	48U

/*
 * Accept Mesa FreePVR's compact non-UMQ Volcanic compute stream
 * (hdr(8) + tpu_border(8) + cdm_ctrl_stream_base(8) + cdm_ctx_state_base(8) +
 * cdm_resume_pds1(4) + optional cdm_item(4) / compute_cluster(4) /
 * tpu_tag_cdm_ctrl(4)) on CDM_USER_MODE_QUEUE cores such as CXTP-48-1536
 * (cdm_control_stream_format=4, e.g. freesilicon/mesa@3a58c1afc fw_len=44).
 */
int pvr_laguna_parse_direct_compute_stream(struct pvr_job *job,
					   u64 stream_userptr, u32 stream_len)
{
	struct rogue_fwif_cmd_compute *cmd;
	u32 main_stream_len;
	u32 padding;
	u32 off = 0;
	u8 *stream;
	int err = 0;

	if (stream_len < PVR_LAGUNA_DIRECT_CDM_MIN_LEN ||
	    stream_len > PVR_LAGUNA_DIRECT_CDM_MAX_LEN ||
	    !IS_ALIGNED(stream_len, sizeof(u32)))
		return -EINVAL;

	stream = memdup_user(u64_to_user_ptr(stream_userptr), stream_len);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	memcpy(&main_stream_len, stream + 0, sizeof(main_stream_len));
	memcpy(&padding, stream + 4, sizeof(padding));
	if (main_stream_len != stream_len || padding != 0) {
		err = -EINVAL;
		goto out_free;
	}

	cmd = kzalloc_obj(*cmd, GFP_KERNEL);
	if (!cmd) {
		err = -ENOMEM;
		goto out_free;
	}

	off = 8;
	memcpy(&cmd->regs.tpu_border_colour_table, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.cdm_ctrl_stream_base, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.cdm_context_state_base_addr, stream + off,
	       sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.cdm_resume_pds1, stream + off, sizeof(u32));
	off += sizeof(u32);
	if (off < stream_len) {
		memcpy(&cmd->regs.cdm_item, stream + off, sizeof(u32));
		off += sizeof(u32);
	}
	if (off < stream_len) {
		memcpy(&cmd->regs.compute_cluster, stream + off, sizeof(u32));
		off += sizeof(u32);
	}
	if (off < stream_len) {
		memcpy(&cmd->regs.tpu_tag_cdm_ctrl, stream + off, sizeof(u32));
		off += sizeof(u32);
	}

	job->cmd = cmd;
	job->cmd_len = sizeof(*cmd);
	drm_info_once(from_pvr_device(job->pvr_dev),
		      "Laguna accepted compact direct Volcanic compute stream (len=%u)\n",
		      stream_len);

out_free:
	kfree(stream);
	return err;
}

/*
 * Initialize a 4 KiB CSF4 CDM UMQ control page matching
 * freesilicon/mesa@3a58c1afc pvr_srv_job_compute.c:
 *  - +0x000, +0x080, +0x100, +0x180: {U64_MAX, 0} ring slots
 *  - +0x400: rr_init[0..1] = 0
 *  - +0x800..+0xfff: zeroed 2 KiB cdm_stack_state
 */
void pvr_laguna_reset_cdm_umq_page(struct pvr_gem_object *pvr_obj,
				   void *cpu_ptr)
{
	struct drm_gem_shmem_object *shmem_obj;

	if (!pvr_obj || !cpu_ptr)
		return;

	for (u32 slot = 0; slot < 4U; slot++) {
		u64 *cbq_slot = (u64 *)((u8 *)cpu_ptr + slot * 0x80U);

		cbq_slot[0] = U64_MAX;
		cbq_slot[1] = 0ULL;
	}
	memset((u8 *)cpu_ptr + 0x400U, 0, 2U * sizeof(u32));
	memset((u8 *)cpu_ptr + PVR_LAGUNA_CDM_STACK_STATE_OFFSET, 0, 0x800U);

	/* Ensure UMQ control-page writes reach DRAM before CDM kick reads them. */
	wmb();
	if (pvr_obj->flags & PVR_BO_CPU_CACHED) {
		shmem_obj = shmem_gem_from_pvr_gem(pvr_obj);
		if (shmem_obj->sgt)
			dma_sync_sgtable_for_device(shmem_obj->base.dev->dev,
						    shmem_obj->sgt,
						    DMA_BIDIRECTIONAL);
	}
}

int pvr_laguna_cdm_umq_init(struct pvr_context *ctx)
{
	struct pvr_device *pvr_dev;
	struct pvr_gem_object *bo;
	void *cpu;
	u32 slot;
	u64 va;
	int err;

	if (!ctx || !ctx->pvr_dev)
		return -EINVAL;

	pvr_dev = ctx->pvr_dev;
	if (!pvr_dev->laguna ||
	    ctx->type != DRM_PVR_CTX_TYPE_COMPUTE ||
	    !pvr_device_has_feature(pvr_dev, PVR_FEATURE_CDM_USER_MODE_QUEUE))
		return 0;

	if (PAGE_SIZE != SZ_4K)
		return -EOPNOTSUPP;

	bo = pvr_gem_object_create(pvr_dev, SZ_4K,
				   DRM_PVR_BO_BYPASS_DEVICE_CACHE);
	if (IS_ERR(bo))
		return PTR_ERR(bo);

	cpu = pvr_gem_object_vmap(bo);
	if (IS_ERR(cpu)) {
		err = PTR_ERR(cpu);
		goto err_put_bo;
	}

	err = pvr_vm_alloc_cdm_umq_slot(ctx->vm_ctx, bo, &slot, &va);
	if (err)
		goto err_vunmap;

	pvr_laguna_reset_cdm_umq_page(bo, cpu);

	ctx->cdm_umq_bo = bo;
	ctx->cdm_umq_cpu = cpu;
	ctx->cdm_umq_va = va;
	ctx->cdm_umq_slot = slot;
	return 0;

err_vunmap:
	pvr_gem_object_vunmap(bo);
err_put_bo:
	pvr_gem_object_put(bo);
	return err;
}

void pvr_laguna_cdm_umq_fini(struct pvr_context *ctx)
{
	if (!ctx || !ctx->cdm_umq_bo)
		return;

	pvr_vm_free_cdm_umq_slot(ctx->vm_ctx, ctx->cdm_umq_bo,
				 ctx->cdm_umq_slot, ctx->cdm_umq_va);
	pvr_gem_object_vunmap(ctx->cdm_umq_bo);
	pvr_gem_object_put(ctx->cdm_umq_bo);
	ctx->cdm_umq_bo = NULL;
	ctx->cdm_umq_cpu = NULL;
	ctx->cdm_umq_va = 0;
	ctx->cdm_umq_slot = 0;
}

/*
 * Accept Mesa FreePVR's 392-byte Volcanic CXTP-48-1536 FRAG stream, optionally
 * followed by a 24-byte ZLS_WORD0..2 trailer (416 B total, per
 * freesilicon/mesa@3a58c1afc pvr_volcanic_csb.c:2219-2223), without altering
 * the 380-byte pvr_cmd_frag_stream layout used by existing harnesses.
 */
int pvr_laguna_parse_direct_frag_stream(struct pvr_job *job,
					u64 stream_userptr, u32 stream_len)
{
	struct rogue_fwif_cmd_frag *cmd;
	u32 main_stream_len;
	u32 padding;
	u32 off = 0;
	u8 *stream;
	int err = 0;

	if (stream_len != PVR_LAGUNA_DIRECT_FRAG_LEN &&
	    stream_len != PVR_LAGUNA_DIRECT_FRAG_ZLS_LEN)
		return -EINVAL;

	stream = memdup_user(u64_to_user_ptr(stream_userptr), stream_len);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	memcpy(&main_stream_len, stream + 0, sizeof(main_stream_len));
	memcpy(&padding, stream + 4, sizeof(padding));
	if (main_stream_len != PVR_LAGUNA_DIRECT_FRAG_LEN || padding != 0) {
		err = -EINVAL;
		goto out_free;
	}

	cmd = kzalloc_obj(*cmd, GFP_KERNEL);
	if (!cmd) {
		err = -ENOMEM;
		goto out_free;
	}

	off = 8;
	memcpy(&cmd->regs.isp_scissor_base, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.isp_dbias_base, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.isp_oclqry_base, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.isp_zlsctl, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.isp_zload_store_base, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(&cmd->regs.isp_stencil_load_store_base, stream + off,
	       sizeof(u64));
	off += sizeof(u64);
	memcpy(cmd->regs.pbe_word, stream + off, sizeof(cmd->regs.pbe_word));
	off += sizeof(cmd->regs.pbe_word);
	memcpy(&cmd->regs.tpu_border_colour_table, stream + off, sizeof(u64));
	off += sizeof(u64);
	memcpy(cmd->regs.pds_bgnd, stream + off, sizeof(cmd->regs.pds_bgnd));
	off += sizeof(cmd->regs.pds_bgnd);
	memcpy(cmd->regs.pds_pr_bgnd, stream + off,
	       sizeof(cmd->regs.pds_pr_bgnd));
	off += sizeof(cmd->regs.pds_pr_bgnd);
	memcpy(cmd->regs.usc_clear_register, stream + off,
	       sizeof(cmd->regs.usc_clear_register));
	off += sizeof(cmd->regs.usc_clear_register);
	memcpy(&cmd->regs.usc_pixel_output_ctrl, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_bgobjdepth, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_bgobjvals, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_aa, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_xtp_pipe_enable, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_ctl, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.event_pixel_pds_info, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.pixel_phantom, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.view_idx, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.event_pixel_pds_data, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->regs.isp_oclqry_stride, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->zls_stride, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->sls_stride, stream + off, sizeof(u32));
	off += sizeof(u32);
	memcpy(&cmd->execute_count, stream + off, sizeof(u32));
	off += sizeof(u32);

	if (WARN_ON_ONCE(off != PVR_LAGUNA_DIRECT_FRAG_LEN)) {
		kfree(cmd);
		err = -EINVAL;
		goto out_free;
	}

	if (stream_len == PVR_LAGUNA_DIRECT_FRAG_ZLS_LEN) {
		memcpy(job->zls_words, stream + PVR_LAGUNA_DIRECT_FRAG_LEN,
		       sizeof(job->zls_words));
		drm_info_once(from_pvr_device(job->pvr_dev),
			      "Laguna accepted 416 B Mesa ZLS FRAG stream (isp_zlsctl=%#llx zls=%#llx/%#llx/%#llx)\n",
			      cmd->regs.isp_zlsctl, job->zls_words[0],
			      job->zls_words[1], job->zls_words[2]);
	} else {
		memset(job->zls_words, 0, sizeof(job->zls_words));
		drm_info_once(from_pvr_device(job->pvr_dev),
			      "Laguna accepted 392 B Mesa FRAG stream (isp_ctl=0x%x eot_pds=0x%x)\n",
			      cmd->regs.isp_ctl, cmd->regs.event_pixel_pds_data);
	}

	job->cmd = cmd;
	job->cmd_len = sizeof(*cmd);

out_free:
	kfree(stream);
	return err;
}

static int pvr_laguna_translate_cmd_compute_csf4(struct pvr_job *job,
						 u64 ctrl_stream_base)
{
	struct pvr_laguna_data *laguna = job->pvr_dev->laguna;
	const struct rogue_fwif_cmd_compute *src = job->cmd;
	u32 layout = READ_ONCE(laguna_cdm_csf4_layout);
	u64 cb_queue = src->regs.cdm_cb_queue;
	u64 ctx_state_va = src->regs.cdm_context_state_base_addr & ~0x7fULL;
	u64 yuv_csc;
	u64 stack_state;
	u32 cdm_cb = src->regs.cdm_cb ? (u32)src->regs.cdm_cb :
		     PVR_LAGUNA_CDM_CSF4_CB_DIRECT;
	u32 cdm_item = src->regs.cdm_item;
	u32 compute_cluster = src->regs.compute_cluster;
	u32 flags = PVR_LAGUNA_CDM_CSF4_FLAG_DIRECT_STREAM;
	u32 local_mem_bytes = READ_ONCE(laguna_cdm_tasks_stride);
	u32 max_temp = src->num_temp_regions;
	u32 stride = 0;
	bool use_kernel_umq = false;
	bool use_v2;

	/*
	 * Do not alias cb_queue onto cdm_context_state_base_addr. When
	 * userspace leaves cdm_cb_queue zero (e.g. Mesa FreePVR DRM winsys
	 * 44 B compact stream), bind the context's dedicated kernel-owned
	 * 4 KiB UMQ control page mapped outside all userspace heaps and
	 * zero cdm_item/compute_cluster per pvr_srv_job_compute.c.
	 */
	if (!cb_queue) {
		if (!job->ctx || !job->ctx->cdm_umq_bo ||
		    !job->ctx->cdm_umq_cpu || !job->ctx->cdm_umq_va ||
		    job->ctx->cdm_umq_va == ctx_state_va) {
			drm_warn_once(from_pvr_device(job->pvr_dev),
				      "Laguna CSF4 compute requires explicit cdm_cb_queue or kernel UMQ page; refusing unsafe ctx_state aliasing\n");
			return -EOPNOTSUPP;
		}
		cb_queue = job->ctx->cdm_umq_va;
		cdm_item = 0U;
		compute_cluster = 0U;
		use_kernel_umq = true;
		drm_info_once(from_pvr_device(job->pvr_dev),
			      "Laguna CSF4 compute using kernel-owned 4 KiB UMQ page (va=%#llx, cdm_item=0, compute_cluster=0)\n",
			      cb_queue);
	}

	if (!IS_ALIGNED(cb_queue, 256) ||
	    cb_queue >= PVR_LAGUNA_PM_VA_LIMIT ||
	    check_add_overflow(cb_queue, PVR_LAGUNA_CDM_STACK_STATE_OFFSET,
			       &stack_state) ||
	    stack_state >= PVR_LAGUNA_PM_VA_LIMIT)
		return -EINVAL;
	if (!ctx_state_va || ctx_state_va >= PVR_LAGUNA_PM_VA_LIMIT)
		return -EINVAL;

	if (layout == 0U)
		use_v2 = pvr_laguna_use_abi_v29(job->pvr_dev);
	else if (layout == 1U)
		use_v2 = false;
	else if (layout == 2U)
		use_v2 = true;
	else
		return -EINVAL;

	if (src->flags & ROGUE_COMPUTE_FLAG_PREVENT_ALL_OVERLAP)
		flags |= PVR_LAGUNA_CDM_FLAG_PREVENT_ALL_OVERLAP;

	if (local_mem_bytes > 0) {
		stride = local_mem_bytes;
		max_temp = local_mem_bytes >= 16384U ? 1U :
			   min_t(u32, 61U, 16384U / local_mem_bytes);
	}

	yuv_csc = src->regs.tpu_border_colour_table ?
		  ((src->regs.tpu_border_colour_table >> 2) +
		   PVR_VOLCANIC_YUV_CSC_BORDER_OFFSET) :
		  0ULL;

	if (use_v2) {
		struct pvr_laguna_fwif_cmd_cdm_csf4_v2 *dst;

		dst = kzalloc_obj(*dst, GFP_KERNEL);
		if (!dst)
			return -ENOMEM;

		dst->frame_num = src->common.frame_num;
		dst->regs.tpu_border_colour_table =
			src->regs.tpu_border_colour_table >> 2;
		dst->regs.tpu_yuv_csc_coeff = yuv_csc;
		dst->regs.cdm_cb_queue = cb_queue;
		dst->regs.cdm_cb_base = ctrl_stream_base;
		dst->regs.cdm_cb = cdm_cb;
		dst->regs.cdm_stack_state = stack_state;
		dst->regs.cdm_resume_pds1 = src->regs.cdm_resume_pds1;
		dst->regs.cdm_context_state_base_addr = ctx_state_va;
		dst->regs.cdm_item = cdm_item;
		dst->regs.compute_cluster = compute_cluster;
		dst->flags = flags;
		dst->max_num_temp_regions = max_temp;
		dst->usc_tasks_stride = stride;
		dst->execute_count = src->execute_count;

		WRITE_ONCE(laguna->last_cdm_cs_base, dst->regs.cdm_cb_base);
		WRITE_ONCE(laguna->last_cdm_ctx_state_base,
			   dst->regs.cdm_context_state_base_addr);
		WRITE_ONCE(laguna->last_cdm_stack_base, dst->regs.cdm_stack_state);
		WRITE_ONCE(laguna->last_cdm_flags, dst->flags);

		job->use_kernel_umq = use_kernel_umq;
		kfree(job->cmd);
		job->cmd = dst;
		job->cmd_len = sizeof(*dst);
		return 0;
	}

	{
		struct pvr_laguna_fwif_cmd_cdm_csf4 *dst;

		dst = kzalloc_obj(*dst, GFP_KERNEL);
		if (!dst)
			return -ENOMEM;

		dst->frame_num = src->common.frame_num;
		dst->regs.tpu_border_colour_table =
			src->regs.tpu_border_colour_table >> 2;
		dst->regs.tpu_yuv_csc_coeff = yuv_csc;
		dst->regs.cdm_cb_queue = cb_queue;
		dst->regs.cdm_cb_base = ctrl_stream_base;
		dst->regs.cdm_cb = cdm_cb;
		dst->regs.cdm_stack_state = stack_state;
		dst->regs.cdm_resume_pds1 = src->regs.cdm_resume_pds1;
		dst->regs.cdm_context_state_base_addr = ctx_state_va;
		dst->regs.cdm_item = cdm_item;
		dst->regs.compute_cluster = compute_cluster;
		dst->flags = flags;
		dst->max_num_temp_regions = max_temp;
		dst->usc_tasks_stride = stride;
		dst->execute_count = src->execute_count;

		WRITE_ONCE(laguna->last_cdm_cs_base, dst->regs.cdm_cb_base);
		WRITE_ONCE(laguna->last_cdm_ctx_state_base,
			   dst->regs.cdm_context_state_base_addr);
		WRITE_ONCE(laguna->last_cdm_stack_base, dst->regs.cdm_stack_state);
		WRITE_ONCE(laguna->last_cdm_flags, dst->flags);

		job->use_kernel_umq = use_kernel_umq;
		kfree(job->cmd);
		job->cmd = dst;
		job->cmd_len = sizeof(*dst);
		return 0;
	}
}

int pvr_laguna_translate_cmd_compute(struct pvr_job *job)
{
	struct pvr_laguna_data *laguna = job->pvr_dev->laguna;
	const struct rogue_fwif_cmd_compute *src = job->cmd;
	struct pvr_laguna_fwif_cmd_cdm *dst;
	u64 ctrl_stream_base;
	u32 local_mem_bytes;
	bool has_umq;

	if (!laguna || !src || job->cmd_len < sizeof(*src))
		return -EINVAL;

	/*
	 * On Volcanic cores where cdm_control_stream_format is in [2, 4]
	 * (e.g. Kodiak CXTP-48-1536, format 4), pvr_device_has_feature() reports
	 * PVR_FEATURE_CDM_USER_MODE_QUEUE, so pvr_stream_defs.c populates
	 * regs.cdm_cb_queue, regs.cdm_cb_base, regs.cdm_cb, and
	 * stream_start_offset, and the FW consumes CSF4 RGXFWIF_CMDCDM
	 * (136 B v1 / 144 B v2) instead of the 120 B CSF5 layout.
	 */
	has_umq = pvr_device_has_feature(job->pvr_dev,
					 PVR_FEATURE_CDM_USER_MODE_QUEUE);
	ctrl_stream_base = src->regs.cdm_ctrl_stream_base;
	if (!ctrl_stream_base && has_umq && src->regs.cdm_cb_base) {
		if (check_add_overflow(src->regs.cdm_cb_base,
				       (u64)src->stream_start_offset,
				       &ctrl_stream_base))
			return -EINVAL;
	}
	if (!ctrl_stream_base || !IS_ALIGNED(ctrl_stream_base, 4) ||
	    ctrl_stream_base >= PVR_LAGUNA_PM_VA_LIMIT)
		return -EINVAL;

	if (has_umq)
		return pvr_laguna_translate_cmd_compute_csf4(job,
							     ctrl_stream_base);

	dst = kzalloc_obj(*dst, GFP_KERNEL);
	if (!dst)
		return -ENOMEM;

	dst->frame_num = src->common.frame_num;
	dst->regs.tpu_border_colour_table = src->regs.tpu_border_colour_table;
	dst->regs.tpu_tag_cdm_ctrl = src->regs.tpu_tag_cdm_ctrl;
	if (!dst->regs.tpu_tag_cdm_ctrl)
		dst->regs.tpu_tag_cdm_ctrl = PVR_LAGUNA_TPU_TAG_CDM_CTRL_DEFAULT;
	dst->regs.cdm_ctrl_stream_base = ctrl_stream_base;
	dst->regs.cdm_resume_pds1 = src->regs.cdm_resume_pds1;
	dst->regs.cdm_context_state_base_addr =
		src->regs.cdm_context_state_base_addr;
	/*
	 * Volcanic DXT-48-1536 loads CMDCDM+0x20 (regs+0x18) into CR 0x0598
	 * (CDM Stack State base, 2048 B / 256 B-aligned GPU R/W scratchpad),
	 * not Rogue CDM_CB_QUEUE. When userspace leaves cdm_cb_queue zero on
	 * a non-user-mode-queue core, place the stack state in the upper half
	 * (+0x800) of the 4 KiB CDM context-state page.
	 */
	dst->regs.cdm_cb_queue = src->regs.cdm_cb_queue;
	if (!dst->regs.cdm_cb_queue &&
	    dst->regs.cdm_context_state_base_addr &&
	    IS_ALIGNED(dst->regs.cdm_context_state_base_addr, SZ_4K))
		dst->regs.cdm_cb_queue =
			dst->regs.cdm_context_state_base_addr + 0x800ULL;
	dst->regs.cdm_item = src->regs.cdm_item;

	if (src->flags & ROGUE_COMPUTE_FLAG_PREVENT_ALL_OVERLAP)
		dst->flags |= PVR_LAGUNA_CDM_FLAG_PREVENT_ALL_OVERLAP;

	/*
	 * Set CMDCDM flags BIT(4) -> CR 0x05b8 = 1 (matching FW boot-time
	 * register clear and direct-stream compute kicks) so top-level CDM
	 * streams do not fetch a return address from CR 0x0598 + 0x180.
	 */
	dst->flags |= PVR_LAGUNA_CDM_FLAG_DIRECT_STREAM;

	local_mem_bytes = READ_ONCE(laguna_cdm_tasks_stride);
	if (local_mem_bytes > 0) {
		u32 max_wgs = local_mem_bytes >= 16384U ? 1U :
			      min_t(u32, 61U, 16384U / local_mem_bytes);

		dst->usc_tasks_stride = local_mem_bytes;
		dst->max_num_temp_regions = max_wgs;
	} else {
		dst->usc_tasks_stride = 0;
		dst->max_num_temp_regions = src->num_temp_regions;
	}

	WRITE_ONCE(laguna->last_cdm_cs_base, dst->regs.cdm_ctrl_stream_base);
	WRITE_ONCE(laguna->last_cdm_ctx_state_base,
		   dst->regs.cdm_context_state_base_addr);
	WRITE_ONCE(laguna->last_cdm_stack_base, dst->regs.cdm_cb_queue);
	WRITE_ONCE(laguna->last_cdm_flags, dst->flags);

	kfree(job->cmd);
	job->cmd = dst;
	job->cmd_len = sizeof(*dst);

	return 0;
}

static int pvr_laguna_fw_defs_init(struct pvr_device *pvr_dev)
{
	pvr_fw_heap_info_init(pvr_dev, PVR_LAGUNA_FW_HEAP_SHIFT, 0);
	return 0;
}

static int pvr_laguna_fw_vm_map(struct pvr_device *pvr_dev,
				struct pvr_fw_object *fw_obj)
{
	u64 off = fw_obj->fw_addr_offset;
	u64 end = off + fw_obj->carveout_size;

	if (off < PVR_LAGUNA_FW_SHARED_HEAP_OFFSET ||
	    end > PVR_LAGUNA_FW_SHARED_HEAP_OFFSET +
		  PVR_LAGUNA_FW_SHARED_HEAP_SIZE)
		return -ENOSPC;

	fw_obj->carveout_cpu = pvr_laguna_fw_shared_vaddr(pvr_dev, (u32)off);
	fw_obj->carveout_phys = pvr_laguna_fw_shared_paddr(pvr_dev, (u32)off);
	if (!fw_obj->carveout_cpu || !fw_obj->carveout_phys)
		return -ENOMEM;

	memset(fw_obj->carveout_cpu, 0, fw_obj->carveout_size);
	return 0;
}

static void pvr_laguna_fw_vm_unmap(struct pvr_device *pvr_dev,
				   struct pvr_fw_object *fw_obj)
{
	fw_obj->carveout_cpu = NULL;
	fw_obj->carveout_phys = 0;
}

static u32 pvr_laguna_get_fw_addr_with_offset(struct pvr_fw_object *fw_obj,
					      u32 offset)
{
	u32 fw_addr = fw_obj->fw_addr_offset + offset;

	if (fw_obj->carveout_flags & PVR_BO_FW_FLAGS_DEVICE_UNCACHED)
		fw_addr |= VOLCANIC_RISCVFW_SHARED_UNCACHED_DATA0_BASE;
	else
		fw_addr |= VOLCANIC_RISCVFW_SHARED_CACHED_DATA0_BASE;

	return fw_addr;
}

static u32 pvr_laguna_meta_get_fw_addr_with_offset(struct pvr_fw_object *fw_obj,
						   u32 offset)
{
	struct drm_device *drm_dev = gem_from_pvr_gem(fw_obj->gem)->dev;
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u64 flags = fw_obj->carveout_cpu ?
		    fw_obj->carveout_flags : fw_obj->gem->flags;
	u32 fw_addr = ROGUE_FW_SEGMMU_DATA_BASE_ADDRESS +
		      fw_obj->fw_addr_offset + offset;

	if (flags & PVR_BO_FW_FLAGS_DEVICE_UNCACHED)
		fw_addr |= ROGUE_FW_SEGMMU_DATA_META_UNCACHED |
			   ROGUE_FW_SEGMMU_DATA_VIVT_SLC_UNCACHED;
	else if (!(laguna && fw_obj == laguna->fwif_hwperf_ctl_obj))
		fw_addr |= ROGUE_FW_SEGMMU_DATA_VIVT_SLC_UNCACHED;

	return fw_addr;
}

static bool pvr_laguna_irq_pending(struct pvr_device *pvr_dev)
{
	if (pvr_laguna_is_wedged(pvr_dev))
		return false;

	return pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_STATUS) &
	       VOLCANIC_CR_IRQ_OS0_EVENT_STATUS_MASK;
}

static void pvr_laguna_irq_clear(struct pvr_device *pvr_dev)
{
	u32 status;

	if (pvr_laguna_is_wedged(pvr_dev))
		return;

	status = pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_STATUS) &
		 VOLCANIC_CR_IRQ_OS0_EVENT_STATUS_MASK;

	pvr_cr_write32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_CLEAR,
		       status ? status : VOLCANIC_CR_IRQ_OS0_EVENT_CLEAR_MASK);
	/* Read-back fence matching RGXAckIrqDedicated. */
	(void)pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_CLEAR);
}

static const struct pvr_fw_defs pvr_fw_defs_laguna = {
	.init = pvr_laguna_fw_defs_init,
	.vm_map = pvr_laguna_fw_vm_map,
	.vm_unmap = pvr_laguna_fw_vm_unmap,
	.get_fw_addr_with_offset = pvr_laguna_get_fw_addr_with_offset,
	.irq_pending = pvr_laguna_irq_pending,
	.irq_clear = pvr_laguna_irq_clear,
	.has_fixed_data_addr = false,
};

static const struct pvr_fw_defs pvr_fw_defs_laguna_meta = {
	.init = pvr_laguna_fw_defs_init,
	.vm_map = pvr_laguna_fw_vm_map,
	.vm_unmap = pvr_laguna_fw_vm_unmap,
	.get_fw_addr_with_offset = pvr_laguna_meta_get_fw_addr_with_offset,
	.irq_pending = pvr_laguna_irq_pending,
	.irq_clear = pvr_laguna_irq_clear,
	.has_fixed_data_addr = false,
};

static void pvr_laguna_fault_page_init(void *cpu_ptr, void *priv)
{
	u32 *page = cpu_ptr;

	for (u32 i = 0; i < PVR_LAGUNA_FAULT_PAGE_SIZE / sizeof(*page); i++)
		page[i] = PVR_LAGUNA_FAULT_PAGE_POISON;
}

static void pvr_laguna_kccb_ctl_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_ccb_ctl *ctrl = cpu_ptr;

	ctrl->write_offset = 0;
	ctrl->read_offset = 0;
	ctrl->wrap_mask = PVR_LAGUNA_KCCB_NUMCMDS - 1U;
	ctrl->reserved = 0;
}

static void pvr_laguna_fwccb_ctl_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_ccb_ctl *ctrl = cpu_ptr;

	ctrl->write_offset = 0;
	ctrl->read_offset = 0;
	ctrl->wrap_mask = PVR_LAGUNA_FWCCB_NUMCMDS - 1U;
	ctrl->reserved = 0;
}

static void pvr_laguna_hwperf_data_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_hwperf_data *hp = cpu_ptr;

	hp->buf_size = SZ_2M;
}

static void pvr_laguna_hwperf_rtcfg_init(void *cpu_ptr, void *priv)
{
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (pvr_laguna_use_abi_v29(pvr_dev)) {
		struct pvr_laguna_fwif_hwperf_rtcfg_v29 *rtcfg_v29 = cpu_ptr;

		rtcfg_v29->hwperf_ctl_dma_addr.dev_addr =
			pvr_fw_obj_get_gpu_addr(laguna->fwif_hwperf_ctl_obj);
		return;
	}

	{
		struct pvr_laguna_fwif_hwperf_rtcfg *rtcfg = cpu_ptr;

		rtcfg->hwperf_ctl_dma_addr.dev_addr =
			pvr_fw_obj_get_gpu_addr(laguna->fwif_hwperf_ctl_obj);
		pvr_fw_object_get_fw_addr(laguna->fwif_hwperf_ctl_obj,
					  &rtcfg->hwperf_ctl_dma_addr.fw_addr);
	}
}

static void pvr_laguna_osdata_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_osdata *osdata = cpu_ptr;
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	osdata->fw_os_config_flags = PVR_LAGUNA_FWIF_OS_INICFG_DEFAULT;
	pvr_fw_object_get_fw_addr(laguna->fwif_power_sync_obj,
				  &osdata->power_sync);
}

static void pvr_laguna_sysdata_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_sysdata *sysdata = cpu_ptr;

	sysdata->config_flags = PVR_LAGUNA_FWIF_INICFG_DEFAULT;
}

static void pvr_laguna_runtime_cfg_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_runtime_cfg *cfg = cpu_ptr;
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	cfg->active_pm_latency_ms = PVR_LAGUNA_ACTIVE_PM_LATENCY_MS;
	cfg->active_pm_latency_persistant = 1;
	cfg->core_clock_speed = (u32)pvr_laguna_get_core_clk_rate(pvr_dev);
	cfg->soc_clock_speed = PVR_LAGUNA_GTC_FREQ_HZ;
	cfg->pow_units_state = (laguna && laguna->is_malibu) ?
			       PVR_MALIBU_POW_UNITS_MASK :
			       PVR_LAGUNA_POW_UNITS_MASK;
	cfg->rac_units_state = (laguna && laguna->is_malibu) ?
			       PVR_MALIBU_RAC_UNITS_MASK :
			       PVR_LAGUNA_RAC_UNITS_MASK;
	cfg->hcs_deadline_ms = PVR_LAGUNA_HCS_DEFAULT_DEADLINE_MS;
	cfg->wdg_period_us = PVR_LAGUNA_WDG_DEFAULT_PERIOD_US;
	if (pvr_laguna_use_abi_v29(pvr_dev))
		cfg->os_id_status = 1U;
}

static void pvr_laguna_tracebuf_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_tracebuf *tb = cpu_ptr;
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	tb->log_type = 0;
	pvr_fw_object_get_fw_addr(laguna->fwif_trace_data_obj,
				  &tb->tracebuf.trace_buffer_fw_addr);
	tb->tracebuf_size_in_dwords = PVR_LAGUNA_FWIF_TRACE_BUF_DWORDS;
	tb->tracebuf_flags = 0;
}

static void pvr_laguna_osinit_init(void *cpu_ptr, void *priv)
{
	struct pvr_laguna_fwif_osinit *osinit = cpu_ptr;
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	pvr_fw_object_get_fw_addr(laguna->kccb_ctl_obj, &osinit->kernel_ccb_ctl);
	pvr_fw_object_get_fw_addr(laguna->kccb_obj, &osinit->kernel_ccb);
	pvr_fw_object_get_fw_addr(laguna->kccb_rtn_obj,
				  &osinit->kernel_ccb_rtn_slots);
	pvr_fw_object_get_fw_addr(laguna->fwccb_ctl_obj,
				  &osinit->firmware_ccb_ctl);
	pvr_fw_object_get_fw_addr(laguna->fwccb_obj, &osinit->firmware_ccb);
	pvr_fw_object_get_fw_addr(laguna->fwif_hwrinfobuf_obj,
				  &osinit->hwr_info_buf_ctl);
	pvr_fw_object_get_fw_addr(laguna->fwif_osdata_obj, &osinit->fw_os_data);
	pvr_fw_object_get_fw_addr(laguna->fwif_hwperf_data_obj,
				  &osinit->hwperf_data);
	pvr_fw_object_get_fw_addr(laguna->fwif_hwperf_rtcfg_obj,
				  &osinit->hwperf_runtime_cfg);
	pvr_fw_object_get_fw_addr(laguna->fwif_gpu_util_obj,
				  &osinit->gpu_util_fw_ctl);
	pvr_fw_object_get_fw_addr(laguna->fwif_hwperf_ctl_obj,
				  &osinit->hwperf_ctl);
}

static void pvr_laguna_align_checks_init(void *cpu_ptr, void *priv)
{
	static const u32 km_align_checks_v28[PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT] = {
		952, 0, 16, 80, 156, 160, 128, 0,
		4, 12, 16, 36, 40, 976, 0, 488,
		488, 0, 488, 0, 488, 112, 96, 4,
		12, 0, 4, 8,
	};
	static const u32 km_align_checks_v29[PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT] = {
		952, 0, 16, 80, 156, 160, 128, 0,
		4, 12, 16, 36, 40, 960, 0, 480,
		480, 0, 480, 0, 480, 104, 88, 4,
		12, 0, 4, 8,
	};
	const struct pvr_device *pvr_dev = priv;
	const u32 *km_align_checks = pvr_laguna_use_abi_v29(pvr_dev) ?
				     km_align_checks_v29 : km_align_checks_v28;
	u32 *out = cpu_ptr;

	out[0] = PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT;
	memcpy(&out[1], km_align_checks,
	       PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT * sizeof(u32));
	out[1 + PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT] = 0;
}

static void pvr_laguna_init_bvnc_hwperf(struct pvr_device *pvr_dev, u8 *dst)
{
	static const struct {
		u16 id;
		u16 num_blocks;
	} malibu_blocks[PVR_MALIBU_HWPERF_BVNC_BLOCKS_COUNT] = {
		{ 0x0000, 1 }, { 0x0001, 1 }, { 0x0002, 1 }, { 0x0003, 1 },
		{ 0x4004, 1 }, { 0x4010, 6 }, { 0x4020, 6 }, { 0x4030, 3 },
		{ 0x4040, 3 }, { 0x4050, 6 }, { 0x4060, 6 }, { 0x4070, 6 },
		{ 0x4080, 3 },
	};
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	char bvnc_str[24];

	snprintf(bvnc_str, sizeof(bvnc_str), "%u.%u.%u.%u",
		 pvr_dev->gpu_id.b, pvr_dev->gpu_id.v,
		 pvr_dev->gpu_id.n, pvr_dev->gpu_id.c);

	if (laguna && laguna->is_malibu) {
		struct pvr_laguna_hwperf_bvnc bvnc = { 0 };

		strscpy(bvnc.bvnc_string, bvnc_str, sizeof(bvnc.bvnc_string));
		bvnc.feature_flags = cpu_to_le32(PVR_MALIBU_HWPERF_BVNC_FEATURE_FLAGS);
		bvnc.block_count = cpu_to_le16(PVR_MALIBU_HWPERF_BVNC_BLOCKS_COUNT);
		for (u32 i = 0; i < PVR_MALIBU_HWPERF_BVNC_BLOCKS_COUNT; i++) {
			bvnc.blocks[i].block_id = cpu_to_le16(malibu_blocks[i].id);
			bvnc.blocks[i].num_counters = cpu_to_le16(12);
			bvnc.blocks[i].num_blocks = cpu_to_le16(malibu_blocks[i].num_blocks);
		}
		memcpy(dst, &bvnc, sizeof(bvnc));
		return;
	}

	{
		u32 hwperf_flags = PVR_LAGUNA_HWPERF_BVNC_FEATURE_FLAGS;

		strscpy((char *)dst, bvnc_str, sizeof(bvnc_str));
		memcpy(dst + sizeof(bvnc_str), &hwperf_flags, sizeof(hwperf_flags));
	}
}

static void pvr_laguna_sysinit_init(void *cpu_ptr, void *priv)
{
	struct pvr_device *pvr_dev = priv;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	dma_addr_t fault_pa = 0;

	WARN_ON(pvr_fw_object_get_dma_addr(laguna->fwif_fault_page_obj, 0,
					   &fault_pa));

	if (pvr_laguna_use_abi_v29(pvr_dev)) {
		struct pvr_laguna_fwif_sysinit_v29 *sysinit_v29 = cpu_ptr;

		sysinit_v29->fault_phys_addr = (u64)fault_pa;
		sysinit_v29->pds_exec_base = PVR_LAGUNA_PDS_EXEC_BASE;
		sysinit_v29->usc_exec_base = PVR_LAGUNA_USC_EXEC_BASE;
		sysinit_v29->fbcdc_state_table_base = PVR_LAGUNA_FBCDC_STATE_BASE;
		sysinit_v29->fbcdc_large_state_table_base =
			PVR_LAGUNA_FBCDC_LARGE_STATE_BASE;
		sysinit_v29->texture_heap_base = PVR_LAGUNA_TEXTURE_STATE_BASE;
		sysinit_v29->pds_indirect_heap_base =
			PVR_LAGUNA_PDS_INDIRECT_BASE;

		pvr_fw_object_get_fw_addr(laguna->fwif_runtime_cfg_obj,
					  &sysinit_v29->runtime_cfg);
		pvr_fw_object_get_fw_addr(laguna->fwif_tracebuf_obj,
					  &sysinit_v29->trace_buf_ctl);
		pvr_fw_object_get_fw_addr(laguna->fwif_sysdata_obj,
					  &sysinit_v29->fw_sys_data);
		pvr_fw_object_get_fw_addr(laguna->fwif_align_checks_obj,
					  &sysinit_v29->align_checks);

		sysinit_v29->initial_core_clock_speed =
			(u32)pvr_laguna_get_core_clk_rate(pvr_dev);
		sysinit_v29->initial_soc_clock_speed = PVR_LAGUNA_GTC_FREQ_HZ;
		sysinit_v29->initial_active_pm_latency_ms =
			PVR_LAGUNA_ACTIVE_PM_LATENCY_MS;
		sysinit_v29->firmware_started = 0;
		sysinit_v29->marker_val = 1;
		if (laguna->fw_coremem_data_alloc_size)
			sysinit_v29->coremem_data_store.dev_addr =
				ROGUE_FW_HEAP_BASE +
				laguna->fw_coremem_data_carveout_off;
		sysinit_v29->firmware_perf = FW_PERF_CONF_NONE;
		sysinit_v29->gpio_validation_mode = ROGUE_FWIF_GPIO_VAL_OFF;
		pvr_laguna_init_bvnc_hwperf(pvr_dev,
					    sysinit_v29->bvnc_km_feature_flags);
		return;
	}

	{
		struct pvr_laguna_fwif_sysinit *sysinit = cpu_ptr;
		u32 coremem_va_base = pvr_laguna_is_meta_fw(pvr_dev) ?
				      VOLCANIC_METAFW_COREMEM_BASE :
				      VOLCANIC_RISCVFW_SHARED_CACHED_DATA0_BASE;

		sysinit->fault_phys_addr = (u64)fault_pa;
		sysinit->pds_exec_base = PVR_LAGUNA_PDS_EXEC_BASE;
		sysinit->usc_exec_base = PVR_LAGUNA_USC_EXEC_BASE;
		sysinit->fbcdc_state_table_base = PVR_LAGUNA_FBCDC_STATE_BASE;
		sysinit->fbcdc_large_state_table_base =
			PVR_LAGUNA_FBCDC_LARGE_STATE_BASE;
		sysinit->texture_heap_base = PVR_LAGUNA_TEXTURE_STATE_BASE;
		sysinit->pds_indirect_heap_base = PVR_LAGUNA_PDS_INDIRECT_BASE;

		pvr_fw_object_get_fw_addr(laguna->fwif_runtime_cfg_obj,
					  &sysinit->runtime_cfg);
		pvr_fw_object_get_fw_addr(laguna->fwif_tracebuf_obj,
					  &sysinit->trace_buf_ctl);
		pvr_fw_object_get_fw_addr(laguna->fwif_sysdata_obj,
					  &sysinit->fw_sys_data);
		pvr_fw_object_get_fw_addr(laguna->fwif_align_checks_obj,
					  &sysinit->align_checks);

		sysinit->initial_core_clock_speed =
			(u32)pvr_laguna_get_core_clk_rate(pvr_dev);
		sysinit->initial_soc_clock_speed = PVR_LAGUNA_GTC_FREQ_HZ;
		sysinit->initial_active_pm_latency_ms =
			PVR_LAGUNA_ACTIVE_PM_LATENCY_MS;
		sysinit->firmware_started = 0;
		sysinit->marker_val = 1;
		if (laguna->fw_coremem_data_alloc_size) {
			sysinit->coremem_data_store.dev_addr =
				ROGUE_FW_HEAP_BASE +
				laguna->fw_coremem_data_carveout_off;
			sysinit->coremem_data_store.fw_addr =
				coremem_va_base +
				(u32)laguna->fw_coremem_data_carveout_off;
		}
		sysinit->firmware_perf = FW_PERF_CONF_NONE;
		sysinit->gpio_validation_mode = ROGUE_FWIF_GPIO_VAL_OFF;
		pvr_laguna_init_bvnc_hwperf(pvr_dev,
					    sysinit->bvnc_km_feature_flags);
	}
}

static void pvr_laguna_fwif_destroy_structures(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna)
		return;

	pvr_dev->fw_dev.power_sync = NULL;
	pvr_dev->fw_dev.mem.mmucache_sync_obj = NULL;
	pvr_dev->kccb.rtn = NULL;

	if (laguna->fwif_sysinit_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_sysinit_obj);
		laguna->fwif_sysinit_obj = NULL;
		laguna->fwif_sysinit = NULL;
	}
	if (laguna->fwif_osinit_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_osinit_obj);
		laguna->fwif_osinit_obj = NULL;
		laguna->fwif_osinit = NULL;
	}
	if (laguna->fwif_connection_ctl_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_connection_ctl_obj);
		laguna->fwif_connection_ctl_obj = NULL;
		laguna->fwif_connection_ctl = NULL;
	}
	if (laguna->fwccb_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwccb_obj);
		laguna->fwccb_obj = NULL;
		laguna->fwccb = NULL;
	}
	if (laguna->fwccb_ctl_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwccb_ctl_obj);
		laguna->fwccb_ctl_obj = NULL;
		laguna->fwccb_ctl = NULL;
	}
	if (laguna->kccb_rtn_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->kccb_rtn_obj);
		laguna->kccb_rtn_obj = NULL;
		laguna->kccb_rtn = NULL;
	}
	if (laguna->kccb_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->kccb_obj);
		laguna->kccb_obj = NULL;
		laguna->kccb = NULL;
	}
	if (laguna->kccb_ctl_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->kccb_ctl_obj);
		laguna->kccb_ctl_obj = NULL;
		laguna->kccb_ctl = NULL;
	}
	if (laguna->fwif_tracebuf_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_tracebuf_obj);
		laguna->fwif_tracebuf_obj = NULL;
		laguna->fwif_tracebuf = NULL;
	}
	if (laguna->fwif_trace_data_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_trace_data_obj);
		laguna->fwif_trace_data_obj = NULL;
		laguna->fwif_trace_data = NULL;
	}
	if (laguna->fwif_runtime_cfg_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_runtime_cfg_obj);
		laguna->fwif_runtime_cfg_obj = NULL;
		laguna->fwif_runtime_cfg = NULL;
	}
	if (laguna->fwif_sysdata_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_sysdata_obj);
		laguna->fwif_sysdata_obj = NULL;
		laguna->fwif_sysdata = NULL;
	}
	if (laguna->fwif_osdata_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_osdata_obj);
		laguna->fwif_osdata_obj = NULL;
		laguna->fwif_osdata = NULL;
	}
	if (laguna->fwif_hwperf_ctl_obj) {
		pvr_fw_object_destroy(laguna->fwif_hwperf_ctl_obj);
		laguna->fwif_hwperf_ctl_obj = NULL;
	}
	if (laguna->fwif_hwperf_rtcfg_obj) {
		pvr_fw_object_destroy(laguna->fwif_hwperf_rtcfg_obj);
		laguna->fwif_hwperf_rtcfg_obj = NULL;
	}
	if (laguna->fwif_hwperf_data_obj) {
		pvr_fw_object_destroy(laguna->fwif_hwperf_data_obj);
		laguna->fwif_hwperf_data_obj = NULL;
	}
	if (laguna->fwif_gpu_util_obj) {
		pvr_fw_object_destroy(laguna->fwif_gpu_util_obj);
		laguna->fwif_gpu_util_obj = NULL;
	}
	if (laguna->fwif_hwrinfobuf_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_hwrinfobuf_obj);
		laguna->fwif_hwrinfobuf_obj = NULL;
		laguna->fwif_hwrinfobuf = NULL;
	}
	if (laguna->fwif_fault_page_obj) {
		pvr_fw_object_destroy(laguna->fwif_fault_page_obj);
		laguna->fwif_fault_page_obj = NULL;
	}
	if (laguna->fwif_align_checks_obj) {
		pvr_fw_object_destroy(laguna->fwif_align_checks_obj);
		laguna->fwif_align_checks_obj = NULL;
	}
	if (laguna->fwif_mmucache_sync_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_mmucache_sync_obj);
		laguna->fwif_mmucache_sync_obj = NULL;
		laguna->mmucache_sync = NULL;
	}
	if (laguna->fwif_power_sync_obj) {
		pvr_fw_object_unmap_and_destroy(laguna->fwif_power_sync_obj);
		laguna->fwif_power_sync_obj = NULL;
		laguna->power_sync = NULL;
	}
}

static u64 pvr_laguna_meta_uncached_flags(const struct pvr_device *pvr_dev)
{
	return pvr_laguna_is_meta_fw(pvr_dev) ? PVR_BO_FW_FLAGS_DEVICE_UNCACHED : 0ULL;
}

u64 pvr_laguna_fw_bo_flags(const struct pvr_device *pvr_dev)
{
	if (pvr_dev && pvr_dev->laguna)
		return pvr_laguna_meta_uncached_flags(pvr_dev);

	return PVR_BO_FW_FLAGS_DEVICE_UNCACHED;
}

static int pvr_laguna_fwif_create_structures(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	u64 meta_uncached = pvr_laguna_meta_uncached_flags(pvr_dev);
	int err;

	/*
	 * DDK 26.1 (abi=0x29) reports sizeof(RGXFWIF_KCCB_CMD)=104 and
	 * sizeof(RGXFWIF_FWCCB_CMD)=88 in align_checks, but RGXSetupCCB,
	 * RGXSendCommandRaw, RGXCheckFirmwareCCB, and rgxfw_kernel_ccb.c
	 * index both KCCB and FWCCB ring slots with a 0x70 (112 B) stride.
	 */
	laguna->kccb_cmd_size = PVR_LAGUNA_KCCB_SLOT_STRIDE;
	laguna->fwccb_cmd_size = PVR_LAGUNA_FWCCB_SLOT_STRIDE;

	laguna->power_sync = pvr_fw_object_create_and_map(pvr_dev, sizeof(u32),
							  PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							  NULL, NULL,
							  &laguna->fwif_power_sync_obj);
	if (IS_ERR(laguna->power_sync)) {
		err = PTR_ERR(laguna->power_sync);
		laguna->power_sync = NULL;
		goto err_destroy;
	}

	laguna->mmucache_sync =
		pvr_fw_object_create_and_map(pvr_dev, sizeof(u32),
					     PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					     NULL, NULL,
					     &laguna->fwif_mmucache_sync_obj);
	if (IS_ERR(laguna->mmucache_sync)) {
		err = PTR_ERR(laguna->mmucache_sync);
		laguna->mmucache_sync = NULL;
		goto err_destroy;
	}

	err = pvr_fw_object_create(pvr_dev, PVR_LAGUNA_FAULT_PAGE_SIZE,
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   pvr_laguna_fault_page_init, NULL,
				   &laguna->fwif_fault_page_obj);
	if (err)
		goto err_destroy;

	err = pvr_fw_object_create(pvr_dev, PVR_LAGUNA_ALIGN_CHECKS_TOTAL_SIZE,
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   pvr_laguna_align_checks_init, pvr_dev,
				   &laguna->fwif_align_checks_obj);
	if (err)
		goto err_destroy;

	laguna->fwif_hwrinfobuf =
		pvr_fw_object_create_and_map(pvr_dev, sizeof(*laguna->fwif_hwrinfobuf),
					     PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					     NULL, NULL,
					     &laguna->fwif_hwrinfobuf_obj);
	if (IS_ERR(laguna->fwif_hwrinfobuf)) {
		err = PTR_ERR(laguna->fwif_hwrinfobuf);
		laguna->fwif_hwrinfobuf = NULL;
		goto err_destroy;
	}

	err = pvr_fw_object_create(pvr_dev, PVR_LAGUNA_FWIF_GPU_UTIL_FW_SIZE,
				   meta_uncached, NULL, NULL,
				   &laguna->fwif_gpu_util_obj);
	if (err)
		goto err_destroy;

	err = pvr_fw_object_create(pvr_dev, PVR_LAGUNA_FWIF_HWPERFDATA_SIZE,
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   pvr_laguna_hwperf_data_init, NULL,
				   &laguna->fwif_hwperf_data_obj);
	if (err)
		goto err_destroy;

	err = pvr_fw_object_create(pvr_dev, PVR_LAGUNA_FWIF_HWPERF_CTL_SIZE,
				   pvr_laguna_is_meta_fw(pvr_dev) ?
				   0 : PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   NULL, NULL,
				   &laguna->fwif_hwperf_ctl_obj);
	if (err)
		goto err_destroy;

	err = pvr_fw_object_create(pvr_dev,
				   pvr_laguna_use_abi_v29(pvr_dev) ?
				   PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE_V29 :
				   PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE,
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   pvr_laguna_hwperf_rtcfg_init, pvr_dev,
				   &laguna->fwif_hwperf_rtcfg_obj);
	if (err)
		goto err_destroy;

	laguna->fwif_osdata = pvr_fw_object_create_and_map(pvr_dev,
							   sizeof(*laguna->fwif_osdata),
							   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							   pvr_laguna_osdata_init, pvr_dev,
							   &laguna->fwif_osdata_obj);
	if (IS_ERR(laguna->fwif_osdata)) {
		err = PTR_ERR(laguna->fwif_osdata);
		laguna->fwif_osdata = NULL;
		goto err_destroy;
	}

	laguna->fwif_sysdata = pvr_fw_object_create_and_map(pvr_dev,
							    sizeof(*laguna->fwif_sysdata),
							    PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							    pvr_laguna_sysdata_init, NULL,
							    &laguna->fwif_sysdata_obj);
	if (IS_ERR(laguna->fwif_sysdata)) {
		err = PTR_ERR(laguna->fwif_sysdata);
		laguna->fwif_sysdata = NULL;
		goto err_destroy;
	}

	laguna->fwif_runtime_cfg = pvr_fw_object_create_and_map(pvr_dev,
								sizeof(*laguna->fwif_runtime_cfg),
								PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
								pvr_laguna_runtime_cfg_init,
								pvr_dev,
								&laguna->fwif_runtime_cfg_obj);
	if (IS_ERR(laguna->fwif_runtime_cfg)) {
		err = PTR_ERR(laguna->fwif_runtime_cfg);
		laguna->fwif_runtime_cfg = NULL;
		goto err_destroy;
	}

	laguna->fwif_trace_data =
		pvr_fw_object_create_and_map(pvr_dev,
					     PVR_LAGUNA_FWIF_TRACE_BUF_DWORDS * sizeof(u32),
					     PVR_BO_FW_FLAGS_DEVICE_UNCACHED, NULL, NULL,
					     &laguna->fwif_trace_data_obj);
	if (IS_ERR(laguna->fwif_trace_data)) {
		err = PTR_ERR(laguna->fwif_trace_data);
		laguna->fwif_trace_data = NULL;
		goto err_destroy;
	}

	laguna->fwif_tracebuf = pvr_fw_object_create_and_map(pvr_dev,
							     sizeof(*laguna->fwif_tracebuf),
							     PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							     pvr_laguna_tracebuf_init,
							     pvr_dev,
							     &laguna->fwif_tracebuf_obj);
	if (IS_ERR(laguna->fwif_tracebuf)) {
		err = PTR_ERR(laguna->fwif_tracebuf);
		laguna->fwif_tracebuf = NULL;
		goto err_destroy;
	}

	laguna->kccb_ctl = pvr_fw_object_create_and_map(pvr_dev,
							sizeof(*laguna->kccb_ctl),
							PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							pvr_laguna_kccb_ctl_init, NULL,
							&laguna->kccb_ctl_obj);
	if (IS_ERR(laguna->kccb_ctl)) {
		err = PTR_ERR(laguna->kccb_ctl);
		laguna->kccb_ctl = NULL;
		goto err_destroy;
	}

	laguna->kccb = pvr_fw_object_create_and_map(pvr_dev,
						    PVR_LAGUNA_KCCB_NUMCMDS *
						    laguna->kccb_cmd_size,
						    meta_uncached, NULL, NULL,
						    &laguna->kccb_obj);
	if (IS_ERR(laguna->kccb)) {
		err = PTR_ERR(laguna->kccb);
		laguna->kccb = NULL;
		goto err_destroy;
	}

	laguna->kccb_rtn = pvr_fw_object_create_and_map(pvr_dev,
							PVR_LAGUNA_KCCB_NUMCMDS *
							sizeof(*laguna->kccb_rtn),
							PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							NULL, NULL,
							&laguna->kccb_rtn_obj);
	if (IS_ERR(laguna->kccb_rtn)) {
		err = PTR_ERR(laguna->kccb_rtn);
		laguna->kccb_rtn = NULL;
		goto err_destroy;
	}

	laguna->fwccb_ctl = pvr_fw_object_create_and_map(pvr_dev,
							 sizeof(*laguna->fwccb_ctl),
							 PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
							 pvr_laguna_fwccb_ctl_init, NULL,
							 &laguna->fwccb_ctl_obj);
	if (IS_ERR(laguna->fwccb_ctl)) {
		err = PTR_ERR(laguna->fwccb_ctl);
		laguna->fwccb_ctl = NULL;
		goto err_destroy;
	}

	laguna->fwccb = pvr_fw_object_create_and_map(pvr_dev,
						     PVR_LAGUNA_FWCCB_NUMCMDS *
						     laguna->fwccb_cmd_size,
						     PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
						     NULL, NULL, &laguna->fwccb_obj);
	if (IS_ERR(laguna->fwccb)) {
		err = PTR_ERR(laguna->fwccb);
		laguna->fwccb = NULL;
		goto err_destroy;
	}

	/* Fixed-offset FW_CONFIG_HEAP structures (top 192 KiB of 32 MiB FW heap). */
	laguna->fwif_connection_ctl =
		pvr_fw_object_create_and_map_offset(pvr_dev,
						    PVR_LAGUNA_FW_CONNECTION_CTL_OFF,
						    sizeof(*laguna->fwif_connection_ctl),
						    PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
						    NULL, NULL,
						    &laguna->fwif_connection_ctl_obj);
	if (IS_ERR(laguna->fwif_connection_ctl)) {
		err = PTR_ERR(laguna->fwif_connection_ctl);
		laguna->fwif_connection_ctl = NULL;
		goto err_destroy;
	}
	laguna->fwif_connection_ctl->connection_os_state =
		PVR_LAGUNA_FW_CONN_OS_READY;

	laguna->fwif_osinit =
		pvr_fw_object_create_and_map_offset(pvr_dev,
						    PVR_LAGUNA_FW_OSINIT_OFF,
						    sizeof(*laguna->fwif_osinit),
						    meta_uncached,
						    pvr_laguna_osinit_init, pvr_dev,
						    &laguna->fwif_osinit_obj);
	if (IS_ERR(laguna->fwif_osinit)) {
		err = PTR_ERR(laguna->fwif_osinit);
		laguna->fwif_osinit = NULL;
		goto err_destroy;
	}

	laguna->fwif_sysinit =
		pvr_fw_object_create_and_map_offset(pvr_dev,
						    PVR_LAGUNA_FW_SYSINIT_OFF,
						    sizeof(*laguna->fwif_sysinit),
						    meta_uncached,
						    pvr_laguna_sysinit_init, pvr_dev,
						    &laguna->fwif_sysinit_obj);
	if (IS_ERR(laguna->fwif_sysinit)) {
		err = PTR_ERR(laguna->fwif_sysinit);
		laguna->fwif_sysinit = NULL;
		goto err_destroy;
	}

	pvr_dev->fw_dev.power_sync = laguna->power_sync;
	pvr_dev->fw_dev.mem.mmucache_sync_obj = laguna->fwif_mmucache_sync_obj;
	pvr_dev->kccb.rtn = laguna->kccb_rtn;

	/* Flush all WC carveout FWIF structures to DRAM before FW boot. */
	wmb();
	return 0;

err_destroy:
	pvr_laguna_fwif_destroy_structures(pvr_dev);
	return err;
}

static void pvr_laguna_fw_health_check_poll(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct rogue_fwif_kccb_cmd cmd = {
		.cmd_type = ROGUE_FWIF_KCCB_CMD_HEALTH_CHECK,
	};
	ktime_t deadline;
	u32 before_exec;
	u32 slot = 0;
	u32 exec = 0;
	bool done = false;
	int err;

	before_exec = READ_ONCE(laguna->fwif_osdata->kccb_cmds_executed);
	err = pvr_kccb_send_cmd_powered(pvr_dev, &cmd, &slot);
	if (err) {
		drm_warn(drm_dev, "Volcanic FW health check send failed (%d)\n",
			 err);
		return;
	}

	/*
	 * DDK 25.3 KCCB_CMD_HEALTH_CHECK advances read_offset and increments
	 * osdata->kccb_cmds_executed without writing kccb_rtn[slot] or raising
	 * a host IRQ.
	 */
	deadline = ktime_add_us(ktime_get(), PVR_LAGUNA_FW_HEALTH_TIMEOUT_US);
	while (ktime_before(ktime_get(), deadline)) {
		exec = READ_ONCE(laguna->fwif_osdata->kccb_cmds_executed);
		if (exec != before_exec &&
		    READ_ONCE(laguna->kccb_ctl->read_offset) ==
		    READ_ONCE(laguna->kccb_ctl->write_offset)) {
			done = true;
			break;
		}
		usleep_range(200, 500);
	}

	if (!pvr_dev->irq && pvr_laguna_irq_pending(pvr_dev))
		pvr_laguna_irq_clear(pvr_dev);

	if (done) {
		drm_info(drm_dev,
			 "Volcanic FW KCCB HEALTH_CHECK passed (slot=%u, woff=%u, roff=%u, executed=%u)\n",
			 slot, READ_ONCE(laguna->kccb_ctl->write_offset),
			 READ_ONCE(laguna->kccb_ctl->read_offset), exec);
	} else {
		drm_warn(drm_dev,
			 "Volcanic FW KCCB HEALTH_CHECK timed out (slot=%u, woff=%u, roff=%u, executed=%u)\n",
			 slot, READ_ONCE(laguna->kccb_ctl->write_offset),
			 READ_ONCE(laguna->kccb_ctl->read_offset),
			 READ_ONCE(laguna->fwif_osdata->kccb_cmds_executed));
		pvr_laguna_dump_fw_state(pvr_dev, "health-poll-timeout");
	}
}

void pvr_laguna_fw_health_check_irq(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct rogue_fwif_kccb_cmd cmd = {
		.cmd_type = ROGUE_FWIF_KCCB_CMD_MMUCACHE,
	};
	u32 slot = 0;
	u32 rtn = 0;
	u32 sync_target;
	u32 sync_val = 0;
	long ret;
	int err;

	if (!laguna || !READ_ONCE(laguna->fw_kccb_ready) ||
	    !laguna->fwif_mmucache_sync_obj || !laguna->mmucache_sync)
		return;

	sync_target = ++laguna->mmucache_sync_seq;
	if (!sync_target)
		sync_target = ++laguna->mmucache_sync_seq;

	WRITE_ONCE(*laguna->mmucache_sync, 0);
	wmb(); /* Ensure cleared MMUCACHE sync word reaches DRAM before KCCB. */

	cmd.cmd_data.mmu_cache_data.cache_flags =
		ROGUE_FWIF_MMUCACHEDATA_FLAGS_PT |
		ROGUE_FWIF_MMUCACHEDATA_FLAGS_PD |
		ROGUE_FWIF_MMUCACHEDATA_FLAGS_PC |
		ROGUE_FWIF_MMUCACHEDATA_FLAGS_INTERRUPT;
	pvr_fw_object_get_fw_addr(laguna->fwif_mmucache_sync_obj,
				  &cmd.cmd_data.mmu_cache_data.mmu_cache_sync_fw_addr);
	cmd.cmd_data.mmu_cache_data.mmu_cache_sync_update_value = sync_target;

	err = pvr_kccb_send_cmd_powered(pvr_dev, &cmd, &slot);
	if (err) {
		drm_warn(drm_dev, "Volcanic FW IRQ health check send failed (%d)\n",
			 err);
		return;
	}

	/*
	 * Verify live GICv3 IRQ 162 delivery at bind: FW writes the sync word
	 * (and/or kccb_rtn[slot]) and raises OS0 IRQ, whose threaded handler
	 * wakes pvr_dev->kccb.rtn_q.
	 */
	ret = wait_event_timeout(pvr_dev->kccb.rtn_q,
				 (READ_ONCE(laguna->kccb_rtn[slot]) &
				  PVR_LAGUNA_KCCB_RTN_CMD_EXECUTED) ||
				 READ_ONCE(*laguna->mmucache_sync) == sync_target,
				 msecs_to_jiffies(250));
	rtn = READ_ONCE(laguna->kccb_rtn[slot]);
	sync_val = READ_ONCE(*laguna->mmucache_sync);
	if (!ret) {
		drm_warn(drm_dev,
			 "Volcanic FW IRQ health check timed out (slot=%u, rtn=%#x, sync=%u/%u, irq=%#x)\n",
			 slot, rtn, sync_val, sync_target,
			 pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_STATUS));
		pvr_laguna_dump_fw_state(pvr_dev, "health-irq-timeout");
		return;
	}

	drm_info(drm_dev,
		 "Volcanic FW IRQ KCCB MMUCACHE passed (slot=%u, rtn=%#x, sync=%u, executed=%u, irq_cnt=%u)\n",
		 slot, rtn, sync_val,
		 READ_ONCE(laguna->fwif_osdata->kccb_cmds_executed),
		 READ_ONCE(laguna->fwif_osdata->interrupt_count));
}

u32 pvr_laguna_pow_state(const struct pvr_device *pvr_dev)
{
	const struct pvr_laguna_data *laguna = pvr_dev ? pvr_dev->laguna : NULL;

	if (!laguna || !laguna->fwif_sysdata)
		return ROGUE_FWIF_POW_OFF;

	return READ_ONCE(laguna->fwif_sysdata->pow_state);
}

static int pvr_laguna_wait_pow_state(struct pvr_device *pvr_dev, u32 state_a,
				     u32 state_b, u32 timeout_us)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	ktime_t deadline;

	if (!laguna || !laguna->fwif_sysdata)
		return 0;

	deadline = ktime_add_us(ktime_get(), timeout_us);
	while (ktime_before(ktime_get(), deadline)) {
		u32 cur = READ_ONCE(laguna->fwif_sysdata->pow_state);

		if (cur == state_a || cur == state_b)
			return 0;
		usleep_range(200, 500);
	}

	return -ETIMEDOUT;
}

int pvr_laguna_wait_forced_idle(struct pvr_device *pvr_dev)
{
	return pvr_laguna_wait_pow_state(pvr_dev, ROGUE_FWIF_POW_FORCED_IDLE,
					 ROGUE_FWIF_POW_IDLE,
					 PVR_LAGUNA_FW_POW_OFF_TIMEOUT_US);
}

int pvr_laguna_wait_pow_off(struct pvr_device *pvr_dev)
{
	return pvr_laguna_wait_pow_state(pvr_dev, ROGUE_FWIF_POW_OFF,
					 ROGUE_FWIF_POW_OFF,
					 PVR_LAGUNA_FW_POW_OFF_TIMEOUT_US);
}

static void pvr_laguna_devfreq_acc_locked(struct pvr_laguna_data *laguna,
					  u64 now_ns)
{
	u64 delta;

	lockdep_assert_held(&laguna->devfreq_lock);

	if (!laguna->devfreq_is_busy)
		return;

	if (now_ns > laguna->devfreq_active_since_ns) {
		delta = now_ns - laguna->devfreq_active_since_ns;
		if (U64_MAX - laguna->devfreq_busy_ns < delta)
			laguna->devfreq_busy_ns = U64_MAX;
		else
			laguna->devfreq_busy_ns += delta;
	}
	laguna->devfreq_active_since_ns = now_ns;
}

void pvr_laguna_devfreq_job_begin(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	unsigned long flags;
	u64 now_ns;

	if (!laguna)
		return;

	spin_lock_irqsave(&laguna->devfreq_lock, flags);
	now_ns = ktime_get_ns();
	if (!laguna->devfreq_active_jobs && !laguna->devfreq_is_busy) {
		laguna->devfreq_is_busy = true;
		laguna->devfreq_active_since_ns = now_ns;
	}
	if (laguna->devfreq_active_jobs < U32_MAX)
		laguna->devfreq_active_jobs++;
	spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
}

void pvr_laguna_devfreq_job_end(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	unsigned long flags;
	u64 now_ns;

	if (!laguna)
		return;

	spin_lock_irqsave(&laguna->devfreq_lock, flags);
	now_ns = ktime_get_ns();
	if (WARN_ON_ONCE(!laguna->devfreq_active_jobs)) {
		spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
		return;
	}
	laguna->devfreq_active_jobs--;
	if (!laguna->devfreq_active_jobs && laguna->devfreq_is_busy) {
		pvr_laguna_devfreq_acc_locked(laguna, now_ns);
		laguna->devfreq_is_busy = false;
	}
	spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
}

static void pvr_laguna_devfreq_set_active(struct pvr_laguna_data *laguna,
					  bool active)
{
	unsigned long flags;
	u64 now_ns;

	if (!laguna || !laguna->devfreq)
		return;

	mutex_lock(&laguna->devfreq_pm_lock);
	if (READ_ONCE(laguna->devfreq_active) == active) {
		mutex_unlock(&laguna->devfreq_pm_lock);
		return;
	}

	if (active) {
		spin_lock_irqsave(&laguna->devfreq_lock, flags);
		now_ns = ktime_get_ns();
		laguna->devfreq_last_poll_ns = now_ns;
		laguna->devfreq_busy_ns = 0;
		if (laguna->devfreq_active_jobs) {
			laguna->devfreq_is_busy = true;
			laguna->devfreq_active_since_ns = now_ns;
		} else {
			laguna->devfreq_is_busy = false;
		}
		spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
		WRITE_ONCE(laguna->devfreq_active, true);
		devfreq_resume_device(laguna->devfreq);
	} else {
		/*
		 * Mark inactive before devfreq_suspend_device() so its final
		 * devfreq_update_status() and any concurrent target() skip
		 * clock/KCCB access and avoid false booting-busy spikes.
		 */
		WRITE_ONCE(laguna->devfreq_active, false);
		devfreq_suspend_device(laguna->devfreq);
		spin_lock_irqsave(&laguna->devfreq_lock, flags);
		now_ns = ktime_get_ns();
		pvr_laguna_devfreq_acc_locked(laguna, now_ns);
		laguna->devfreq_is_busy = false;
		laguna->devfreq_last_poll_ns = now_ns;
		laguna->devfreq_busy_ns = 0;
		spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
	}
	mutex_unlock(&laguna->devfreq_pm_lock);
}

int pvr_laguna_fw_wait_boot(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	ktime_t deadline;
	bool started = false;
	u32 stage, fw_state, os_state, faults, irq_stat, pfsm_sts;

	if (!laguna || !laguna->fwif_sysinit)
		return 0;

	deadline = ktime_add_us(ktime_get(), PVR_LAGUNA_FW_BOOT_TIMEOUT_US);
	while (ktime_before(ktime_get(), deadline)) {
		if (READ_ONCE(laguna->fwif_sysinit->firmware_started)) {
			started = true;
			break;
		}
		usleep_range(500, 1000);
	}

	stage = pvr_cr_read32(pvr_dev, VOLCANIC_CR_SCRATCH14);
	fw_state = laguna->fwif_connection_ctl ?
		   READ_ONCE(laguna->fwif_connection_ctl->connection_fw_state) : 0;
	os_state = laguna->fwif_connection_ctl ?
		   READ_ONCE(laguna->fwif_connection_ctl->connection_os_state) : 0;
	faults = laguna->fwif_sysdata ?
		 READ_ONCE(laguna->fwif_sysdata->fw_faults) : 0;
	irq_stat = pvr_cr_read32(pvr_dev, VOLCANIC_CR_IRQ_OS0_EVENT_STATUS);
	pfsm_sts = laguna->pfsm ?
		   readl(laguna->pfsm + PVR_LAGUNA_PFSM_STATUS_OFF) : 0;

	WRITE_ONCE(laguna->fw_kccb_ready, started);

	if (started) {
		u32 pre_irq_cnt = laguna->fwif_osdata ?
			READ_ONCE(laguna->fwif_osdata->interrupt_count) : 0;
		u32 pre_pow = laguna->fwif_sysdata ?
			READ_ONCE(laguna->fwif_sysdata->pow_state) : 0;
		u32 pre_hwr = laguna->fwif_sysdata ?
			READ_ONCE(laguna->fwif_sysdata->hwr_state_flags) : 0;

		if (laguna->fwif_connection_ctl) {
			WRITE_ONCE(laguna->fwif_connection_ctl->connection_os_state,
				   PVR_LAGUNA_FW_CONN_OS_ACTIVE);
			wmb(); /* Publish OS_ACTIVE before first KCCB command. */
		}
		pvr_laguna_devfreq_set_active(laguna, true);
		drm_info(drm_dev,
			 "Volcanic FW boot handshake succeeded (stage=%u, fw_state=%u, os_state=%u->%u, irq_cnt=%u, pow=%u, hwr=%#x, faults=%u, ts=%u, pfsm=%#x)\n",
			 stage, fw_state, os_state,
			 laguna->fwif_connection_ctl ?
			 READ_ONCE(laguna->fwif_connection_ctl->connection_os_state) : 0,
			 pre_irq_cnt, pre_pow, pre_hwr, faults,
			 READ_ONCE(laguna->fwif_sysinit->firmware_started_timestamp),
			 pfsm_sts);
		if (!pvr_dev->irq)
			pvr_laguna_fw_health_check_poll(pvr_dev);
		return 0;
	}

	drm_warn(drm_dev,
		 "Volcanic FW boot handshake timed out (stage=%u, fw_state=%u, os_state=%u, marker=%u, faults=%u, irq=%#x, ev=%#x, jones=%#x, slc=%#x, mmu=%#llx/%#llx/%#llx, dm4=%#x, pfsm=%#x, clk=%lu, s0=%#x)\n",
		 stage, fw_state, os_state,
		 READ_ONCE(laguna->fwif_sysinit->marker_val),
		 faults, irq_stat,
		 pvr_cr_read32(pvr_dev, VOLCANIC_CR_EVENT_STATUS),
		 pvr_cr_read32(pvr_dev, VOLCANIC_CR_JONES_IDLE),
		 pvr_cr_read32(pvr_dev, VOLCANIC_CR_SLC_IDLE),
		 pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS1),
		 pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS2),
		 pvr_cr_read64(pvr_dev, VOLCANIC_CR_MMU_FAULT_STATUS_META),
		 pvr_cr_read32(pvr_dev, VOLCANIC_CR_MTS_DM4_INTERRUPT_ENABLE),
		 pfsm_sts, pvr_laguna_get_core_clk_rate(pvr_dev),
		 pvr_cr_read32(pvr_dev, VOLCANIC_CR_SCRATCH0));
	pvr_laguna_dump_fw_state(pvr_dev, "boot-timeout");

	return -ETIMEDOUT;
}

int pvr_laguna_fw_stop(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	int err;

	if (!laguna)
		return 0;

	if (READ_ONCE(laguna->fw_wedged))
		return -EIO;

	if (!READ_ONCE(laguna->fw_running))
		return 0;

	WRITE_ONCE(laguna->fw_kccb_ready, false);
	pvr_laguna_devfreq_set_active(laguna, false);

	err = pvr_laguna_smc_gpu_control(pvr_dev,
					 PVR_LAGUNA_OEM_GPU_CONTROL_STOP);
	if (err) {
		/*
		 * Fail closed: never power-off sswrp_gpu or issue a subsequent
		 * TF-A START when EL3 could not quiesce the RISC-V core, which
		 * triggers a TZ/GDMC access_control (1:c004) warm reset. Defer
		 * drm_dev_unplug() to restart_work to avoid SRCU deadlock when
		 * called under drm_dev_enter() from pm_runtime suspend/resume.
		 */
		WRITE_ONCE(laguna->fw_wedged, true);
		drm_err(from_pvr_device(pvr_dev),
			"TF-A STOP failed (%d); latching Laguna GPU wedged to prevent access_control reset\n",
			err);
		if (pvr_dev->sched_wq && READ_ONCE(pvr_dev->fw_dev.initialised))
			queue_work(pvr_dev->sched_wq, &laguna->restart_work);
		return err;
	}

	WRITE_ONCE(laguna->fw_running, false);
	if (laguna->fwif_connection_ctl)
		WRITE_ONCE(laguna->fwif_connection_ctl->connection_os_state,
			   PVR_LAGUNA_FW_CONN_OS_OFFLINE);
	if (laguna->fwif_sysinit)
		WRITE_ONCE(laguna->fwif_sysinit->firmware_started, 0);
	if (laguna->kccb_ctl) {
		WRITE_ONCE(laguna->kccb_ctl->write_offset, 0);
		WRITE_ONCE(laguna->kccb_ctl->read_offset, 0);
	}
	if (laguna->fwccb_ctl) {
		WRITE_ONCE(laguna->fwccb_ctl->write_offset, 0);
		WRITE_ONCE(laguna->fwccb_ctl->read_offset, 0);
	}
	pvr_laguna_clear_hwr_flags(pvr_dev);
	wmb(); /* Ensure reset FWIF state reaches DRAM before restart. */

	return 0;
}

int pvr_laguna_fw_init(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_fw_device *fw_dev = &pvr_dev->fw_dev;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	int err;

	if (!laguna)
		return -ENODEV;

	fw_dev->defs = pvr_laguna_is_meta_fw(pvr_dev) ?
		       &pvr_fw_defs_laguna_meta : &pvr_fw_defs_laguna;

	err = fw_dev->defs->init(pvr_dev);
	if (err)
		return err;

	/*
	 * Authenticate the signed firmware image first so Trusty locks the
	 * 2 MiB secure carveout, sets up FW_PT_HEAP, and completes TF-A
	 * OEM_GPU_CONTROL_SETUP before we populate FW_SHARED_HEAP.
	 */
	err = pvr_laguna_fw_auth(pvr_dev);
	if (err)
		return err;

	laguna->fw_shared_cpu = memremap(laguna->fw_carveout_phys +
					 PVR_LAGUNA_FW_SHARED_HEAP_OFFSET,
					 PVR_LAGUNA_FW_SHARED_HEAP_SIZE,
					 MEMREMAP_WC);
	if (!laguna->fw_shared_cpu) {
		drm_err(drm_dev, "failed to remap gpu_fw shared heap\n");
		return -ENOMEM;
	}
	memset(laguna->fw_shared_cpu, 0, PVR_LAGUNA_FW_SHARED_HEAP_SIZE);

	drm_mm_init(&fw_dev->fw_mm, ROGUE_FW_HEAP_BASE,
		    fw_dev->fw_heap_info.raw_size);
	fw_dev->fw_mm_base = ROGUE_FW_HEAP_BASE;
	spin_lock_init(&fw_dev->fw_mm_lock);

	INIT_LIST_HEAD(&fw_dev->fw_objs.list);
	err = drmm_mutex_init(drm_dev, &fw_dev->fw_objs.lock);
	if (err)
		goto err_mm_takedown;

	pvr_dev->kccb.slot_count = PVR_LAGUNA_KCCB_NUMCMDS;
	init_waitqueue_head(&pvr_dev->kccb.rtn_q);
	INIT_LIST_HEAD(&pvr_dev->kccb.waiters);
	pvr_dev->kccb.fence_ctx.id = dma_fence_context_alloc(1);
	spin_lock_init(&pvr_dev->kccb.fence_ctx.lock);

	err = drmm_mutex_init(drm_dev, &pvr_dev->kccb.ccb.lock);
	if (err)
		goto err_mm_takedown;

	err = drmm_mutex_init(drm_dev, &pvr_dev->fwccb.lock);
	if (err)
		goto err_mm_takedown;

	/* Reserve the Trusty-locked 2 MiB secure FW region at heap offset 0. */
	laguna->fw_secure_rsvd.start = ROGUE_FW_HEAP_BASE;
	laguna->fw_secure_rsvd.size = PVR_LAGUNA_SECURE_FW_MEM_SIZE;
	err = drm_mm_reserve_node(&fw_dev->fw_mm, &laguna->fw_secure_rsvd);
	if (err)
		goto err_mm_takedown;

	err = pvr_laguna_fwif_create_structures(pvr_dev);
	if (err)
		goto err_remove_secure_rsvd;

	err = pvr_laguna_fw_start(pvr_dev);
	if (err)
		goto err_destroy_fwif;

	err = pvr_laguna_fw_wait_boot(pvr_dev);
	if (err) {
		pvr_laguna_fw_stop(pvr_dev);
		goto err_destroy_fwif;
	}

	WRITE_ONCE(fw_dev->initialised, true);
	return 0;

err_destroy_fwif:
	pvr_laguna_fwif_destroy_structures(pvr_dev);
err_remove_secure_rsvd:
	drm_mm_remove_node(&laguna->fw_secure_rsvd);
err_mm_takedown:
	drm_mm_takedown(&fw_dev->fw_mm);
	memunmap(laguna->fw_shared_cpu);
	laguna->fw_shared_cpu = NULL;
	return err;
}

void pvr_laguna_fw_fini(struct pvr_device *pvr_dev)
{
	struct pvr_fw_device *fw_dev = &pvr_dev->fw_dev;
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	WRITE_ONCE(fw_dev->initialised, false);

	if (!laguna)
		return;

	if (atomic64_read(&laguna->jobs_completed) > 0)
		drm_info(from_pvr_device(pvr_dev),
			 "Laguna FW job completions total=%llu (last_type=%u, last_seqno=%u)\n",
			 (u64)atomic64_read(&laguna->jobs_completed),
			 READ_ONCE(laguna->last_completed_type),
			 READ_ONCE(laguna->last_completed_seqno));

	cancel_work_sync(&laguna->restart_work);
	pvr_laguna_fw_stop(pvr_dev);
	pvr_laguna_fwif_destroy_structures(pvr_dev);

	if (drm_mm_node_allocated(&laguna->fw_secure_rsvd))
		drm_mm_remove_node(&laguna->fw_secure_rsvd);

	if (laguna->fw_shared_cpu) {
		drm_mm_takedown(&fw_dev->fw_mm);
		memunmap(laguna->fw_shared_cpu);
		laguna->fw_shared_cpu = NULL;
	}

	pvr_laguna_tz_close(&laguna->tz);
}

static void __iomem *
pvr_laguna_ioremap_optional(struct platform_device *pdev, const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;

	return devm_ioremap_resource(&pdev->dev, res);
}

static int pvr_laguna_parse_fw_carveout(struct device *dev,
					struct pvr_laguna_data *laguna)
{
	struct device_node *rmem_np;
	struct resource rmem_res;
	resource_size_t size;
	int err;

	rmem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!rmem_np)
		return dev_err_probe(dev, -ENODEV,
				     "missing gpu_fw memory-region phandle\n");

	err = of_address_to_resource(rmem_np, 0, &rmem_res);
	of_node_put(rmem_np);
	if (err)
		return dev_err_probe(dev, err,
				     "failed to resolve gpu_fw reserved memory\n");

	size = resource_size(&rmem_res);
	if (size < PVR_LAGUNA_FW_CARVEOUT_MIN_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "gpu_fw carveout too small (%pap < %llu)\n",
				     &size, PVR_LAGUNA_FW_CARVEOUT_MIN_SIZE);

	laguna->fw_carveout_phys = rmem_res.start;
	laguna->fw_carveout_size = size;
	return 0;
}

static int pvr_laguna_devfreq_target(struct device *dev, unsigned long *freq,
				     u32 flags)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm_dev = platform_get_drvdata(pdev);
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct dev_pm_opp *opp;
	unsigned long target_freq;
	int rpm_ret;
	int err = 0;

	if (!laguna || !laguna->pf_state_clk)
		return -ENODEV;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	target_freq = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);

	rpm_ret = pm_runtime_get_if_active(dev);
	if (rpm_ret <= 0 || !READ_ONCE(laguna->devfreq_active)) {
		unsigned long cached = READ_ONCE(laguna->core_freq_hz);

		if (rpm_ret > 0)
			pm_runtime_put_noidle(dev);
		/*
		 * Return 0 with cached rate rather than -EAGAIN/-EBUSY so
		 * devfreq_monitor() does not spam dev_err() and
		 * devfreq_update_status() does not record a phantom transition
		 * to target_freq while inactive or suspending.
		 */
		*freq = cached ? cached : PVR_LAGUNA_GPU_INIT_FREQ_HZ;
		return 0;
	}

	err = clk_set_rate(laguna->pf_state_clk, target_freq);
	pm_runtime_put_noidle(dev);
	if (err)
		return err;

	WRITE_ONCE(laguna->core_freq_hz, target_freq);
	*freq = target_freq;
	return 0;
}

static int pvr_laguna_devfreq_get_cur_freq(struct device *dev,
					   unsigned long *freq)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm_dev = platform_get_drvdata(pdev);
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);

	*freq = pvr_laguna_get_core_clk_rate(pvr_dev);
	return 0;
}

static int pvr_laguna_devfreq_get_dev_status(struct device *dev,
					     struct devfreq_dev_status *stat)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct drm_device *drm_dev = platform_get_drvdata(pdev);
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	unsigned long flags;
	u64 now_ns, total_ns, busy_ns;
	u64 total_us, busy_us;
	bool booting;
	int rpm_ret;

	if (!laguna) {
		stat->current_frequency = PVR_LAGUNA_GPU_INIT_FREQ_HZ;
		stat->total_time = 100U;
		stat->busy_time = 0U;
		return 0;
	}

	if (!READ_ONCE(laguna->devfreq_active)) {
		unsigned long cached = READ_ONCE(laguna->core_freq_hz);

		stat->current_frequency = cached ? cached :
					  PVR_LAGUNA_GPU_INIT_FREQ_HZ;
		stat->total_time = 100U;
		stat->busy_time = 0U;
		return 0;
	}

	rpm_ret = pm_runtime_get_if_active(dev);
	if (rpm_ret <= 0) {
		unsigned long cached = READ_ONCE(laguna->core_freq_hz);

		stat->current_frequency = cached ? cached :
					  PVR_LAGUNA_GPU_INIT_FREQ_HZ;
		stat->total_time = 100U;
		stat->busy_time = 0U;
		return 0;
	}

	stat->current_frequency = pvr_laguna_get_core_clk_rate(pvr_dev);
	pm_runtime_put_noidle(dev);

	booting = READ_ONCE(laguna->fw_running) &&
		  !READ_ONCE(laguna->fw_kccb_ready);

	spin_lock_irqsave(&laguna->devfreq_lock, flags);
	now_ns = ktime_get_ns();
	if (!laguna->devfreq_last_poll_ns ||
	    now_ns <= laguna->devfreq_last_poll_ns) {
		laguna->devfreq_last_poll_ns = now_ns;
		laguna->devfreq_busy_ns = 0;
		if (laguna->devfreq_is_busy)
			laguna->devfreq_active_since_ns = now_ns;
		spin_unlock_irqrestore(&laguna->devfreq_lock, flags);
		stat->total_time = 100U;
		stat->busy_time = booting ? 100U : 0U;
		return 0;
	}

	total_ns = now_ns - laguna->devfreq_last_poll_ns;
	pvr_laguna_devfreq_acc_locked(laguna, now_ns);
	busy_ns = laguna->devfreq_busy_ns;
	laguna->devfreq_busy_ns = 0;
	laguna->devfreq_last_poll_ns = now_ns;
	spin_unlock_irqrestore(&laguna->devfreq_lock, flags);

	if (booting || busy_ns > total_ns)
		busy_ns = total_ns;

	total_us = div_u64(total_ns, NSEC_PER_USEC);
	if (!total_us) {
		stat->total_time = 100U;
		stat->busy_time = booting ? 100U : 0U;
		return 0;
	}

	busy_us = div_u64(busy_ns, NSEC_PER_USEC);
	if (busy_us > total_us)
		busy_us = total_us;

	/* Keep values below simple_ondemand's (1 << 24) pre-shift bound. */
	while (total_us >= BIT_ULL(24)) {
		total_us >>= 1;
		busy_us >>= 1;
	}

	stat->total_time = (unsigned long)total_us;
	stat->busy_time = (unsigned long)busy_us;
	return 0;
}

static struct devfreq_dev_profile pvr_laguna_devfreq_profile = {
	.polling_ms = 50,
	.target = pvr_laguna_devfreq_target,
	.get_dev_status = pvr_laguna_devfreq_get_dev_status,
	.get_cur_freq = pvr_laguna_devfreq_get_cur_freq,
};

static struct devfreq_simple_ondemand_data pvr_laguna_ondemand_data = {
	.upthreshold = 75,
	.downdifferential = 10,
};

static void pvr_laguna_devfreq_cooling_unregister(void *data)
{
	devfreq_cooling_unregister(data);
}

static void pvr_laguna_devfreq_opps_remove(void *data)
{
	dev_pm_opp_remove_all_dynamic(data);
}

static void pvr_laguna_devfreq_init(struct pvr_device *pvr_dev,
				    struct pvr_laguna_data *laguna)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	struct thermal_cooling_device *cooling;
	struct devfreq *df;
	int err;

	if (!IS_ENABLED(CONFIG_PM_DEVFREQ) || !laguna->pf_state_clk)
		return;

	if (of_device_is_compatible(dev->of_node, "google,mbu-gpu"))
		err = mbu_gpu_pf_state_populate_opps(dev);
	else
		err = lga_gpu_pf_state_populate_opps(dev);
	if (err) {
		dev_warn(dev, "Laguna GPU OPP discovery skipped (%d)\n", err);
		return;
	}

	err = devm_add_action_or_reset(dev, pvr_laguna_devfreq_opps_remove, dev);
	if (err)
		return;

	pvr_laguna_devfreq_profile.initial_freq =
		pvr_laguna_get_core_clk_rate(pvr_dev);
	df = devm_devfreq_add_device(dev, &pvr_laguna_devfreq_profile,
				     DEVFREQ_GOV_SIMPLE_ONDEMAND,
				     &pvr_laguna_ondemand_data);
	if (IS_ERR(df)) {
		dev_warn(dev, "Laguna GPU devfreq registration failed (%ld)\n",
			 PTR_ERR(df));
		return;
	}

	laguna->devfreq = df;
	laguna->devfreq_active = false;
	devfreq_suspend_device(df);

	if (IS_ENABLED(CONFIG_DEVFREQ_THERMAL)) {
		cooling = of_devfreq_cooling_register(dev->of_node, df);
		if (IS_ERR(cooling)) {
			dev_warn(dev, "Laguna GPU thermal cooling failed (%ld)\n",
				 PTR_ERR(cooling));
		} else {
			laguna->cooling = cooling;
			devm_add_action_or_reset(dev,
						 pvr_laguna_devfreq_cooling_unregister,
						 cooling);
		}
	}
}

static void pvr_laguna_put_pf_state_dev(void *data)
{
	struct pvr_laguna_data *laguna = data;

	if (laguna->pf_state_link) {
		device_link_del(laguna->pf_state_link);
		laguna->pf_state_link = NULL;
	}
	if (laguna->pf_state_dev) {
		put_device(laguna->pf_state_dev);
		laguna->pf_state_dev = NULL;
	}
}

static void pvr_laguna_release_tz_carveout(void *data)
{
	struct pvr_laguna_data *laguna = data;

	if (!laguna->tz_carveout_res || laguna->tz_carveout_locked)
		return;

	release_mem_region(laguna->fw_carveout_phys,
			   PVR_LAGUNA_SECURE_FW_MEM_SIZE);
	laguna->tz_carveout_res = NULL;
	kfree(laguna->tz_carveout_name);
	laguna->tz_carveout_name = NULL;
}

/*
 * Reserve the 2 MiB Trusty-authenticated secure FW carveout in vmlinux
 * iomem_resource without releasing it once Trusty SEND_FIRMWARE_IMAGE runs.
 * That lock persists for the remainder of the cold boot even after rmmod, so
 * a 2nd insmod fails closed before memremap/memset can hit TZ_OWNER memory
 * and trigger AC FW CLIENT ERROR 0x24600000 (DER Event 8).
 */
static int pvr_laguna_claim_tz_carveout(struct device *dev,
					struct pvr_laguna_data *laguna)
{
	const char *name;
	struct resource *res;

	name = kstrdup("pvr-laguna-tz-fw", GFP_KERNEL);
	if (!name)
		return -ENOMEM;

	res = request_mem_region(laguna->fw_carveout_phys,
				 PVR_LAGUNA_SECURE_FW_MEM_SIZE, name);
	if (!res) {
		kfree(name);
		dev_err(dev,
			"Laguna secure FW carveout %pa (+%#llx) is already TZ-reserved this boot; failing closed before touching secure memory (cold reboot required to reload)\n",
			&laguna->fw_carveout_phys,
			PVR_LAGUNA_SECURE_FW_MEM_SIZE);
		return -EBUSY;
	}

	laguna->tz_carveout_name = name;
	laguna->tz_carveout_res = res;
	return devm_add_action_or_reset(dev, pvr_laguna_release_tz_carveout,
					laguna);
}

static int pvr_laguna_power_init(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct device *dev = drm_dev->dev;
	struct platform_device *pdev = to_platform_device(dev);
	struct pvr_laguna_data *laguna;
	struct resource *res;
	static const char *const ra_lut_names[PVR_LAGUNA_RA_LUT_BANKS] = {
		"ra_lut_0", "ra_lut_1", "ra_lut_2",
	};
	bool is_malibu = of_device_is_compatible(dev->of_node, "google,mbu-gpu");
	u32 init_freq_hz = 0;
	int err;

	laguna = devm_kzalloc(dev, sizeof(*laguna), GFP_KERNEL);
	if (!laguna)
		return -ENOMEM;

	laguna->pvr_dev = pvr_dev;
	err = pvr_laguna_parse_fw_carveout(dev, laguna);
	if (err)
		return err;

	err = pvr_laguna_claim_tz_carveout(dev, laguna);
	if (err)
		return err;
	laguna->is_malibu = is_malibu;
	if (is_malibu) {
		laguna->fw_code_heap_size = PVR_MALIBU_FW_CODE_HEAP_SIZE;
		laguna->fw_priv_data_heap_off = PVR_MALIBU_FW_PRIV_DATA_HEAP_OFFSET;
		laguna->fw_priv_data_heap_size = PVR_MALIBU_FW_PRIV_DATA_HEAP_SIZE;
		laguna->fw_rodata_heap_off = PVR_MALIBU_FW_RODATA_HEAP_OFFSET;
		laguna->fw_rodata_heap_size = PVR_MALIBU_FW_RODATA_HEAP_SIZE;
		laguna->mba_glue_intr_off = PVR_MALIBU_MBA_GLUE_INTR_ITR_OFF;
	} else {
		laguna->fw_code_heap_size = PVR_LAGUNA_FW_CODE_HEAP_SIZE;
		laguna->fw_priv_data_heap_off = PVR_LAGUNA_FW_PRIV_DATA_HEAP_OFFSET;
		laguna->fw_priv_data_heap_size = PVR_LAGUNA_FW_PRIV_DATA_HEAP_SIZE;
		laguna->fw_rodata_heap_off = PVR_LAGUNA_FW_RODATA_HEAP_OFFSET;
		laguna->fw_rodata_heap_size = PVR_LAGUNA_FW_RODATA_HEAP_SIZE;
		laguna->mba_glue_intr_off = PVR_LAGUNA_MBA_GLUE_INTR_ITR_OFF;
	}
	spin_lock_init(&laguna->restart_lock);
	spin_lock_init(&laguna->devfreq_lock);
	mutex_init(&laguna->devfreq_pm_lock);
	INIT_WORK(&laguna->restart_work, pvr_laguna_restart_worker);
	if (!of_property_read_u32(dev->of_node, "init-frequency-hz",
				  &init_freq_hz) &&
	    init_freq_hz)
		laguna->core_freq_hz = init_freq_hz;
	else
		laguna->core_freq_hz = is_malibu ?
			PVR_LAGUNA_GPU_INIT_FREQ_HZ :
			PVR_LAGUNA_GPU_SOFT_MIN_FREQ_HZ;
	laguna->pf_state_clk = pvr_dev->core_clk;

	if (is_malibu && laguna->pf_state_clk) {
		struct device_node *clk_np =
			of_parse_phandle(dev->of_node, "clocks", 0);

		if (clk_np) {
			struct platform_device *pf_pdev =
				of_find_device_by_node(clk_np);

			of_node_put(clk_np);
			if (pf_pdev) {
				laguna->pf_state_dev = &pf_pdev->dev;
				laguna->pf_state_link =
					device_link_add(dev,
							laguna->pf_state_dev,
							DL_FLAG_STATELESS |
							DL_FLAG_PM_RUNTIME);
				err = devm_add_action_or_reset(dev,
							       pvr_laguna_put_pf_state_dev,
							       laguna);
				if (err)
					return err;
			}
		}
	}

	laguna->pfsm = pvr_laguna_ioremap_optional(pdev, "pfsm");
	if (IS_ERR(laguna->pfsm))
		return dev_err_probe(dev, PTR_ERR(laguna->pfsm),
				     "failed to map pfsm registers\n");
	if (!laguna->pfsm && !laguna->pf_state_clk)
		return dev_err_probe(dev, -ENODEV,
				     "missing both pfsm register and gpu_pf_state clock\n");

	if (is_malibu) {
		laguna->req_pbha_lut =
			pvr_laguna_ioremap_optional(pdev, "req_pbha_lut");
		if (IS_ERR(laguna->req_pbha_lut))
			return dev_err_probe(dev, PTR_ERR(laguna->req_pbha_lut),
					     "failed to map req_pbha_lut registers\n");

		for (u32 i = 0; i < PVR_LAGUNA_RA_LUT_BANKS; i++) {
			laguna->ra_lut[i] =
				pvr_laguna_ioremap_optional(pdev, ra_lut_names[i]);
			if (IS_ERR(laguna->ra_lut[i]))
				return dev_err_probe(dev, PTR_ERR(laguna->ra_lut[i]),
						     "failed to map %s registers\n",
						     ra_lut_names[i]);
		}
	} else {
		laguna->req_pbha_lut =
			devm_platform_ioremap_resource_byname(pdev, "req_pbha_lut");
		if (IS_ERR(laguna->req_pbha_lut))
			return dev_err_probe(dev, PTR_ERR(laguna->req_pbha_lut),
					     "failed to map req_pbha_lut registers\n");

		for (u32 i = 0; i < PVR_LAGUNA_RA_LUT_BANKS; i++) {
			laguna->ra_lut[i] =
				devm_platform_ioremap_resource_byname(pdev, ra_lut_names[i]);
			if (IS_ERR(laguna->ra_lut[i]))
				return dev_err_probe(dev, PTR_ERR(laguna->ra_lut[i]),
						     "failed to map %s registers\n",
						     ra_lut_names[i]);
		}
	}

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mba_glue");
	if (!res)
		return dev_err_probe(dev, -ENODEV,
				     "failed to locate mba_glue resource\n");
	laguna->mba_glue_size = resource_size(res);
	laguna->mba_glue = devm_ioremap_resource(dev, res);
	if (IS_ERR(laguna->mba_glue))
		return dev_err_probe(dev, PTR_ERR(laguna->mba_glue),
				     "failed to map mba_glue registers\n");

	laguna->mba_client =
		devm_platform_ioremap_resource_byname(pdev, "mba_client");
	if (IS_ERR(laguna->mba_client))
		return dev_err_probe(dev, PTR_ERR(laguna->mba_client),
				     "failed to map mba_client registers\n");

	laguna->gpu_control = pvr_laguna_ioremap_optional(pdev, "gpu_control");
	if (IS_ERR(laguna->gpu_control))
		return dev_err_probe(dev, PTR_ERR(laguna->gpu_control),
				     "failed to map gpu_control registers\n");

	laguna->pvtc = pvr_laguna_ioremap_optional(pdev, "pvtc");
	if (IS_ERR(laguna->pvtc))
		return dev_err_probe(dev, PTR_ERR(laguna->pvtc),
				     "failed to map pvtc registers\n");

	laguna->pvtc_pwroff = pvr_laguna_ioremap_optional(pdev, "pvtc_pwroff");
	if (IS_ERR(laguna->pvtc_pwroff))
		return dev_err_probe(dev, PTR_ERR(laguna->pvtc_pwroff),
				     "failed to map pvtc_pwroff registers\n");

	laguna->dts = pvr_laguna_ioremap_optional(pdev, "dts");
	if (IS_ERR(laguna->dts))
		return dev_err_probe(dev, PTR_ERR(laguna->dts),
				     "failed to map dts registers\n");

	pvr_laguna_tz_init(&laguna->tz, dev);
	pvr_dev->laguna = laguna;
	pvr_laguna_devfreq_init(pvr_dev, laguna);

	return 0;
}

static int pvr_laguna_power_on(struct pvr_device *pvr_dev)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct pvr_laguna_data *laguna = pvr_dev->laguna;
	struct device *sswrp_pd_dev = NULL;
	int err;

	if (!laguna)
		return -ENODEV;

	if (READ_ONCE(laguna->fw_wedged))
		return -EIO;

	if (laguna->is_malibu && pvr_dev->power.domains &&
	    pvr_dev->power.domains->num_pds >= 1) {
		sswrp_pd_dev = pvr_dev->power.domains->pd_devs[0];
		err = pm_runtime_resume_and_get(sswrp_pd_dev);
		if (err)
			return err;
	}

	err = clk_prepare_enable(laguna->pf_state_clk);
	if (err) {
		if (sswrp_pd_dev) {
			pm_runtime_mark_last_busy(sswrp_pd_dev);
			pm_runtime_put_autosuspend(sswrp_pd_dev);
		}
		return err;
	}

	if (laguna->pf_state_clk && laguna->core_freq_hz && laguna->is_malibu) {
		err = clk_set_rate(laguna->pf_state_clk, laguna->core_freq_hz);
		if (err)
			drm_warn(drm_dev,
				 "GPU PFSM init rate %lu Hz skipped (%d)\n",
				 laguna->core_freq_hz, err);
	}

	err = pvr_laguna_core_logic_power_on(laguna);
	if (err) {
		clk_disable_unprepare(laguna->pf_state_clk);
		if (sswrp_pd_dev) {
			pm_runtime_mark_last_busy(sswrp_pd_dev);
			pm_runtime_put_autosuspend(sswrp_pd_dev);
		}
		return err;
	}

	/* Read PFSM status to fence power-on before programming SLC/MBA. */
	if (laguna->pfsm)
		(void)readl(laguna->pfsm + PVR_LAGUNA_PFSM_STATUS_OFF);

	/* Re-program OSID 1 SLC PBHA & read-allocate LUTs on every power-on. */
	pvr_laguna_slc_program_lut(pvr_dev);
	pvr_laguna_mba_clear_irq(laguna);

	return 0;
}

static int pvr_laguna_power_off(struct pvr_device *pvr_dev)
{
	struct pvr_laguna_data *laguna = pvr_dev->laguna;

	if (!laguna)
		return 0;

	if (READ_ONCE(laguna->fw_wedged)) {
		drm_err_once(from_pvr_device(pvr_dev),
			     "Skipping Laguna power-off while FW is wedged\n");
		return -EIO;
	}

	pvr_laguna_devfreq_set_active(laguna, false);

	pvr_laguna_mba_clear_irq(laguna);
	pvr_laguna_core_logic_power_off(laguna);
	clk_disable_unprepare(laguna->pf_state_clk);

	if (laguna->is_malibu && pvr_dev->power.domains &&
	    pvr_dev->power.domains->num_pds >= 1) {
		struct device *sswrp_pd_dev = pvr_dev->power.domains->pd_devs[0];

		pm_runtime_mark_last_busy(sswrp_pd_dev);
		pm_runtime_put_autosuspend(sswrp_pd_dev);
	}

	return 0;
}

const struct pvr_power_sequence_ops pvr_power_sequence_ops_laguna = {
	.init = pvr_laguna_power_init,
	.power_on = pvr_laguna_power_on,
	.power_off = pvr_laguna_power_off,
};
