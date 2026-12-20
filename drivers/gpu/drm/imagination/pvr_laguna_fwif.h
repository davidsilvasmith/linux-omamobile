/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Clean-room DDK 25.3 Volcanic FWIF ABI definitions for Tensor G5 (Laguna).
 *
 * All structure sizes and field offsets are verified against the GPL-2.0
 * Tensor G5 (lga/production, BVNC 71.2.2448.1212) kernel interface and locked
 * with compile-time static_assert() checks.
 */

#ifndef PVR_LAGUNA_FWIF_H
#define PVR_LAGUNA_FWIF_H

#include "pvr_rogue_fwif_shared.h"

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/types.h>

/* Laguna FW heap offsets inside the 32 MiB pre-mapped FW address space. */
#define PVR_LAGUNA_FW_HEAP_SHIFT		25U
#define PVR_LAGUNA_FW_HEAP_RAW_SIZE		((u32)BIT(PVR_LAGUNA_FW_HEAP_SHIFT))
#define PVR_LAGUNA_FW_CONFIG_GRANULARITY	0x10000U
#define PVR_LAGUNA_FW_CONFIG_HEAP_SIZE		(3U * PVR_LAGUNA_FW_CONFIG_GRANULARITY)
#define PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET	(PVR_LAGUNA_FW_HEAP_RAW_SIZE - \
						 PVR_LAGUNA_FW_CONFIG_HEAP_SIZE)
#define PVR_LAGUNA_FW_CONNECTION_CTL_OFF	(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x00000U)
#define PVR_LAGUNA_FW_OSINIT_OFF		(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x10000U)
#define PVR_LAGUNA_FW_SYSINIT_OFF		(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x20000U)

/* DDK 25.3 KCCB / FWCCB geometry and command encoding. */
#define PVR_LAGUNA_KCCB_NUMCMDS_LOG2		7U
#define PVR_LAGUNA_KCCB_NUMCMDS			((u32)BIT(PVR_LAGUNA_KCCB_NUMCMDS_LOG2))
#define PVR_LAGUNA_KCCB_CMD_SIZE_V28		112U
#define PVR_LAGUNA_KCCB_CMD_SIZE_V29		104U
#define PVR_LAGUNA_KCCB_SLOT_STRIDE		112U
#define PVR_LAGUNA_FWCCB_NUMCMDS_LOG2		5U
#define PVR_LAGUNA_FWCCB_NUMCMDS		((u32)BIT(PVR_LAGUNA_FWCCB_NUMCMDS_LOG2))
#define PVR_LAGUNA_FWCCB_CMD_SIZE_V28		96U
#define PVR_LAGUNA_FWCCB_CMD_SIZE_V29		88U
#define PVR_LAGUNA_FWCCB_SLOT_STRIDE		112U

#define PVR_LAGUNA_CMD_MAGIC_SHIFTED		0x2abc0000U
#define PVR_LAGUNA_KCCB_CMD_KICK		(101U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_MMUCACHE		(102U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_CLEANUP		(105U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_FREELIST_GROW_UPDATE \
	(108U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_FREELISTS_RECONSTRUCTION_UPDATE \
	(109U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_HEALTH_CHECK	(111U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_COMBINED_TA_3D_KICK \
	(113U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_POW			(200U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

#define PVR_LAGUNA_KCCB_RTN_NO_RESPONSE		0U
#define PVR_LAGUNA_KCCB_RTN_CMD_EXECUTED	BIT(0)
#define PVR_LAGUNA_KCCB_RTN_CLEANUP_BUSY	BIT(1)

/* DDK 25.3 FWCCB command types (RGXCheckFirmwareCCB jump table). */
#define PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_BACKING		(101U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_UNBACKING		(102U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FREELIST_GROW		(103U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FREELISTS_RECONSTRUCT	(104U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_CONTEXT_RESET		(105U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_DEBUG_DUMP			(106U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_UPDATE_STATS		(107U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_CORECLK_RATE_CHANGE	(108U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_REQUEST_GPU_RESTART	(109U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FW_PAGEFAULT		(112U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

/* DDK 25.3 Client CCB (cCCB) command types (DumpCCB / RGXCmdHelperAcquireCmdCCB). */
#define PVR_LAGUNA_CCB_CMD_DM_BIT		BIT(15)
#define PVR_LAGUNA_CCB_CMD_TYPE_TA		(201U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_TQ_3D		(202U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_3D		(203U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_3D_PR		(204U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_CDM		(205U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_TQ_TDM		(206U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_NULL		(210U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_FENCE		(212U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_UPDATE		(213U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
/* Confirmed in DDK 26.1 DumpFirstCCBCmd; unused by drm/imagination and Mesa. */
#define PVR_LAGUNA_CCB_CMD_TYPE_RMW_UPDATE	(214U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_FENCE_PR	(215U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_PADDING		(221U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

/* DDK 25.3 Client CCB command header (16 bytes; no Rogue workest trailer). */
struct pvr_laguna_fwif_ccb_cmd_header {
	u32 cmd_type;
	u32 cmd_size;
	u32 ext_job_ref;
	u32 int_job_ref;
};

static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) == 16);

/* DDK 25.3 Volcanic RGXFWIF_CMDCDM flags (at cmd_cdm + 0x40). */
#define PVR_LAGUNA_CDM_FLAG_WGP_CHECKSUM	BIT(0)
#define PVR_LAGUNA_CDM_FLAG_PREVENT_ALL_OVERLAP	BIT(1)
#define PVR_LAGUNA_CDM_FLAG_USRM_RECONFIG	BIT(3)
/*
 * BIT(4) -> CR 0x05b8 (written by Volcanic FW CDM kick; also set to 1 by FW
 * register clear and direct-stream compute kicks so top-level CDM streams do
 * not fetch a return address from CDM Stack State CR 0x0598 + 0x180).
 */
#define PVR_LAGUNA_CDM_FLAG_DIRECT_STREAM	BIT(4)

/*
 * Default Volcanic CR 0x1878 (TPU_TAG_CDM_CTRL) value: General heap base
 * plus 0x80 shifted right by 2 ((0x8000000000 + 0x80) >> 2).
 */
#define PVR_LAGUNA_TPU_TAG_CDM_CTRL_DEFAULT	0x2000000020ULL

/*
 * DDK 25.3 Volcanic RGXFWIF_CDM_REGISTERS (56 bytes, loaded at CMDCDM + 0x08).
 * Matches the live Volcanic firmware register-load order:
 *   +0x00: CR 0x17a8 (TPU_BORDER_COLOUR_TABLE_CDM)
 *   +0x08: CR 0x1878 (TPU_TAG_CDM_CTRL)
 *   +0x10: CR 0x04e8 (CDM_CTRL_STREAM_BASE)
 *   +0x18: CR 0x0598 (CDM_STACK_STATE_BASE_ADDR on Volcanic DXT-48-1536:
 *                     2048 B / 256 B-aligned GPU R/W scratchpad, raw 40-bit VA;
 *                     same offset as Rogue CDM_CB_QUEUE)
 *   +0x20: CDM_CONTEXT_LOAD_PDS1 (written via CR 0x04e0 on context load)
 *   +0x28: CR 0x0498 (CDM_CONTEXT_STATE_BASE_ADDR)
 *   +0x30: CR 0x04d0 (CDM_ITEM)
 */
struct pvr_laguna_fwif_cdm_regs {
	u64 tpu_border_colour_table;
	u64 tpu_tag_cdm_ctrl;
	u64 cdm_ctrl_stream_base;
	u64 cdm_cb_queue; /* CR 0x0598: Volcanic CDM Stack State base addr */
	u32 cdm_resume_pds1;
	u32 pad_24;
	u64 cdm_context_state_base_addr;
	u32 cdm_item;
	u32 pad_34;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs) == 56);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_ctrl_stream_base) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_cb_queue) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_resume_pds1) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_context_state_base_addr) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_item) == 0x30);

/*
 * DDK 25.3 Volcanic RGXFWIF_CMDCDM (120 bytes; 136 bytes / 0x88 with 16-byte
 * cCCB command header as DMA-loaded by the Volcanic firmware CDM kick path).
 */
struct pvr_laguna_fwif_cmd_cdm {
	u32 frame_num;
	u32 pad_04;
	struct pvr_laguna_fwif_cdm_regs regs;
	u32 flags;
	u32 num_shareds;
	u32 max_num_temp_regions;
	u32 usc_tasks_stride;
	u64 reserved_50;
	u32 wgp_checksum[8];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_cdm) == 120);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) +
	      sizeof(struct pvr_laguna_fwif_cmd_cdm) == 136);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, regs) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, flags) == 0x40);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, max_num_temp_regions) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, usc_tasks_stride) == 0x4c);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, wgp_checksum) == 0x58);

/*
 * Volcanic CSF4 (cdm_control_stream_format 2..4, e.g. Kodiak CXTP-48-1536
 * at format 4) CDM FWIF command constants and layouts, reconciled against
 * freesilicon/mesa@3a58c1afc src/imagination/vulkan/winsys/pvrsrvkm/
 * pvr_srv_job_compute.c.
 */
#define PVR_LAGUNA_CDM_CSF4_FLAG_DIRECT_STREAM	BIT(8)
#define PVR_LAGUNA_CDM_CSF4_CB_DIRECT		0xffffffffU
#define PVR_LAGUNA_CDM_STACK_STATE_OFFSET	0x800ULL

struct pvr_laguna_fwif_cdm_regs_csf4 {
	u64 tpu_border_colour_table;
	u64 tpu_yuv_csc_coeff;
	u64 cdm_cb_queue;
	u64 cdm_cb_base;
	u32 cdm_cb;
	u32 pad_2c;
	u64 cdm_stack_state;
	u64 cdm_resume_pds1;
	u64 cdm_context_state_base_addr;
	u32 cdm_item;
	u32 compute_cluster;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs_csf4) == 72);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_cb_queue) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_cb_base) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_cb) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_stack_state) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_resume_pds1) == 0x30);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4, cdm_context_state_base_addr) == 0x38);

struct pvr_laguna_fwif_cmd_cdm_csf4 {
	u32 frame_num;
	u32 pad_04;
	struct pvr_laguna_fwif_cdm_regs_csf4 regs;
	u32 flags;
	u32 max_num_of_tasks;
	u32 max_num_temp_regions;
	u32 usc_tasks_stride;
	u32 pad_60;
	u32 execute_count;
	u64 secure_csw[4];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_cdm_csf4) == 136);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) +
	      sizeof(struct pvr_laguna_fwif_cmd_cdm_csf4) == 152);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4, regs) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4, flags) == 0x50);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4, max_num_temp_regions) == 0x58);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4, usc_tasks_stride) == 0x5c);

/*
 * Release DDK 26.1+ (build_options bit 3 cleared) inserts an 8-byte slot
 * between cdm_cb_queue (+0x18) and cdm_cb_base (+0x28), extending CSF4
 * RGXFWIF_CMDCDM from 136 B to 144 B (160 B with 16-byte cCCB header).
 */
struct pvr_laguna_fwif_cdm_regs_csf4_v2 {
	u64 tpu_border_colour_table;
	u64 tpu_yuv_csc_coeff;
	u64 cdm_cb_queue;
	u64 reserved_20;
	u64 cdm_cb_base;
	u32 cdm_cb;
	u32 pad_34;
	u64 cdm_stack_state;
	u64 cdm_resume_pds1;
	u64 cdm_context_state_base_addr;
	u32 cdm_item;
	u32 compute_cluster;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs_csf4_v2) == 80);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2, cdm_cb_queue) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2, cdm_cb_base) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2, cdm_cb) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2, cdm_stack_state) == 0x30);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2, cdm_resume_pds1) == 0x38);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs_csf4_v2,
		       cdm_context_state_base_addr) == 0x40);

struct pvr_laguna_fwif_cmd_cdm_csf4_v2 {
	u32 frame_num;
	u32 pad_04;
	struct pvr_laguna_fwif_cdm_regs_csf4_v2 regs;
	u32 flags;
	u32 max_num_of_tasks;
	u32 max_num_temp_regions;
	u32 usc_tasks_stride;
	u32 pad_68;
	u32 execute_count;
	u64 secure_csw[4];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2) == 144);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) +
	      sizeof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2) == 160);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2, regs) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2, flags) == 0x58);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2, max_num_temp_regions) == 0x60);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm_csf4_v2, usc_tasks_stride) == 0x64);

/* DDK 25.3 Client CCB control structure size (32 bytes, RGXCreateCCB). */
#define PVR_LAGUNA_FWIF_CCCB_CTL_SIZE		32U

/*
 * DDK 25.3 Volcanic init config flags for Laguna (BVNC 71.2.2448.1212):
 *  - BIT(4):  POW_RASCALDUST (enable-firmware-managed-spu-power = 1)
 *  - BIT(6):  FBCDC_V3_1_EN (system FBCDC v3.1+ enabled)
 *  - BIT(10): pipelined datamasters init flag
 *  - 2 << 16: CTXSWITCH_PROFILE_MEDIUM
 * Note: BIT(2) (HWPERF_EN) stays clear while no HWPerf L1 buffer is allocated.
 */
#define PVR_LAGUNA_FWIF_INICFG_POW_RASCALDUST	BIT(4)
#define PVR_LAGUNA_FWIF_INICFG_FBCDC_V3_1_EN	BIT(6)
#define PVR_LAGUNA_FWIF_INICFG_PIPELINED_DM	BIT(10)
#define PVR_LAGUNA_FWIF_INICFG_DEFAULT		(PVR_LAGUNA_FWIF_INICFG_POW_RASCALDUST | \
						 PVR_LAGUNA_FWIF_INICFG_FBCDC_V3_1_EN | \
						 PVR_LAGUNA_FWIF_INICFG_PIPELINED_DM | \
						 (2U << 16))
#define PVR_LAGUNA_FWIF_OS_INICFG_DEFAULT	0x1fU
#define PVR_LAGUNA_ACTIVE_PM_LATENCY_MS		1U
#define PVR_LAGUNA_HWPERF_BVNC_FEATURE_FLAGS	0x0003c701U
#define PVR_MALIBU_HWPERF_BVNC_FEATURE_FLAGS	0x0001c501U
#define PVR_MALIBU_HWPERF_BVNC_BLOCKS_COUNT	13U

struct pvr_laguna_hwperf_bvnc_block {
	__le16 block_id;
	__le16 num_counters;
	__le16 num_blocks;
	__le16 reserved;
} __packed;
static_assert(sizeof(struct pvr_laguna_hwperf_bvnc_block) == 8);

struct pvr_laguna_hwperf_bvnc {
	char bvnc_string[24];
	__le32 feature_flags;
	__le16 block_count;
	__le16 reserved_1e;
	struct pvr_laguna_hwperf_bvnc_block blocks[PVR_MALIBU_HWPERF_BVNC_BLOCKS_COUNT];
} __packed;
static_assert(sizeof(struct pvr_laguna_hwperf_bvnc) == 136);

/* DDK 25.3 OS-FW connection states in RGXFWIF_CONNECTION_CTL. */
#define PVR_LAGUNA_FW_CONN_OS_OFFLINE		0U
#define PVR_LAGUNA_FW_CONN_OS_READY		1U
#define PVR_LAGUNA_FW_CONN_OS_ACTIVE		2U

/* DDK 25.3 Volcanic MMU cache invalidation flags (_PrepareAndSubmitCacheCommand). */
#define PVR_LAGUNA_MMUCACHE_FLAGS_PT		0x1U
#define PVR_LAGUNA_MMUCACHE_FLAGS_PD		0x2U
#define PVR_LAGUNA_MMUCACHE_FLAGS_PC		0x4U
#define PVR_LAGUNA_MMUCACHE_FLAGS_INTERRUPT	0x4000000U

/* DDK 25.3 Volcanic Data Master IDs (matches RGXFWIF_DM). */
#define PVR_LAGUNA_DM_GP			0U
#define PVR_LAGUNA_DM_TDM			1U
#define PVR_LAGUNA_DM_GEOM			2U
#define PVR_LAGUNA_DM_3D			3U
#define PVR_LAGUNA_DM_CDM			4U
#define PVR_LAGUNA_DM_RAY			5U
#define PVR_LAGUNA_DM_MAX			9U

/* DDK 25.3 context compatibility flags. */
#define PVR_LAGUNA_CTX_COMPAT_HAS_DEFER_COUNT	BIT(1)

/* DDK 25.3 RGXFWIF_CLEANUP_TYPE (verified against RGXFWRequest*CleanUp). */
#define PVR_LAGUNA_CLEANUP_FWCOMMONCONTEXT	0U
#define PVR_LAGUNA_CLEANUP_HWRTDATA		1U
#define PVR_LAGUNA_CLEANUP_FREELIST		2U
#define PVR_LAGUNA_CLEANUP_ZSBUFFER		3U
#define PVR_LAGUNA_CLEANUP_HWRTDATA_AND_FL	4U

/* DDK 25.3 Volcanic 40-bit GPU execution heap bases passed in SYSINIT. */
#define PVR_LAGUNA_PDS_EXEC_BASE		0xDA00000000ULL
#define PVR_LAGUNA_USC_EXEC_BASE		0xE000000000ULL
#define PVR_LAGUNA_FBCDC_STATE_BASE		0xEC00000000ULL
#define PVR_LAGUNA_FBCDC_LARGE_STATE_BASE	0xEC40000000ULL
#define PVR_LAGUNA_PDS_INDIRECT_BASE		0xED00000000ULL
#define PVR_LAGUNA_TEXTURE_STATE_BASE		0xF000000000ULL

/* Laguna ARM arch-timer / GTC frequency (38.4 MHz). */
#define PVR_LAGUNA_GTC_FREQ_HZ			38400000U

/* Volcanic DXT-48-1536 (Laguna: 2 SPUs, 2 RACs) and CXTP-48-1536 (Malibu: 6 pow units, 0 RACs). */
#define PVR_LAGUNA_POW_UNITS_MASK		0x3U
#define PVR_LAGUNA_RAC_UNITS_MASK		0x3U
#define PVR_MALIBU_POW_UNITS_MASK		0x3fU
#define PVR_MALIBU_RAC_UNITS_MASK		0x0U

/* DDK 25.3 FW boot stage written to RGX_CR_SCRATCH14 (0x0870). */
#define PVR_LAGUNA_FW_BOOT_INIT_DONE		13U

/* Auxiliary FW structure sizes verified on ARM64 DDK 25.3 lga/production. */
#define PVR_LAGUNA_FWIF_ABI_29			0x29U
#define PVR_LAGUNA_FWIF_HWRINFOBUF_SIZE		2464U
#define PVR_LAGUNA_FWIF_GPU_UTIL_FW_SIZE	10256U
#define PVR_LAGUNA_FWIF_HWPERFDATA_SIZE		40U
#define PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE	40U
#define PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE_V29 24U
#define PVR_LAGUNA_FWIF_HWPERF_CTL_SIZE		4096U
#define PVR_LAGUNA_FWIF_TRACE_BUF_DWORDS	4096U

/* DDK 25.3 HWRINFOBUF layout (2464 bytes total: 16x144 B records + 9 DMs). */
#define PVR_LAGUNA_HWRINFOBUF_MAX_ENTRIES	16U
#define PVR_LAGUNA_HWRINFOBUF_COUNTER_OFF	0x900U
#define PVR_LAGUNA_HWRINFOBUF_WRITE_IDX_OFF	0x904U
#define PVR_LAGUNA_HWRINFOBUF_LOCKUP_OFF	0x910U
#define PVR_LAGUNA_HWRINFOBUF_OVERRUN_OFF	0x934U
#define PVR_LAGUNA_HWRINFOBUF_REJECTED_OFF	0x958U

struct pvr_laguna_fwif_connection_ctl {
	u32 connection_fw_state;
	u32 connection_os_state;
	u32 alive_fw_token;
	u32 alive_os_token;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_connection_ctl) == 16);

struct pvr_laguna_fwif_ccb_ctl {
	u32 write_offset;
	u32 read_offset;
	u32 wrap_mask;
	u32 reserved;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_ctl) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_ccb_ctl, read_offset) == 4);
static_assert(offsetof(struct pvr_laguna_fwif_ccb_ctl, wrap_mask) == 8);

struct pvr_laguna_fwif_osinit {
	u32 kernel_ccb_ctl;
	u32 kernel_ccb;
	u32 kernel_ccb_rtn_slots;
	u32 firmware_ccb_ctl;
	u32 firmware_ccb;
	u32 work_est_fw_ccb_ctl;
	u32 work_est_fw_ccb;
	u32 hwr_info_buf_ctl;
	u32 hwr_debug_dump_limit;
	u32 fw_os_data;
	u8 comp_checks[64];
	u8 multicore_info[8];
	u32 hwperf_data;
	u32 hwperf_runtime_cfg;
	u32 gpu_util_fw_ctl;
	u32 hwperf_ctl;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_osinit) == 128);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, fw_os_data) == 0x24);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, comp_checks) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, hwperf_data) == 0x70);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, hwperf_ctl) == 0x7c);

struct pvr_laguna_fwif_dma_addr {
	u64 dev_addr;
	u32 fw_addr;
	u32 pad_0c;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_dma_addr) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_dma_addr, fw_addr) == 8);

/* ABI 0x29 (Malibu) shrinks RGXFWIF_DMA_ADDR to 8-byte device VA only. */
struct pvr_laguna_fwif_dma_addr_v29 {
	u64 dev_addr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_dma_addr_v29) == 8);

/* DDK 25.3 FW HWPerf data header (40 bytes, RGXSetupFirmware). */
struct pvr_laguna_fwif_hwperf_data {
	u32 ridx;
	u32 widx;
	u32 wrap_count;
	u32 buf_size;
	u32 drop_count;
	u32 reserved_14[3];
	u64 filter;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwperf_data) == PVR_LAGUNA_FWIF_HWPERFDATA_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_data, buf_size) == 0x0c);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_data, filter) == 0x20);

/* DDK 25.3 FW HWPerf runtime config (40 bytes, META DMA addr at +0x18). */
struct pvr_laguna_fwif_hwperf_rtcfg {
	u64 reserved_00;
	struct pvr_laguna_fwif_dma_addr l1_buf_dma_addr;
	struct pvr_laguna_fwif_dma_addr hwperf_ctl_dma_addr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwperf_rtcfg) ==
	      PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg, l1_buf_dma_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg, hwperf_ctl_dma_addr) == 0x18);

struct pvr_laguna_fwif_hwperf_rtcfg_v29 {
	u64 reserved_00;
	struct pvr_laguna_fwif_dma_addr_v29 l1_buf_dma_addr;
	struct pvr_laguna_fwif_dma_addr_v29 hwperf_ctl_dma_addr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwperf_rtcfg_v29) ==
	      PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg_v29, l1_buf_dma_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg_v29, hwperf_ctl_dma_addr) == 0x10);

struct pvr_laguna_fwif_sysinit {
	u64 fault_phys_addr;
	u64 pds_exec_base;
	u64 usc_exec_base;
	u64 fbcdc_state_table_base;
	u64 fbcdc_large_state_table_base;
	u64 texture_heap_base;
	u64 pds_indirect_heap_base;
	u64 customer_reg_base;
	u64 uvbrm_num_regions[2];
	u32 tpu_trilinear_frac_mask[5];
	u32 pad_64;
	u32 usrm_num_regions[5];
	u32 pad_7c;
	u64 clk_ctrl0;
	u64 clk_ctrl1;
	u32 clk_ctrl2;
	u32 filter_flags;
	u32 runtime_cfg;
	u32 trace_buf_ctl;
	u32 fw_sys_data;
	u32 reg_cfg;
	u32 counter_dump_buf;
	u32 counter_dump_size_dwords;
	u32 align_checks;
	u32 initial_core_clock_speed;
	u32 initial_soc_clock_speed;
	u32 initial_active_pm_latency_ms;
	u8 firmware_started;
	u8 pad_c1[3];
	u8 remap_tables[132];
	u32 marker_val;
	u32 firmware_started_timestamp;
	struct pvr_laguna_fwif_dma_addr coremem_data_store;
	u32 firmware_perf;
	u32 pad_164;
	u8 opp_info[384];
	u32 opp_reserved;
	u32 gpio_validation_mode;
	u64 pad_2f0;
	u8 bvnc_km_feature_flags[192];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_sysinit) == 952);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, clk_ctrl0) == 0x80);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, runtime_cfg) == 0x98);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, trace_buf_ctl) == 0x9c);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, fw_sys_data) == 0xa0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, align_checks) == 0xb0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, firmware_started) == 0xc0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, marker_val) == 0x148);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, coremem_data_store) == 0x150);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, firmware_perf) == 0x160);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, opp_info) == 0x168);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, gpio_validation_mode) == 0x2ec);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, bvnc_km_feature_flags) == 0x2f8);

/* ABI 0x29 SYSINIT (Malibu): 8-byte coremem_data_store shifts sBVNC to +0x2f0. */
struct pvr_laguna_fwif_sysinit_v29 {
	u64 fault_phys_addr;
	u64 pds_exec_base;
	u64 usc_exec_base;
	u64 fbcdc_state_table_base;
	u64 fbcdc_large_state_table_base;
	u64 texture_heap_base;
	u64 pds_indirect_heap_base;
	u64 customer_reg_base;
	u64 uvbrm_num_regions[2];
	u32 tpu_trilinear_frac_mask[5];
	u32 pad_64;
	u32 usrm_num_regions[5];
	u32 pad_7c;
	u64 clk_ctrl0;
	u64 clk_ctrl1;
	u32 clk_ctrl2;
	u32 filter_flags;
	u32 runtime_cfg;
	u32 trace_buf_ctl;
	u32 fw_sys_data;
	u32 reg_cfg;
	u32 counter_dump_buf;
	u32 counter_dump_size_dwords;
	u32 align_checks;
	u32 initial_core_clock_speed;
	u32 initial_soc_clock_speed;
	u32 initial_active_pm_latency_ms;
	u8 firmware_started;
	u8 pad_c1[3];
	u8 remap_tables[132];
	u32 marker_val;
	u32 firmware_started_timestamp;
	struct pvr_laguna_fwif_dma_addr_v29 coremem_data_store;
	u32 firmware_perf;
	u32 pad_15c;
	u8 opp_info[384];
	u32 pad_2e0;
	u32 opp_count_minus_1;
	u32 pad_2e8;
	u32 gpio_validation_mode;
	u8 bvnc_km_feature_flags[200];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_sysinit_v29) == 952);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, firmware_started) ==
	      offsetof(struct pvr_laguna_fwif_sysinit, firmware_started));
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, marker_val) ==
	      offsetof(struct pvr_laguna_fwif_sysinit, marker_val));
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, firmware_started_timestamp) ==
	      offsetof(struct pvr_laguna_fwif_sysinit, firmware_started_timestamp));
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, coremem_data_store) == 0x150);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, firmware_perf) == 0x158);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, opp_info) == 0x160);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, gpio_validation_mode) == 0x2ec);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit_v29, bvnc_km_feature_flags) == 0x2f0);

struct pvr_laguna_fwif_osdata {
	u32 fw_os_config_flags;
	u8 reserved_04[0x22c];
	u32 interrupt_count;
	u32 kccb_cmds_executed;
	u32 power_sync;
	u8 reserved_23c[0x20c];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_osdata) == 1096);
static_assert(offsetof(struct pvr_laguna_fwif_osdata, interrupt_count) == 0x230);
static_assert(offsetof(struct pvr_laguna_fwif_osdata, kccb_cmds_executed) == 0x234);
static_assert(offsetof(struct pvr_laguna_fwif_osdata, power_sync) == 0x238);

#define PVR_LAGUNA_FWFAULTINFO_MAX		8U

struct pvr_laguna_fwif_fault_info {
	u64 cr_timer;
	u64 os_timer;
	u64 data;
	char assert_path[200];
	char assert_info[200];
	u32 line_num;
	u32 pad_1ac;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fault_info) == 0x1b0);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, assert_path) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, assert_info) == 0xe0);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, line_num) == 0x1a8);

struct pvr_laguna_fwif_sysdata {
	u32 config_flags;
	u32 config_flags_ext;
	u32 pow_state;
	u8 reserved_0c[0x24];
	struct pvr_laguna_fwif_fault_info fault_info[PVR_LAGUNA_FWFAULTINFO_MAX];
	u32 fw_faults;
	u32 cr_poll_addr;
	u32 cr_poll_mask;
	u8 reserved_dbc[0x2c];
	u32 hwr_state_flags;
	u8 reserved_dec[0x144];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_sysdata) == 3888);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, pow_state) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, fault_info) == 0x30);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, fw_faults) == 0xdb0);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, cr_poll_addr) == 0xdb4);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, cr_poll_mask) == 0xdb8);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, hwr_state_flags) == 0xde8);

struct pvr_laguna_fwif_runtime_cfg {
	u32 active_pm_latency_ms;
	u32 reserved_04;
	u8 active_pm_latency_persistant;
	u8 pad_09[3];
	u32 core_clock_speed;
	u32 soc_clock_speed;
	u32 pow_units_state;
	u32 rac_units_state;
	u32 reserved_1c;
	u32 hcs_deadline_ms;
	u32 wdg_period_us;
	u32 os_id_status;
	u8 reserved_2c[0x6c];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_runtime_cfg) == 152);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, core_clock_speed) == 0x0c);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, pow_units_state) == 0x14);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, hcs_deadline_ms) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, os_id_status) == 0x28);

struct pvr_laguna_fwif_tracebuf_space {
	u32 trace_pointer;
	u32 wrap_count;
	u32 trace_buffer_fw_addr;
	u32 pad_0c;
	char assert_path[200];
	char assert_info[200];
	u32 assert_line;
	u32 assert_pad;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_tracebuf_space) == 424);

struct pvr_laguna_fwif_hwr_info {
	u32 data[8];
	u64 cr_timer;
	u64 os_timer;
	u32 frame_num;
	u32 pid;
	u32 active_hwr_cmd;
	u32 hwr_number;
	u32 cr_event_status;
	u32 recovery_flags;
	u32 hwr_type;
	u32 dm;
	u32 core_id;
	u32 pad_54;
	u64 cr_timer_start;
	u32 reserved_60[6];
	char proc_name[16];
	u32 cr_0768;
	u32 cr_0648;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwr_info) == 0x90);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_event_status) == 0x40);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, recovery_flags) == 0x44);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, hwr_type) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, dm) == 0x4c);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, proc_name) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_0768) == 0x88);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_0648) == 0x8c);

struct pvr_laguna_fwif_hwrinfobuf {
	struct pvr_laguna_fwif_hwr_info hwr_info[PVR_LAGUNA_HWRINFOBUF_MAX_ENTRIES];
	u32 hwr_counter;
	u32 write_index;
	u32 dd_req;
	u32 reserved_90c;
	u32 dm_lockup_cnt[PVR_LAGUNA_DM_MAX];
	u32 dm_overrun_cnt[PVR_LAGUNA_DM_MAX];
	u32 dm_rejected_cnt[PVR_LAGUNA_DM_MAX];
	u32 reserved_97c[PVR_LAGUNA_DM_MAX];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwrinfobuf) == PVR_LAGUNA_FWIF_HWRINFOBUF_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, hwr_counter) ==
	      PVR_LAGUNA_HWRINFOBUF_COUNTER_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, write_index) ==
	      PVR_LAGUNA_HWRINFOBUF_WRITE_IDX_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_lockup_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_LOCKUP_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_overrun_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_OVERRUN_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_rejected_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_REJECTED_OFF);

/* DDK 26.1 Volcanic freelist base alignment (32 B = 8 x 4 B entries). */
#define PVR_LAGUNA_FREELIST_BASE_ALIGN_BYTES	32U
#define PVR_LAGUNA_FREELIST_ALIGNMENT		\
	((PVR_LAGUNA_FREELIST_BASE_ALIGN_BYTES / sizeof(u32)) - 1U)

/* DDK 26.1 abi=0x29 FreeListState indirect header (BO + 0x00..0x1f). */
#define PVR_LAGUNA_FREELIST_STATE_SIZE		0x20U
#define PVR_LAGUNA_FREELIST_HDR_RESERVE_BYTES	256U
#define PVR_LAGUNA_FREELIST_SLC_LINE_BYTES	128U
#define PVR_LAGUNA_FREELIST_SLC_LINE_PAGES	\
	(PVR_LAGUNA_FREELIST_SLC_LINE_BYTES / sizeof(u32))
#define PVR_LAGUNA_FREELIST_STATE_ADDR_MASK	(~0x1fULL)
#define PVR_LAGUNA_FREELIST_STATE_FLAG_MASK	0x1fULL

struct pvr_laguna_freelist_state {
	u64 current_dev_addr;
	u32 current_stack_top;
	u32 reserved_0c[5];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_freelist_state) ==
	      PVR_LAGUNA_FREELIST_STATE_SIZE);
static_assert(offsetof(struct pvr_laguna_freelist_state,
		       current_dev_addr) == 0x00);
static_assert(offsetof(struct pvr_laguna_freelist_state,
		       current_stack_top) == 0x08);
static_assert(offsetof(struct pvr_laguna_freelist_state,
		       reserved_0c) == 0x0c);

/* DDK 25.3 Volcanic RGXFWIF_FREELIST (72 bytes, verified against RGXCreateFreeList). */
struct pvr_laguna_fwif_freelist {
	u64 freelist_dev_addr;
	u64 current_dev_addr;
	u64 current_stack_top;
	u32 max_pages;
	u32 grow_pages;
	u32 current_pages;
	u32 allocated_page_count;
	u32 freelist_id;
	u32 allocated_mmu_page_count;
	u8 grow_pending;
	u8 pad_31[3];
	u32 ready_pages;
	u32 freelist_flags;
	u8 pm_global_pb;
	u8 pad_3d[3];
	u64 cleanup_state;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_freelist) == 72);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, max_pages) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, freelist_id) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, ready_pages) == 0x34);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, cleanup_state) == 0x40);

struct pvr_laguna_fwif_tracebuf {
	u32 log_type;
	u32 pad_04;
	struct pvr_laguna_fwif_tracebuf_space tracebuf;
	u32 tracebuf_size_in_dwords;
	u32 tracebuf_flags;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_tracebuf) == 440);
static_assert(offsetof(struct pvr_laguna_fwif_tracebuf, tracebuf) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_tracebuf, tracebuf_size_in_dwords) == 0x1b0);

struct pvr_laguna_kccb_cmd_kick {
	u32 context_fw_addr;
	u32 cwoff_update;
	u32 cwrap_mask_update;
	u32 num_cleanup_ctl;
	u32 cleanup_ctl[3];
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_kick) == 28);

/*
 * DDK 26.1 abi=0x29 combined TA+3D KCCB kick (113 | 0x2abc0000):
 * PVRSRVRGXKickTA3DKM packs geom_kick at +0x08..+0x23 followed by
 * frag_kick at +0x24..+0x3f.
 */
struct pvr_laguna_kccb_cmd_combined_kick {
	struct pvr_laguna_kccb_cmd_kick geom;
	struct pvr_laguna_kccb_cmd_kick frag;
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_combined_kick) == 56);
static_assert(offsetof(struct pvr_laguna_kccb_cmd_combined_kick, geom) == 0);
static_assert(offsetof(struct pvr_laguna_kccb_cmd_combined_kick, frag) == 28);

/*
 * DDK 26.1 abi=0x29 freelist grow response (RGXProcessRequestGrow, 108 | 0x2abc0000).
 */
struct pvr_laguna_kccb_cmd_freelist_gs {
	u32 freelist_fw_addr;
	u32 delta_pages;
	u32 new_pages;
	u32 ready_pages;
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_freelist_gs) == 16);

#define PVR_LAGUNA_KCCB_MAX_FL_RECONSTRUCT_V29	12U
#define PVR_LAGUNA_FWCCB_MAX_FL_RECONSTRUCT_V29	9U
#define PVR_LAGUNA_FL_RECONSTRUCT_FAIL_BIT	BIT_ULL(63)

/*
 * DDK 26.1 abi=0x29 freelist reconstruction ack (109 | 0x2abc0000).
 * RGXProcessRequestFreelistsReconstruction places count at +0x08 and up to
 * 12 u64 freelist IDs at +0x10..+0x6f within the 112-byte KCCB slot stride.
 */
struct pvr_laguna_kccb_cmd_fl_reconstruct {
	u32 freelist_count;
	u32 pad_04;
	u64 freelist_ids[PVR_LAGUNA_KCCB_MAX_FL_RECONSTRUCT_V29];
} __aligned(8);

static_assert(sizeof(struct pvr_laguna_kccb_cmd_fl_reconstruct) == 104);

struct pvr_laguna_kccb_cmd_mmucache {
	u32 cache_flags;
	u32 mmu_cache_sync_fw_addr;
	u32 mmu_cache_sync_update_value;
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_mmucache) == 12);

struct pvr_laguna_kccb_cmd_cleanup {
	u32 cleanup_type;
	u32 resource_fw_addr;
};

struct pvr_laguna_kccb_cmd_pow {
	u32 pow_type;
	u32 arg0;
	u32 arg1;
};

struct pvr_laguna_fwif_kccb_cmd {
	u32 cmd_type;
	u32 kccb_flags;
	union {
		struct pvr_laguna_kccb_cmd_kick kick;
		struct pvr_laguna_kccb_cmd_combined_kick combined_kick;
		struct pvr_laguna_kccb_cmd_freelist_gs freelist_gs;
		struct pvr_laguna_kccb_cmd_fl_reconstruct fl_reconstruct;
		struct pvr_laguna_kccb_cmd_mmucache mmucache;
		struct pvr_laguna_kccb_cmd_cleanup cleanup;
		struct pvr_laguna_kccb_cmd_pow pow;
		u8 raw[104];
	} data __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_kccb_cmd) == PVR_LAGUNA_KCCB_SLOT_STRIDE);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) == 8);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_kick) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_combined_kick) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_freelist_gs) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_fl_reconstruct) <= PVR_LAGUNA_KCCB_SLOT_STRIDE);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_mmucache) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_cleanup) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) +
	      sizeof(struct pvr_laguna_kccb_cmd_pow) <= PVR_LAGUNA_KCCB_CMD_SIZE_V29);

struct pvr_laguna_fwif_fwccb_zsbuf {
	u32 zs_buffer_id;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_fl_grow {
	u64 freelist_id;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_fl_grow) == 8);

struct pvr_laguna_fwif_fwccb_fl_reconstruct {
	u32 freelist_count;
	u32 pad_04;
	u64 freelist_ids[PVR_LAGUNA_FWCCB_MAX_FL_RECONSTRUCT_V29];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_fl_reconstruct) == 80);

struct pvr_laguna_fwif_fwccb_ctx_reset {
	u32 server_common_context_id;
	u32 reset_reason;
	u32 dm;
	u32 reset_job_ref;
	u32 flags;
	u32 pad_14;
	u64 pc_address;
	u64 mmu_status[2];
} __aligned(8);

struct pvr_laguna_fwif_fwccb_update_stats {
	u32 element_to_update;
	s32 adjustment_value;
	u32 pid_owner;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_coreclk {
	u32 core_clk_rate;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_fw_pf {
	u64 fw_fault_addr;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_cmd {
	u32 cmd_type;
	u32 fwccb_flags;
	union {
		struct pvr_laguna_fwif_fwccb_zsbuf zsbuf;
		struct pvr_laguna_fwif_fwccb_fl_grow fl_grow;
		struct pvr_laguna_fwif_fwccb_fl_reconstruct fl_reconstruct;
		struct pvr_laguna_fwif_fwccb_ctx_reset ctx_reset;
		struct pvr_laguna_fwif_fwccb_update_stats update_stats;
		struct pvr_laguna_fwif_fwccb_coreclk coreclk;
		struct pvr_laguna_fwif_fwccb_fw_pf fw_pf;
		u8 raw[104];
	} data __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_cmd) == PVR_LAGUNA_FWCCB_SLOT_STRIDE);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_cmd, data) == 8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_cmd) >= PVR_LAGUNA_FWCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_cmd, data) +
	      sizeof(struct pvr_laguna_fwif_fwccb_fl_grow) <= PVR_LAGUNA_FWCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_cmd, data) +
	      sizeof(struct pvr_laguna_fwif_fwccb_fl_reconstruct) <= PVR_LAGUNA_FWCCB_CMD_SIZE_V29);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_cmd, data) +
	      sizeof(struct pvr_laguna_fwif_fwccb_ctx_reset) <= PVR_LAGUNA_FWCCB_CMD_SIZE_V29);

/* DDK 25.3 Volcanic RGXFWIF_FWMEMCONTEXT (DUAL_MEMCTX enabled on 71.2.2448.1212). */
struct pvr_laguna_fwif_fwmemcontext {
	u64 pc_dev_paddr;
	u32 page_cat_base_reg_set;
	u32 breakpoint_addr;
	u32 bp_handler_addr;
	u32 breakpoint_ctl;
	u64 fbc_state_id_mask;
	u64 spill_addr;
	u32 fw_mem_ctx_flags;
	u8 cross_dm_wait_sync_update[PVR_LAGUNA_DM_MAX];
	u8 pad_35[3];
	u64 pc_pm_dev_paddr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwmemcontext) == 64);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, page_cat_base_reg_set) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, fbc_state_id_mask) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, fw_mem_ctx_flags) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, pc_pm_dev_paddr) == 0x38);

/* DDK 25.3 Volcanic RGXFWIF_COMPUTECTX_STATE. */
struct pvr_laguna_fwif_computectx_state {
	u32 ctx_state_flags;
	u32 pad_04;
	u64 enabled_units_mask;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_computectx_state) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_computectx_state, enabled_units_mask) == 0x08);

/* DDK 25.3 Volcanic RGXFWIF_CDM_REGISTERS_CSWITCH (SUPPORT_TRUSTED_DEVICE). */
struct pvr_laguna_fwif_cdm_regs_cswitch {
	u64 cdm_context_pds0;
	u64 cdm_context_pds1;
	u64 cdm_terminate_pds;
	u64 cdm_terminate_pds1;
	u64 cdm_resume_pds0;
	u64 cdm_context_pds0_b;
	u64 cdm_resume_pds0_b;
	u64 cdm_context_secure_pds0;
	u64 cdm_context_secure_pds0_b;
	u64 cdm_resume_secure_pds0;
	u64 cdm_resume_secure_pds0_b;
	u64 reserved_58;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs_cswitch) == 96);

/*
 * DDK 26.1 abi=0x29 TA/3D static render context state & suspend state layouts
 * (PVRSRVRGXCreateRenderContextKM copies <=248 B geom state to +0xe8 and
 * <=120 B frag state to +480+0xe8; _CreateTAContext allocates 64 B;
 * _Create3DContext allocates 16 + num_spus * num_pbes_per_spu * 16 B).
 */
struct pvr_laguna_fwif_geom_regs_cswitch {
	u64 vdm_context_state_base_addr;
	u64 vdm_context_state_resume_addr;
	u64 ta_context_state_base_addr;
	struct {
		u64 vdm_context_store_task0;
		u64 vdm_context_store_task1;
		u64 vdm_context_store_task2;
		u64 vdm_context_resume_task0;
		u64 vdm_context_resume_task1;
		u64 vdm_context_resume_task2;
		u64 vdm_context_store_task3;
		u64 vdm_context_store_task4;
		u64 vdm_context_resume_task3;
		u64 vdm_context_resume_task4;
	} geom_state[2];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_geom_regs_cswitch) == 184);
static_assert(sizeof(struct pvr_laguna_fwif_geom_regs_cswitch) <= 248);

/*
 * DDK 26.1 abi=0x29 Volcanic GEOM context-switch layout (248 B / 0xf8),
 * verified against freesilicon/mesa pvr_srv_job_render.h and pvrsrvkm
 * PVRSRVRGXCreateRenderContextKM.
 */
#define PVR_VOLCANIC_CTX_DATA_GEOM_SIZE		248U
#define PVR_VOLCANIC_FRAG_CTX_IPP_STATE_OFF	0x08U
#define PVR_VOLCANIC_DCE_SHADER_STAGE_AUX_FLAG	BIT_ULL(50)

struct pvr_volcanic_geom_cswitch_rt_state {
	u64 store_task0[3];
	u64 store_task1[3];
	u64 store_stream_out;
	u64 resume_task0[3];
	u64 resume_task1[3];
	u64 resume_stream_out;
} __aligned(8);
static_assert(sizeof(struct pvr_volcanic_geom_cswitch_rt_state) == 0x70);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_rt_state,
		       store_task1) == 0x18);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_rt_state,
		       store_stream_out) == 0x30);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_rt_state,
		       resume_task0) == 0x38);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_rt_state,
		       resume_task1) == 0x50);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_rt_state,
		       resume_stream_out) == 0x68);

struct pvr_volcanic_geom_cswitch_data {
	u64 reserved_00;
	u64 dce_context_state_base_addr;
	u64 ta_context_state_base_addr;
	struct pvr_volcanic_geom_cswitch_rt_state rt_state[2];
} __aligned(8);
static_assert(sizeof(struct pvr_volcanic_geom_cswitch_data) ==
	      PVR_VOLCANIC_CTX_DATA_GEOM_SIZE);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_data,
		       dce_context_state_base_addr) == 0x08);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_data,
		       ta_context_state_base_addr) == 0x10);
static_assert(offsetof(struct pvr_volcanic_geom_cswitch_data,
		       rt_state) == 0x18);

struct pvr_laguna_fwif_geomctx_state_v29 {
	u64 vdm_call_stack_pointer;
	u64 vdm_call_stack_pointer_init;
	u64 vbs_so_prim[2];
	u32 geom_current_idx;
	u32 pad_24[7];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_geomctx_state_v29) == 64);
static_assert(offsetof(struct pvr_laguna_fwif_geomctx_state_v29,
		       vdm_call_stack_pointer_init) == 0x08);

#define PVR_LAGUNA_3D_CTX_STATE_HDR_SIZE	16U
#define PVR_LAGUNA_3D_CTX_STATE_ENTRY_SIZE	16U
#define PVR_LAGUNA_3D_CTX_STATE_MAX_PBES	24U

struct pvr_laguna_fwif_3d_ctx_state_hdr_v29 {
	u32 pm_deallocated_mask_status;
	u32 dm_pds_mtilefree_status;
	u32 ctx_state_flags;
	u32 pad_0c;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_3d_ctx_state_hdr_v29) ==
	      PVR_LAGUNA_3D_CTX_STATE_HDR_SIZE);

/*
 * DDK 26.1 abi=0x29 RGXFWIF_HWRTDATA (256 bytes, RGXCreateHWRTDataSet).
 * Flags at +0x6c, RTA control at +0x78, VHeap at +0x98, cleanup_ctl at +0xc0.
 */
#define PVR_LAGUNA_HWRTDATA_FLAG_HAS_LAST_GEOM	BIT(2)
#define PVR_LAGUNA_HWRTDATA_FLAG_RECONSTRUCTED	BIT(11)
#define PVR_LAGUNA_HWRTDATA_FLAG_V29_INIT	BIT(12)
#define PVR_LAGUNA_HWRTDATA_CLEANUP_OFFSET_V29	0xc0U

struct pvr_laguna_fwif_rta_ctl_v29 {
	u32 render_target_index;
	u32 current_render_target;
	u32 valid_render_targets_fw_addr;
	u32 rta_num_partial_renders_fw_addr;
	u32 active_render_targets;
	u32 max_rts;
} __aligned(4);
static_assert(sizeof(struct pvr_laguna_fwif_rta_ctl_v29) == 24);
static_assert(offsetof(struct pvr_laguna_fwif_rta_ctl_v29,
		       valid_render_targets_fw_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_rta_ctl_v29,
		       rta_num_partial_renders_fw_addr) == 0x0c);
static_assert(offsetof(struct pvr_laguna_fwif_rta_ctl_v29,
		       active_render_targets) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_rta_ctl_v29, max_rts) == 0x14);

/* DDK 26.1 abi=0x29 MListAndState / PMRenderStateBuffer indirect header. */
#define PVR_LAGUNA_PM_RENDER_STATE_SLICE_SIZE	0xb8U
#define PVR_LAGUNA_PM_RENDER_STATE_STRIDE	0x100U
#define PVR_LAGUNA_PM_RENDER_STATE_ALIGN_BYTES	128U
#define PVR_LAGUNA_PM_RENDER_STATE_MLIST_MASK	(~0x1fULL)
#define PVR_LAGUNA_PM_RENDER_STATE_AUX_PM_MASK	(~0x0fULL)
/* DDK 26.1 ValidatePMAddrs(): upper bound (addr >> 37) < 5. */
#define PVR_LAGUNA_PM_VA_LIMIT			(5ULL << 37)
#define PVR_LAGUNA_PM_MLIST_ALIGN_BYTES		32U
/* DDK 26.1 RGXCalcMListSize() aligns MList allocations to 4 KiB minimum. */
#define PVR_LAGUNA_PM_MLIST_MIN_SIZE		4096U
#define PVR_LAGUNA_TAIL_PTRS_ALIGN_BYTES	16U
#define PVR_LAGUNA_VHEAP_TABLE_ALIGN_BYTES	16U

struct pvr_laguna_pm_render_state {
	u64 reserved_00;
	u64 mlist_dev_addr;
	u64 reserved_10;
	u64 aux_pm_dev_addr;
	u8 state[0x98];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_pm_render_state) ==
	      PVR_LAGUNA_PM_RENDER_STATE_SLICE_SIZE);
static_assert(offsetof(struct pvr_laguna_pm_render_state,
		       mlist_dev_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_pm_render_state,
		       aux_pm_dev_addr) == 0x18);
static_assert(offsetof(struct pvr_laguna_pm_render_state,
		       state) == 0x20);

struct pvr_laguna_fwif_hwrtdata_v29 {
	u64 pm_state[10];
	/* Indirect PMRenderStateBuffer (MListAndState) slice GPU VA on abi=0x29. */
	u64 pm_mlist_dev_addr;
	u32 freelists_fw_addr[2];
	u32 freelist_hwr_snapshot[2];
	u8 geom_caches_need_zeroing;
	u8 pad_69[3];
	u32 hwrt_data_flags;
	u32 state;
	u32 pad_74;
	struct pvr_laguna_fwif_rta_ctl_v29 rta_ctl;
	u32 owner_geom_not_used_by_host;
	u32 pad_94;
	u64 tail_ptrs_dev_addr;
	u8 pad_a0[32];
	struct rogue_fwif_cleanup_ctl cleanup_state __aligned(64);
	u8 pad_c8[56];
} __aligned(64);
static_assert(sizeof(struct pvr_laguna_fwif_hwrtdata_v29) == 256);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, pm_mlist_dev_addr) == 0x50);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, freelists_fw_addr) == 0x58);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, freelist_hwr_snapshot) == 0x60);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, geom_caches_need_zeroing) == 0x68);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, hwrt_data_flags) == 0x6c);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, state) == 0x70);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, rta_ctl) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, tail_ptrs_dev_addr) == 0x98);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata_v29, cleanup_state) ==
	      PVR_LAGUNA_HWRTDATA_CLEANUP_OFFSET_V29);

/*
 * DDK 26.1 abi=0x29 GEOM (CMDTA), FRAG (CMD3D), and TQ_3D (CMDTQ_3D) payloads.
 * First 16 bytes of CMDTA/CMD3D match PVRSRVRGXKickTA3DKM cmd_shared:
 *   +0x00 frame_num, +0x04 hwrt_data_fw_addr, +0x08/+0x0c pr_buffer[0..1].
 * Note: DDK 26.1 pvrsrvkm forwards command payloads opaquely through
 * RGXCmdHelperInitCmdCCB, so the static_assert() checks below lock the current
 * driver-side wire layout against accidental drift pending Gate-2 FW proof.
 */
struct pvr_laguna_fwif_geom_regs {
	u64 vdm_ctrl_stream_base;
	u64 tpu_border_colour_table;
	u64 vdm_draw_indirect0;
	u32 vdm_draw_indirect1;
	u32 ppp_ctrl;
	u32 te_psg;
	u32 tpu;
	u32 vdm_context_resume_task0_size;
	u32 vdm_context_resume_task3_size;
	u32 view_idx;
	u32 pds_coeff_free_prog;
	u32 padding;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_geom_regs) == 64);

struct pvr_laguna_fwif_cmd_geom {
	struct rogue_fwif_cmd_geom_frag_shared cmd_shared;
	struct pvr_laguna_fwif_geom_regs regs __aligned(8);
	u32 flags __aligned(8);
	struct rogue_fwif_ufo partial_render_geom_frag_fence;
	u64 te_psgregion_addr __aligned(8);
	u32 brn61484_66333_live_rt;
	u32 padding;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_geom) == 112);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom, cmd_shared) == 0);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom, regs) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom, flags) == 0x50);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom,
		       partial_render_geom_frag_fence) == 0x54);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom,
		       te_psgregion_addr) == 0x60);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_geom,
		       brn61484_66333_live_rt) == 0x68);
static_assert(sizeof(struct rogue_fwif_cmd_geom_frag_shared) == 16);

struct pvr_laguna_fwif_frag_regs {
	u32 usc_pixel_output_ctrl;
	u32 usc_clear_register[8];
	u32 isp_bgobjdepth;
	u32 isp_bgobjvals;
	u32 isp_aa;
	u32 isp_xtp_pipe_enable;
	u32 isp_ctl;
	u32 tpu;
	u32 event_pixel_pds_info;
	u32 pixel_phantom;
	u32 view_idx;
	u32 event_pixel_pds_data;
	u32 brn65101_event_pixel_pds_data;
	u32 isp_oclqry_stride;
	u32 isp_zls_pixels;
	u32 rgx_cr_blackpearl_fix;
	u32 pad_5c;
	u64 isp_scissor_base;
	u64 isp_dbias_base;
	u64 isp_oclqry_base;
	u64 isp_zlsctl;
	u64 isp_zload_store_base;
	u64 isp_stencil_load_store_base;
	u64 fb_cdc_zls;
	u64 pbe_word[8][3];
	u64 tpu_border_colour_table;
	u64 pds_bgnd[3];
	u64 pds_bgnd_brn65101[3];
	u64 pds_pr_bgnd[3];
	u64 isp_dummy_stencil_store_base;
	u64 isp_dummy_depth_store_base;
	u32 rgnhdr_single_rt_size;
	u32 rgnhdr_scratch_offset;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_frag_regs) == 448);
static_assert(offsetof(struct pvr_laguna_fwif_frag_regs, pbe_word) == 0x98);
static_assert(offsetof(struct pvr_laguna_fwif_frag_regs, pds_bgnd) == 0x160);
static_assert(offsetof(struct pvr_laguna_fwif_frag_regs, pds_pr_bgnd) == 0x190);

struct pvr_laguna_fwif_cmd_frag {
	struct rogue_fwif_cmd_geom_frag_shared cmd_shared __aligned(8);
	struct pvr_laguna_fwif_frag_regs regs __aligned(8);
	u32 flags;
	u32 zls_stride;
	u32 sls_stride;
	u32 pad_cmd;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_frag) == 480);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_frag, cmd_shared) == 0);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_frag, regs) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_frag, flags) == 0x1d0);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_frag, zls_stride) == 0x1d4);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_frag, sls_stride) == 0x1d8);

/*
 * Volcanic DDK 25.3+ / 26.1 abi=0x29 CMDTA (176 B) and BVNC 70.x CMD3D (536 B)
 * wire layouts, cross-checked against freesilicon/mesa pvr_srv_job_render.h.
 */
#define PVR_VOLCANIC_CMD_3D_70_BVNC_B		70U

#define PVR_VOLCANIC_TAFLAG_FIRSTKICK		BIT(0)
#define PVR_VOLCANIC_TAFLAG_LASTKICK		BIT(1)
#define PVR_VOLCANIC_CMDTA_DCE_DESC1_DEFAULT	0x3b9ed528ULL
#define PVR_VOLCANIC_CMDTA_CTRL_FLAGS_DEFAULT	(BIT(1) | BIT(9))

#define PVR_VOLCANIC_3DFLAG_GETVISRESULTS	BIT(5)
#define PVR_VOLCANIC_3DFLAG_DEPTHBUFFER		BIT(7)
#define PVR_VOLCANIC_3DFLAG_STENCILBUFFER	BIT(8)
#define PVR_VOLCANIC_3DFLAG_DISABLE_PIXELMERGE	BIT(15)
#define PVR_VOLCANIC_3DFLAG_SCRATCHBUFFER	BIT(19)
#define PVR_VOLCANIC_3DFLAG_PREVENT_CDM_OVERLAP	BIT(26)
#define PVR_VOLCANIC_3D_ISP_CTL_BASE_MASK	0x00784000U

#define PVR_VOLCANIC_YUV_CSC_BORDER_OFFSET	(0x80ULL >> 2)
#define PVR_VOLCANIC_DEFAULT_MULTISAMPLE_CTL	0x88ULL

struct pvr_volcanic_fwif_cmd_ta {
	struct rogue_fwif_cmd_geom_frag_shared cmd_shared __aligned(8);
	u64 rgn_header_dev_addr;
	u64 dce_resident_desc0;
	u64 dce_resident_desc1;
	u64 vheap_table_dev_addr;
	u64 rtc_dev_addr;
	u64 tpu_border_colour_table;
	u64 tpu_yuv_csc;
	u64 ppp_scissor_base;
	u64 ppp_dbias_base;
	u64 usc_shared_alloc_0;
	u64 usc_shared_alloc_1;
	u64 ppp_multisample_ctl;
	u32 dce_ctrl;
	u32 ta_ctrl_flags;
	u32 first_and_last_kick;
	u32 render_target_index_0;
	u32 render_target_index_1;
	u32 screen_pixel_max;
	u32 te_rgn_tpc_stride;
	u32 te_aa;
	u32 flags;
	u32 pr_ctrl[3];
	u32 pr_fence_ufo_fw_addr;
	u32 pr_fence_value;
	u64 tail_meta;
} __aligned(8);
static_assert(sizeof(struct pvr_volcanic_fwif_cmd_ta) == 176);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, cmd_shared) == 0x00);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       rgn_header_dev_addr) == 0x10);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       dce_resident_desc0) == 0x18);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       dce_resident_desc1) == 0x20);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       vheap_table_dev_addr) == 0x28);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, rtc_dev_addr) == 0x30);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       tpu_border_colour_table) == 0x38);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, tpu_yuv_csc) == 0x40);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       ppp_scissor_base) == 0x48);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       ppp_dbias_base) == 0x50);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       ppp_multisample_ctl) == 0x68);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, dce_ctrl) == 0x70);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       ta_ctrl_flags) == 0x74);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       first_and_last_kick) == 0x78);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       render_target_index_0) == 0x7c);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       render_target_index_1) == 0x80);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       screen_pixel_max) == 0x84);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       te_rgn_tpc_stride) == 0x88);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, te_aa) == 0x8c);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, flags) == 0x90);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, pr_ctrl) == 0x94);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       pr_fence_ufo_fw_addr) == 0xa0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta,
		       pr_fence_value) == 0xa4);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_ta, tail_meta) == 0xa8);

/* Volcanic C-Series (BVNC 70.x, single-pipe 3D command, 536 B). */
struct pvr_volcanic_fwif_cmd_3d_70 {
	struct rogue_fwif_cmd_geom_frag_shared cmd_shared __aligned(8);
	u32 usc_pixel_output_ctrl;
	u32 usc_clear_register[8];
	u32 isp_bgobjdepth;
	u32 isp_bgobjvals;
	u32 isp_msaa_mode;
	u32 isp_xtp_pipe_enable;
	u32 isp_ctl;
	u32 event_pixel_pds_data;
	u32 render_target_index;
	u32 reserved_50;
	u32 isp_zlsctl;
	u32 isp_oclqry_stride;
	u32 isp_screen;
	u32 isp_rgn_stride;
	u32 isp_merge_lower_x;
	u32 isp_merge_lower_y;
	u32 isp_merge_upper_x;
	u32 isp_merge_upper_y;
	u32 isp_merge_scale_x;
	u32 isp_merge_scale_y;
	u32 reserved_7c;
	u64 pm_region_slot_base;
	u64 isp_scissor_base;
	u64 isp_dbias_base;
	u64 isp_oclqry_base;
	u64 isp_zload_base;
	u64 isp_zstore_base;
	u64 isp_sload_base;
	u64 isp_sstore_base;
	u64 zls_ext[4];
	u64 pbe_word[8][3];
	u64 tpu_border_colour_table;
	u64 tpu_yuv_csc;
	u64 pds_bgnd[3];
	u64 pds_pr_bgnd[3];
	u64 isp_multisample_ctl;
	u64 reserved_1e8;
	u32 flags;
	u32 zls_z_stride;
	u32 zls_s_stride;
	u32 reserved_1fc;
	u32 usc_task_throttle[2];
	u32 max_deadline_ms;
	u32 reserved_20c;
	u64 context_state_3d_aux_addr;
} __aligned(8);
static_assert(sizeof(struct pvr_volcanic_fwif_cmd_3d_70) == 536);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, cmd_shared) == 0x00);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       usc_pixel_output_ctrl) == 0x10);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_msaa_mode) == 0x3c);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_xtp_pipe_enable) == 0x40);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, isp_ctl) == 0x44);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       event_pixel_pds_data) == 0x48);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       render_target_index) == 0x4c);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, isp_zlsctl) == 0x54);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_oclqry_stride) == 0x58);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, isp_screen) == 0x5c);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_rgn_stride) == 0x60);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       pm_region_slot_base) == 0x80);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_scissor_base) == 0x88);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_dbias_base) == 0x90);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_oclqry_base) == 0x98);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_zload_base) == 0xa0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_sload_base) == 0xb0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, zls_ext) == 0xc0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, pbe_word) == 0xe0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       tpu_border_colour_table) == 0x1a0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       tpu_yuv_csc) == 0x1a8);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, pds_bgnd) == 0x1b0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       pds_pr_bgnd) == 0x1c8);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       isp_multisample_ctl) == 0x1e0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70, flags) == 0x1f0);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       zls_z_stride) == 0x1f4);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       zls_s_stride) == 0x1f8);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       usc_task_throttle) == 0x200);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       max_deadline_ms) == 0x208);
static_assert(offsetof(struct pvr_volcanic_fwif_cmd_3d_70,
		       context_state_3d_aux_addr) == 0x210);

struct pvr_laguna_fwif_transfer_regs {
	u32 isp_bgobjvals;
	u32 usc_pixel_output_ctrl;
	u32 usc_clear_register[4];
	u32 isp_mtile_size;
	u32 isp_render_origin;
	u32 isp_ctl;
	u32 isp_xtp_pipe_enable;
	u32 isp_aa;
	u32 event_pixel_pds_info;
	u32 event_pixel_pds_code;
	u32 event_pixel_pds_data;
	u32 isp_render;
	u32 isp_rgn;
	u32 frag_screen;
	u32 pad_44;
	u64 pds_bgnd0_base;
	u64 pds_bgnd1_base;
	u64 pds_bgnd3_sizeinfo;
	u64 isp_mtile_base;
	u64 pbe_wordx_mrty[9];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_transfer_regs) == 176);
static_assert(offsetof(struct pvr_laguna_fwif_transfer_regs,
		       pds_bgnd0_base) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_transfer_regs,
		       pbe_wordx_mrty) == 0x68);

struct pvr_laguna_fwif_cmd_transfer {
	struct rogue_fwif_cmd_common common __aligned(8);
	u32 pad_04;
	struct pvr_laguna_fwif_transfer_regs regs __aligned(8);
	u32 flags;
	u32 pad_cmd;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_transfer) == 192);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_transfer, common) == 0);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_transfer, regs) == 8);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_transfer, flags) == 0xb8);

/* DDK 25.3 Volcanic RGXFWIF_FWCOMMONCONTEXT (488 bytes on lga/production). */
struct pvr_laguna_fwif_fwcommoncontext {
	u32 cccb_ctl_fw_addr;
	u32 cccb_fw_addr;
	struct pvr_laguna_fwif_dma_addr ccb_meta_dma_addr;
	u32 context_state_fw_addr;
	u32 fw_com_ctx_flags;
	s32 priority;
	u32 priority_seq_num;
	u32 rf_cmd_fw_addr;
	u32 compat_flags;
	s32 stats_num_stores;
	u32 pad_34;
	u32 buf_stalled_node[2];
	u64 cbuf_queue_ctrl_addr;
	u64 robustness_address;
	u32 max_deadline_ms;
	u8 read_offset_needs_reset;
	u8 pad_55[3];
	u32 waiting_node[2];
	u32 run_node[2];
	u32 last_failed_ufo[2];
	u32 fw_mem_context_fw_addr;
	u32 server_common_context_id;
	u32 pid;
	u32 pipelined_kicks;
	char proc_name[16];
	u32 defer_count;
	u8 cancel_and_flags[0x44];
	u32 uid;
	u32 cross_dm_update_cmd_offset;
	u32 cross_dm_task_cmd_offset;
	u32 work_est_ccb_submitted;
	u32 dm;
	u32 unpause_dm;
	union {
		struct {
			struct pvr_laguna_fwif_cdm_regs_cswitch ctxswitch_regs;
			u32 wgp_checksum[8];
		} comp;
		struct {
			struct pvr_laguna_fwif_geom_regs_cswitch ctxswitch_regs;
		} geom;
		u8 raw[248];
	} dm_specific __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwcommoncontext) == 488);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, cccb_fw_addr) == 0x04);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, context_state_fw_addr) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, priority) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, rf_cmd_fw_addr) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, compat_flags) == 0x2c);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, robustness_address) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, max_deadline_ms) == 0x50);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, run_node) == 0x60);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, fw_mem_context_fw_addr) == 0x70);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, server_common_context_id) == 0x74);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, pid) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, proc_name) == 0x80);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, uid) == 0xd8);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, dm) == 0xe8);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, dm_specific.comp.ctxswitch_regs) ==
	      0xf0);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, dm_specific.geom.ctxswitch_regs) ==
	      0xf0);

struct pvr_laguna_fwif_fwcomputecontext {
	struct pvr_laguna_fwif_fwcommoncontext cdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwcomputecontext) == 488);

struct pvr_laguna_fwif_fwrendercontext {
	struct pvr_laguna_fwif_fwcommoncontext geom_context;
	struct pvr_laguna_fwif_fwcommoncontext frag_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwrendercontext) == 976);
static_assert(offsetof(struct pvr_laguna_fwif_fwrendercontext, frag_context) == 488);

struct pvr_laguna_fwif_fwtransfercontext {
	struct pvr_laguna_fwif_fwcommoncontext tdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwtransfercontext) == 488);

/* ABI 0x29 RGXFWIF_FWCOMMONCONTEXT (480 bytes on Malibu). */
struct pvr_laguna_fwif_fwcommoncontext_v29 {
	u32 cccb_ctl_fw_addr;
	u32 cccb_fw_addr;
	struct pvr_laguna_fwif_dma_addr_v29 ccb_meta_dma_addr;
	u32 context_state_fw_addr;
	u32 fw_com_ctx_flags;
	s32 priority;
	u32 priority_seq_num;
	u32 rf_cmd_fw_addr;
	u32 compat_flags;
	s32 stats_num_stores;
	u32 pad_2c;
	u32 buf_stalled_node[2];
	u64 cbuf_queue_ctrl_addr;
	u64 robustness_address;
	u32 max_deadline_ms;
	u8 read_offset_needs_reset;
	u8 pad_4d[3];
	u32 waiting_node[2];
	u32 run_node[2];
	u32 last_failed_ufo[2];
	u32 fw_mem_context_fw_addr;
	u32 server_common_context_id;
	u32 pid;
	u32 pipelined_kicks;
	char proc_name[16];
	u32 defer_count;
	u8 cancel_and_flags[0x44];
	u32 uid;
	u32 cross_dm_update_cmd_offset;
	u32 cross_dm_task_cmd_offset;
	u32 work_est_ccb_submitted;
	u32 dm;
	u32 unpause_dm;
	union {
		struct {
			struct pvr_laguna_fwif_cdm_regs_cswitch ctxswitch_regs;
			u32 wgp_checksum[8];
		} comp;
		struct {
			struct pvr_laguna_fwif_geom_regs_cswitch ctxswitch_regs;
		} geom;
		u8 raw[248];
	} dm_specific __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwcommoncontext_v29) == 480);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, context_state_fw_addr) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, robustness_address) == 0x40);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, fw_mem_context_fw_addr) == 0x68);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, proc_name) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, uid) == 0xd0);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29, dm) == 0xe0);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29,
		       dm_specific.comp.ctxswitch_regs) == 0xe8);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext_v29,
		       dm_specific.geom.ctxswitch_regs) == 0xe8);

struct pvr_laguna_fwif_fwcomputecontext_v29 {
	struct pvr_laguna_fwif_fwcommoncontext_v29 cdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwcomputecontext_v29) == 480);

struct pvr_laguna_fwif_fwrendercontext_v29 {
	struct pvr_laguna_fwif_fwcommoncontext_v29 geom_context;
	struct pvr_laguna_fwif_fwcommoncontext_v29 frag_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwrendercontext_v29) == 960);
static_assert(offsetof(struct pvr_laguna_fwif_fwrendercontext_v29, frag_context) == 480);

struct pvr_laguna_fwif_fwtransfercontext_v29 {
	struct pvr_laguna_fwif_fwcommoncontext_v29 tdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwtransfercontext_v29) == 480);

/* DDK 25.3 KM alignment check table (28 KM values + UM placeholder). */
#define PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT	28U
#define PVR_LAGUNA_ALIGN_CHECKS_UM_MAX		128U
#define PVR_LAGUNA_ALIGN_CHECKS_TOTAL_SIZE \
	((PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT + PVR_LAGUNA_ALIGN_CHECKS_UM_MAX + 2U) * sizeof(u32))

#endif /* PVR_LAGUNA_FWIF_H */
