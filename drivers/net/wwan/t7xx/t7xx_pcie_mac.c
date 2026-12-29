// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Moises Veleta <moises.veleta@intel.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 *
 * Contributors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Chiranjeevi Rapolu <chiranjeevi.rapolu@intel.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 */

#include <linux/bits.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/limits.h>
#include <linux/pci.h>
#include <linux/string.h>
#include <linux/types.h>

#include "t7xx_pci.h"
#include "t7xx_pcie_mac.h"
#include "t7xx_reg.h"

#define T7XX_PCIE_REG_BAR		2
#define T7XX_PCIE_REG_PORT		ATR_SRC_PCI_WIN0
#define T7XX_PCIE_REG_TABLE_NUM		0
#define T7XX_PCIE_REG_TRSL_PORT		ATR_DST_AXIM_0

#define T7XX_PCIE_DEV_DMA_PORT_START	ATR_SRC_AXIS_0
#define T7XX_PCIE_DEV_DMA_PORT_END	ATR_SRC_AXIS_2
#define T7XX_PCIE_DEV_DMA_TABLE_NUM	0
#define T7XX_PCIE_DEV_DMA_TRSL_ADDR	0
#define T7XX_PCIE_DEV_DMA_SRC_ADDR	0
#define T7XX_PCIE_DEV_DMA_TRANSPARENT	1
#define T7XX_PCIE_DEV_DMA_SIZE		0
#define T7XX_ATR_WRITE_RETRIES		3
#define T7XX_ATR_WRITE_RETRY_US		10

enum t7xx_atr_src_port {
	ATR_SRC_PCI_WIN0,
	ATR_SRC_PCI_WIN1,
	ATR_SRC_AXIS_0,
	ATR_SRC_AXIS_1,
	ATR_SRC_AXIS_2,
	ATR_SRC_AXIS_3,
};

enum t7xx_atr_dst_port {
	ATR_DST_PCI_TRX,
	ATR_DST_PCI_CONFIG,
	ATR_DST_AXIM_0 = 4,
	ATR_DST_AXIM_1,
	ATR_DST_AXIM_2,
	ATR_DST_AXIM_3,
};

struct t7xx_atr_config {
	u64			src_addr;
	u64			trsl_addr;
	u64			size;
	u32			port;
	u32			table;
	enum t7xx_atr_dst_port	trsl_id;
	u32			transparent;
};

static int t7xx_pcie_mac_atr_write32_retry(struct t7xx_pci_dev *t7xx_dev,
					   void __iomem *reg, u32 val)
{
	unsigned int attempt;
	u32 readback = 0;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return -ENODEV;

	for (attempt = 0; attempt <= T7XX_ATR_WRITE_RETRIES; attempt++) {
		iowrite32(val, reg);
		readback = ioread32(reg);
		if (readback == val)
			return 0;

		if (!t7xx_pci_check_mmio_u32(t7xx_dev, readback))
			return -ENODEV;

		if (attempt < T7XX_ATR_WRITE_RETRIES) {
			atomic_inc(&t7xx_dev->atr_write_retries);
			udelay(T7XX_ATR_WRITE_RETRY_US);
		}
	}

	atomic_inc(&t7xx_dev->atr_write_failures);
	dev_warn_ratelimited(&t7xx_dev->pdev->dev,
			     "ATR 32-bit write verify failed (wrote=0x%08x read=0x%08x)\n",
			     val, readback);
	return -EIO;
}

static int t7xx_pcie_mac_atr_write64_retry(struct t7xx_pci_dev *t7xx_dev,
					   void __iomem *reg, u64 val)
{
	unsigned int attempt;
	u64 readback = 0;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return -ENODEV;

	for (attempt = 0; attempt <= T7XX_ATR_WRITE_RETRIES; attempt++) {
		iowrite64_lo_hi(val, reg);
		readback = ioread64_lo_hi(reg);
		if (readback == val)
			return 0;

		if (readback == U64_MAX &&
		    !t7xx_pci_check_mmio_u32(t7xx_dev, U32_MAX))
			return -ENODEV;

		if (attempt < T7XX_ATR_WRITE_RETRIES) {
			atomic_inc(&t7xx_dev->atr_write_retries);
			udelay(T7XX_ATR_WRITE_RETRY_US);
		}
	}

	atomic_inc(&t7xx_dev->atr_write_failures);
	dev_warn_ratelimited(&t7xx_dev->pdev->dev,
			     "ATR 64-bit write verify failed (wrote=0x%016llx read=0x%016llx)\n",
			     val, readback);
	return -EIO;
}

static void t7xx_pcie_mac_atr_tables_dis(struct t7xx_pci_dev *t7xx_dev,
					 enum t7xx_atr_src_port port)
{
	void __iomem *pbase = IREG_BASE(t7xx_dev);
	void __iomem *reg;
	int i, offset;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	for (i = 0; i < ATR_TABLE_NUM_PER_ATR; i++) {
		offset = ATR_PORT_OFFSET * port + ATR_TABLE_OFFSET * i;
		reg = pbase + ATR_PCIE_WIN0_T0_ATR_PARAM_SRC_ADDR + offset;
		if (t7xx_pcie_mac_atr_write64_retry(t7xx_dev, reg, 0) == -ENODEV)
			return;
	}
}

static int t7xx_pcie_mac_atr_cfg(struct t7xx_pci_dev *t7xx_dev, struct t7xx_atr_config *cfg)
{
	struct device *dev = &t7xx_dev->pdev->dev;
	void __iomem *pbase = IREG_BASE(t7xx_dev);
	int atr_size, pos, offset;
	void __iomem *reg;
	u64 value;

	if (cfg->transparent) {
		/* No address conversion is performed */
		atr_size = ATR_TRANSPARENT_SIZE;
	} else {
		if (cfg->src_addr & (cfg->size - 1)) {
			dev_err(dev, "Source address is not aligned to size\n");
			return -EINVAL;
		}

		if (cfg->trsl_addr & (cfg->size - 1)) {
			dev_err(dev, "Translation address %llx is not aligned to size %llx\n",
				cfg->trsl_addr, cfg->size - 1);
			return -EINVAL;
		}

		pos = __ffs64(cfg->size);

		/* HW calculates the address translation space as 2^(atr_size + 1) */
		atr_size = pos - 1;
	}

	offset = ATR_PORT_OFFSET * cfg->port + ATR_TABLE_OFFSET * cfg->table;

	reg = pbase + ATR_PCIE_WIN0_T0_TRSL_ADDR + offset;
	value = cfg->trsl_addr & ATR_PCIE_WIN0_ADDR_ALGMT;
	if (t7xx_pcie_mac_atr_write64_retry(t7xx_dev, reg, value) == -ENODEV)
		return -ENODEV;

	reg = pbase + ATR_PCIE_WIN0_T0_TRSL_PARAM + offset;
	if (t7xx_pcie_mac_atr_write32_retry(t7xx_dev, reg, cfg->trsl_id) == -ENODEV)
		return -ENODEV;

	reg = pbase + ATR_PCIE_WIN0_T0_ATR_PARAM_SRC_ADDR + offset;
	value = (cfg->src_addr & ATR_PCIE_WIN0_ADDR_ALGMT) | (atr_size << 1) | BIT(0);
	if (t7xx_pcie_mac_atr_write64_retry(t7xx_dev, reg, value) == -ENODEV)
		return -ENODEV;

	return 0;
}

static void t7xx_pcie_mac_a900a_bar4_atr(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;
	struct t7xx_atr_config cfg;
	pci_bus_addr_t bar4_bus;
	u32 dev_sts;

	if (pci_resource_len(pdev, 4) < M9XX_BAR4_MIN_SIZE ||
	    !t7xx_pci_link_accessible(t7xx_dev))
		return;

	bar4_bus = pci_bus_address(pdev, 4);
	dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, dev_sts))
		return;

	memset(&cfg, 0, sizeof(cfg));
	cfg.port = ATR_SRC_PCI_WIN1;
	cfg.trsl_id = T7XX_PCIE_REG_TRSL_PORT;

	/* Table 1: BROM SRAM */
	cfg.src_addr = bar4_bus + M9XX_BAR4_BROM_SRAM_OFF;
	cfg.trsl_addr = M9XX_BROM_SRAM_DEV_ADDR;
	cfg.size = M9XX_BAR4_BROM_SRAM_SIZE;
	cfg.table = 1;
	t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);

	/* Table 2: PL SRAM */
	cfg.src_addr = bar4_bus + M9XX_BAR4_PL_SRAM_OFF;
	cfg.trsl_addr = M9XX_PL_SRAM_DEV_ADDR;
	cfg.size = M9XX_BAR4_PL_SRAM_SIZE;
	cfg.table = 2;
	t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);

	/* Table 3: PL DRAM */
	cfg.src_addr = bar4_bus + M9XX_BAR4_PL_DRAM_OFF;
	cfg.trsl_addr = M9XX_PL_DRAM_DEV_ADDR;
	cfg.size = M9XX_BAR4_PL_DRAM_SIZE;
	cfg.table = 3;
	t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);

	/* Table 4: ATF DRAM */
	cfg.src_addr = bar4_bus + M9XX_BAR4_ATF_DRAM_OFF;
	cfg.trsl_addr = (dev_sts & M9XX_DEV_STATUS_ATF_HI) ?
			M9XX_ATF_DRAM_DEV_ADDR_HI : M9XX_ATF_DRAM_DEV_ADDR_LO;
	cfg.size = M9XX_BAR4_ATF_DRAM_SIZE;
	cfg.table = 4;
	t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);
}

/**
 * t7xx_pcie_mac_atr_init() - Initialize address translation.
 * @t7xx_dev: MTK device.
 *
 * Setup ATR for ports & device.
 */
void t7xx_pcie_mac_atr_init(struct t7xx_pci_dev *t7xx_dev)
{
	bool is_a900a = t7xx_dev->chip && t7xx_dev->chip->is_a900a;
	enum t7xx_atr_src_port dma_end;
	struct t7xx_atr_config cfg;
	u32 i;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	/* Disable for all ports */
	for (i = ATR_SRC_PCI_WIN0; i <= ATR_SRC_AXIS_3; i++)
		t7xx_pcie_mac_atr_tables_dis(t7xx_dev, i);

	memset(&cfg, 0, sizeof(cfg));
	/*
	 * Config ATR for RC to access device's register using the PCIe bus
	 * address seen on the wire (which may differ from CPU phys under
	 * non-1:1 host bridge ranges).
	 */
	cfg.src_addr = pci_bus_address(t7xx_dev->pdev, T7XX_PCIE_REG_BAR);
	cfg.size = T7XX_PCIE_REG_SIZE_CHIP;
	cfg.trsl_addr = T7XX_PCIE_REG_TRSL_ADDR_CHIP;
	cfg.port = T7XX_PCIE_REG_PORT;
	cfg.table = t7xx_dev->chip ? t7xx_dev->chip->reg_atr_table :
				     T7XX_PCIE_REG_TABLE_NUM;
	cfg.trsl_id = T7XX_PCIE_REG_TRSL_PORT;
	t7xx_pcie_mac_atr_tables_dis(t7xx_dev, cfg.port);
	t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);

	t7xx_dev->base_addr.pcie_dev_reg_trsl_addr = T7XX_PCIE_REG_TRSL_ADDR_CHIP;

	if (is_a900a)
		t7xx_pcie_mac_a900a_bar4_atr(t7xx_dev);

	/* Config ATR for EP to access RC's memory */
	dma_end = is_a900a ? ATR_SRC_AXIS_3 : T7XX_PCIE_DEV_DMA_PORT_END;
	for (i = T7XX_PCIE_DEV_DMA_PORT_START; i <= dma_end; i++) {
		cfg.src_addr = T7XX_PCIE_DEV_DMA_SRC_ADDR;
		cfg.size = T7XX_PCIE_DEV_DMA_SIZE;
		cfg.trsl_addr = T7XX_PCIE_DEV_DMA_TRSL_ADDR;
		cfg.port = i;
		cfg.table = T7XX_PCIE_DEV_DMA_TABLE_NUM;
		cfg.trsl_id = ATR_DST_PCI_TRX;
		cfg.transparent = T7XX_PCIE_DEV_DMA_TRANSPARENT;
		t7xx_pcie_mac_atr_tables_dis(t7xx_dev, cfg.port);
		t7xx_pcie_mac_atr_cfg(t7xx_dev, &cfg);
	}
}

/**
 * t7xx_pcie_mac_enable_disable_int() - Enable/disable interrupts.
 * @t7xx_dev: MTK device.
 * @enable: Enable/disable.
 *
 * Enable or disable device interrupts.
 */
static void t7xx_pcie_mac_enable_disable_int(struct t7xx_pci_dev *t7xx_dev, bool enable)
{
	u32 reg = t7xx_dev->chip ? t7xx_dev->chip->istat_hst_ctrl_reg :
				   ISTAT_HST_CTRL;
	u32 value;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	value = ioread32(IREG_BASE(t7xx_dev) + reg);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, value))
		return;

	if (enable)
		value &= ~ISTAT_HST_CTRL_DIS;
	else
		value |= ISTAT_HST_CTRL_DIS;

	iowrite32(value, IREG_BASE(t7xx_dev) + reg);
}

void t7xx_pcie_mac_interrupts_en(struct t7xx_pci_dev *t7xx_dev)
{
	t7xx_pcie_mac_enable_disable_int(t7xx_dev, true);
}

void t7xx_pcie_mac_interrupts_dis(struct t7xx_pci_dev *t7xx_dev)
{
	t7xx_pcie_mac_enable_disable_int(t7xx_dev, false);
}

/**
 * t7xx_pcie_mac_clear_set_raw_int() - Clear/set raw interrupt mask.
 * @t7xx_dev: MTK device.
 * @mask: Raw MSI-X interrupt bitmask.
 * @clear: Clear/set.
 *
 * Clear or set device interrupts by bitmask.
 */
static void t7xx_pcie_mac_clear_set_raw_int(struct t7xx_pci_dev *t7xx_dev,
					    u32 mask, bool clear)
{
	void __iomem *reg;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	if (clear)
		reg = IREG_BASE(t7xx_dev) + IMASK_HOST_MSIX_CLR_GRP0_0;
	else
		reg = IREG_BASE(t7xx_dev) + IMASK_HOST_MSIX_SET_GRP0_0;

	iowrite32(mask, reg);
}

void t7xx_pcie_mac_clear_raw_int(struct t7xx_pci_dev *t7xx_dev, u32 mask)
{
	t7xx_pcie_mac_clear_set_raw_int(t7xx_dev, mask, true);
}

void t7xx_pcie_mac_set_raw_int(struct t7xx_pci_dev *t7xx_dev, u32 mask)
{
	t7xx_pcie_mac_clear_set_raw_int(t7xx_dev, mask, false);
}

void t7xx_pcie_mac_clear_raw_int_status(struct t7xx_pci_dev *t7xx_dev, u32 mask)
{
	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(mask, IREG_BASE(t7xx_dev) + MSIX_ISTAT_HST_GRP0_0);
}

void t7xx_pcie_mac_clear_int(struct t7xx_pci_dev *t7xx_dev, enum t7xx_int int_type)
{
	t7xx_pcie_mac_clear_raw_int(t7xx_dev, BIT(EXT_INT_START + int_type));
}

void t7xx_pcie_mac_set_int(struct t7xx_pci_dev *t7xx_dev, enum t7xx_int int_type)
{
	t7xx_pcie_mac_set_raw_int(t7xx_dev, BIT(EXT_INT_START + int_type));
}

/**
 * t7xx_pcie_mac_clear_int_status() - Clear interrupt status by type.
 * @t7xx_dev: MTK device.
 * @int_type: Interrupt type.
 *
 * Enable or disable device interrupts' status by type.
 */
void t7xx_pcie_mac_clear_int_status(struct t7xx_pci_dev *t7xx_dev, enum t7xx_int int_type)
{
	t7xx_pcie_mac_clear_raw_int_status(t7xx_dev, BIT(EXT_INT_START + int_type));
}

/**
 * t7xx_pcie_set_mac_msix_cfg() - Write MSIX control configuration.
 * @t7xx_dev: MTK device.
 * @irq_count: Number of MSIX IRQ vectors.
 *
 * Write IRQ count to device.
 */
void t7xx_pcie_set_mac_msix_cfg(struct t7xx_pci_dev *t7xx_dev, unsigned int irq_count)
{
	u32 val = ffs(irq_count) * 2 - 1;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(val, IREG_BASE(t7xx_dev) + T7XX_PCIE_CFG_MSIX);
}
