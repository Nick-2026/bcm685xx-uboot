// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright 2022 Broadcom Ltd.
 * Sony NSD-G3000T / BCM68580 B0: map LPORT, WAN, USB, PCIe, PMC/PROCMON,
 * GIC/BIU/CCI-400, XRDP/QM/RNR/PSRAM/FPM/BBH/SBPM/DSPTCHR/XLIF/NATC,
 * UBUS4, and PERF register windows.
 */
#include <asm/armv8/mmu.h>
#include <linux/sizes.h>

#define REG_ATTRS_DEV (PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) | \
		       PTE_BLOCK_NON_SHARE | PTE_BLOCK_PXN | PTE_BLOCK_UXN)
#define REG_ATTRS_NC  (PTE_BLOCK_MEMTYPE(MT_NORMAL_NC) | \
		       PTE_BLOCK_INNER_SHARE)

static struct mm_region bcm96858_mem_map[] = {
	{
		/* DDR3 RAM (512 MiB on Sony NSD-G3000T; 1 GiB generic BCM6858) */
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
		.size = 512UL * SZ_1M,
#else
		.size = 1UL * SZ_1G,
#endif
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) |
			 PTE_BLOCK_INNER_SHARE
	},
	{
		/* USB, PCIe, LPORT, WAN, MEMC, PMC v2, PROCMON */
		.virt = 0x80000000UL,
		.phys = 0x80000000UL,
		.size = 0x00400000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* GIC-400, BIUCFG, CCI-400, UBUS4 BIU */
		.virt = 0x81000000UL,
		.phys = 0x81000000UL,
		.size = 0x00200000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* XRDP QM/DQM & Runner Quads 0..3 (DMEM/IMEM/CNTXT/REGS/QUAD) */
		.virt = 0x82000000UL,
		.phys = 0x82000000UL,
		.size = 0x00600000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* XRDP PSRAM / SBPM packet SRAM (512 KiB): Normal-NC */
		.virt = 0x82600000UL,
		.phys = 0x82600000UL,
		.size = 0x00200000UL,
		.attrs = REG_ATTRS_NC
	},
	{
		/* FPM, BBH, DSPTCHR, UBUS_MSTR/SLV, XLIF, SBPM, DMA, TCAM, HASH, CNPL, NATC */
		.virt = 0x82a00000UL,
		.phys = 0x82a00000UL,
		.size = 0x00600000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* UBUS4 interconnect registers */
		.virt = 0x83000000UL,
		.phys = 0x83000000UL,
		.size = 0x00600000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* SoC PERF: GPIO, UART, NAND, WDT, I2C, SDHCI */
		.virt = 0xff800000UL,
		.phys = 0xff800000UL,
		.size = 0x00100000UL,
		.attrs = REG_ATTRS_DEV
	},
	{
		/* List terminator */
		0,
	}
};

struct mm_region *mem_map = bcm96858_mem_map;
