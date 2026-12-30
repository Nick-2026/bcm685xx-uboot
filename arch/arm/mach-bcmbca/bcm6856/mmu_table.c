// SPDX-License-Identifier: GPL-2.0+
/*
 *  Copyright 2022 Broadcom Ltd.
 *  TEWA-1108V: map XRDP/SBPM/BBH and BPCM windows used by the Ethernet driver.
 */
#include <asm/armv8/mmu.h>
#include <linux/sizes.h>

#define REG_ATTRS_DEV (PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) | \
		       PTE_BLOCK_NON_SHARE | PTE_BLOCK_PXN | PTE_BLOCK_UXN)
#define REG_ATTRS_NC  (PTE_BLOCK_MEMTYPE(MT_NORMAL_NC) | \
		       PTE_BLOCK_INNER_SHARE)

static struct mm_region bcm96856_mem_map[] = {
		{
				/*
				 * Low DDR3 RAM window (sized dynamically by
				 * dram_init() from MEMC_GLB_GCFG: 128 MiB .. 2 GiB).
				 */
				.virt = 0x00000000UL,
				.phys = 0x00000000UL,
				.size = 1UL * SZ_1G,
				.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) |
						PTE_BLOCK_INNER_SHARE
		},
		{
				/* MEMC (DDR controller) registers (0x80180010 = MEMC_GLB_GCFG) */
				.virt = 0x80180000UL,
				.phys = 0x80180000UL,
				.size = 0x100000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* XRDP/QM/UBUS auxiliary register windows */
				.virt = 0x82000000UL,
				.phys = 0x82000000UL,
				.size = 0x100000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				.virt = 0x82100000UL,
				.phys = 0x82100000UL,
				.size = 0x100000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* SBPM packet SRAM: CPU packet copies, Normal-NC */
				.virt = 0x82600000UL,
				.phys = 0x82600000UL,
				.size = 0x200000UL,
				.attrs = REG_ATTRS_NC
		},
		{
				/* BBH/RNR host memory test: Device-nGnRnE */
				.virt = 0x82c00000UL,
				.phys = 0x82c00000UL,
				.size = 0x100000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* XRDP/SBPM/UNIMAC/EGPHY/SGMII registers */
				.virt = 0x82d00000UL,
				.phys = 0x82d00000UL,
				.size = 0x200000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* SoC peripheral */
				.virt = 0xff800000UL,
				.phys = 0xff800000UL,
				.size = 0x100000,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* BPCM register block */
				.virt = 0xffb00000UL,
				.phys = 0xffb00000UL,
				.size = 0x100000UL,
				.attrs = REG_ATTRS_DEV
		},
		{
				/* List terminator */
				0,
		}
};

struct mm_region *mem_map = bcm96856_mem_map;
