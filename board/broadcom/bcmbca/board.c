// SPDX-License-Identifier: GPL-2.0+
/*
 * (C) Copyright 2022 Broadcom Ltd.
 */

#include <config.h>
#include <fdtdec.h>
#include <init.h>
#include <stdio.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>

DECLARE_GLOBAL_DATA_PTR;

#ifdef CONFIG_BCM6856
/*
 * Broadcom BCM68560 MEMC_GLB_GCFG (0x80180010):
 * Verified against stock TEWA-1108V DDR standalone (dDrS) init code:
 * bits [3:0] store floor(log2(total_dram_mib)):
 *   7 -> 128 MiB, 8 -> 256 MiB, 9 -> 512 MiB, 10 -> 1 GiB, 11 -> 2 GiB.
 * BCM68560 peripheral MMIO starts at 0x80000000, capping low DRAM at 2 GiB.
 */
#define BCM6856_MEMC_GLB_GCFG		0x80180010UL
#define BCM6856_MEMC_DRAM_SIZE1_MASK	0x0fU
#define BCM6856_MEMC_MIN_LOG2_MB	7U	/* 128 MiB */
#define BCM6856_MEMC_MAX_LOG2_MB	11U	/* 2 GiB */
#endif

#ifdef CONFIG_BCM6856
#include "bcm685xx_recovery.h"

void bcm6856_set_pinmux(unsigned int pin, unsigned int func)
{
	writel(0, (void __iomem *)BCM6856_PINMUX_TEST);
	writel((pin & 0xfffU) | ((func & 0xfU) << 12),
	       (void __iomem *)BCM6856_PINMUX_DATA);
	writel(BCM6856_PINMUX_LOAD_CMD, (void __iomem *)BCM6856_PINMUX_CTRL);
	(void)readl((void __iomem *)BCM6856_PINMUX_CTRL);
}

static void bcm6856_gpio_init_output(unsigned int pin, bool high)
{
	unsigned int bank = pin / 32;
	u32 bit = BIT(pin % 32);

	if (high)
		setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	else
		clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}

static void bcm6856_gpio_init_input(unsigned int pin)
{
	unsigned int bank = pin / 32;
	u32 bit = BIT(pin % 32);

	clrbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}
#endif

int board_init(void)
{
#ifdef CONFIG_BCM6856
	static const unsigned int tewa_gpio_pins[] = {
		TEWA_GPIO_LED_VOIP1,
		TEWA_GPIO_LED_LOS,
		TEWA_GPIO_LED_LAN5,
		TEWA_GPIO_LED_WAN,
		TEWA_GPIO_LED_POWER,
		TEWA_GPIO_LED_PON,
		TEWA_GPIO_YT8821_RST,
		TEWA_GPIO_BTN_RESET,
	};
	int i;

	/* External MDIO5 bus for YT8821C 2.5G PHY (MDC=60, MDIO=61, func 3). */
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDC, BCM6856_PINMUX_MDIO5_FUNC);
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDIO, BCM6856_PINMUX_MDIO5_FUNC);

	for (i = 0; i < ARRAY_SIZE(tewa_gpio_pins); i++)
		bcm6856_set_pinmux(tewa_gpio_pins[i], BCM6856_PINMUX_GPIO_FUNC);

	/* Front-panel LEDs are active LOW: Power ON (0), others OFF (1). */
	bcm6856_gpio_init_output(TEWA_GPIO_LED_POWER, false);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_PON, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LOS, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_WAN, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LAN5, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_VOIP1, true);

	/* Reset button (GPIO 82) is an active-LOW input; allow pad settle. */
	bcm6856_gpio_init_input(TEWA_GPIO_BTN_RESET);
	udelay(50);
	tewa_reset_button_poll();

	/* Quick 1-pass marquee sweep while continuously sampling Reset button. */
	tewa_led_boot_sweep();
#endif
	return 0;
}

#ifdef CONFIG_BCM6856
static phys_size_t bcm6856_memc_detect_ram_size(void)
{
	u32 size_log2;

	/*
	 * lowlevel_init() disables any stale prior-stage MMU before dram_init().
	 * Guard against an active MMU with unknown mappings so we never fault.
	 */
	if (get_sctlr() & CR_M)
		return 0;

	size_log2 = readl((void __iomem *)BCM6856_MEMC_GLB_GCFG) &
		    BCM6856_MEMC_DRAM_SIZE1_MASK;
	if (size_log2 < BCM6856_MEMC_MIN_LOG2_MB ||
	    size_log2 > BCM6856_MEMC_MAX_LOG2_MB)
		return 0;

	return (phys_size_t)1ULL << (size_log2 + 20U);
}
#endif

int dram_init(void)
{
	if (fdtdec_setup_mem_size_base() != 0)
		puts("fdtdec_setup_mem_size_base() has failed\n");

#ifdef CONFIG_BCM6856
	{
		phys_size_t hw_size = bcm6856_memc_detect_ram_size();

		if (hw_size) {
			gd->ram_base = CFG_SYS_SDRAM_BASE;
			gd->ram_size = hw_size;
		}
		if (mem_map && mem_map[0].phys == CFG_SYS_SDRAM_BASE &&
		    gd->ram_size)
			mem_map[0].size = gd->ram_size;
	}
#endif

	return 0;
}

int dram_init_banksize(void)
{
#ifdef CONFIG_BCM6856
	int i;

	gd->bd->bi_dram[0].start = gd->ram_base;
	gd->bd->bi_dram[0].size = gd->ram_size;
	for (i = 1; i < CONFIG_NR_DRAM_BANKS; i++) {
		gd->bd->bi_dram[i].start = 0;
		gd->bd->bi_dram[i].size = 0;
	}
	return 0;
#else
	fdtdec_setup_memory_banksize();
	return 0;
#endif
}

int print_cpuinfo(void)
{
	return 0;
}

__weak void reset_cpu(void)
{
}
