// SPDX-License-Identifier: GPL-2.0+
/*
 * (C) Copyright 2022 Broadcom Ltd.
 * Multi-board init for Broadcom BCM685xx
 * (TEWA-1108V / FiberHome HG5382A3 / Sony NSD-G3000T).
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

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
/*
 * Broadcom BCM68560 MEMC_GLB_GCFG (0x80180010):
 * Verified against stock BCM68560 DDR standalone (dDrS) init code:
 * bits [3:0] store floor(log2(total_dram_mib)):
 *   7 -> 128 MiB, 8 -> 256 MiB, 9 -> 512 MiB, 10 -> 1 GiB, 11 -> 2 GiB.
 * BCM68560 peripheral MMIO starts at 0x80000000, capping low DRAM at 2 GiB.
 */
#define BCM685X_MEMC_GLB_GCFG		0x80180010UL
#define BCM685X_MEMC_DRAM_SIZE_MASK	0x0fU
#define BCM685X_MEMC_MIN_LOG2_MB	7U	/* 128 MiB */
#define BCM685X_MEMC_MAX_LOG2_MB	11U	/* 2 GiB */
#elif defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
/*
 * Broadcom BCM68580 MEMC_GLB_GCFG (0x80180004):
 * bits [3:0] store floor(log2(total_dram_mib)):
 *   7 -> 128 MiB, 8 -> 256 MiB, 9 -> 512 MiB, 10 -> 1 GiB, 11 -> 2 GiB.
 * BCM68580 peripheral MMIO starts at 0x80000000, capping low DRAM at 2 GiB.
 */
#define BCM685X_MEMC_GLB_GCFG		0x80180004UL
#define BCM685X_MEMC_DRAM_SIZE_MASK	0x0fU
#define BCM685X_MEMC_MIN_LOG2_MB	7U	/* 128 MiB */
#define BCM685X_MEMC_MAX_LOG2_MB	11U	/* 2 GiB */
#endif

#if defined(CONFIG_BCM685XX_BOARD_BCM6856_FLD) || \
    defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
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

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
void hg5382a3_bca_leds_init(void)
{
	static const unsigned int per_led_pins[] = {
		48, 49, 50, 52, 53, 56, 57, 59,
	};
	static const unsigned int bits[] = { 3, 4, 5, 7, 8, 11, 12, 14 };
	unsigned int i;
	u32 mask = 0;

	for (i = 0; i < ARRAY_SIZE(per_led_pins); i++)
		bcm6856_set_pinmux(per_led_pins[i], BCM6856_PINMUX_PER_LED_FUNC);

	for (i = 0; i < ARRAY_SIZE(bits); i++) {
		unsigned int b = bits[i];
		u32 sh = (b & 7U) * 4U;
		u32 v;

		mask |= BIT(b);
		/* Flash rate = 0 (solid / software-controlled) */
		v = readl((void __iomem *)(BCM6856_LED_FLASH_RATE1 + (b >> 3) * 4));
		writel(v & ~(0xfU << sh),
		       (void __iomem *)(BCM6856_LED_FLASH_RATE1 + (b >> 3) * 4));
		/* Full PWM brightness = 9 */
		v = readl((void __iomem *)(BCM6856_LED_BRIGHT1 + (b >> 3) * 4));
		writel((v & ~(0xfU << sh)) | (9U << sh),
		       (void __iomem *)(BCM6856_LED_BRIGHT1 + (b >> 3) * 4));
	}

	/* Software mode (HW_LED_EN=0), active-low polarity (bit=0), all off. */
	writel(0x0aU, (void __iomem *)BCM6856_LED_GLB_CTRL);
	writel(0, (void __iomem *)BCM6856_LED_HW_EN);
	writel(0, (void __iomem *)BCM6856_LED_SER_POL);
	clrbits_32((void __iomem *)BCM6856_LED_MASK, mask);
	clrbits_32((void __iomem *)BCM6856_LED_PAR_POL, mask);
	clrbits_32((void __iomem *)BCM6856_LED_SW_DATA, mask);
}
#endif
#endif

int board_init(void)
{
#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
	static const unsigned int bcm6856_gpio_pins[] = {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		TEWA_GPIO_LED_POWER,
		TEWA_GPIO_LED_USB2,
		BCM_GPIO_EXT_PHY_RST,
		TEWA_GPIO_BTN_RESET,
#else
		TEWA_GPIO_LED_VOIP1,
		TEWA_GPIO_LED_LOS,
		TEWA_GPIO_LED_LAN5,
		TEWA_GPIO_LED_WAN,
		TEWA_GPIO_LED_POWER,
		TEWA_GPIO_LED_PON,
		BCM_GPIO_EXT_PHY_RST,
		TEWA_GPIO_BTN_RESET,
#endif
	};
	int i;

	/* External MDIO5 bus for 2.5G PHY (MDC=60, MDIO=61, func 3). */
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDC, BCM6856_PINMUX_MDIO5_FUNC);
	bcm6856_set_pinmux(TEWA_PIN_MDIO5_MDIO, BCM6856_PINMUX_MDIO5_FUNC);

	for (i = 0; i < ARRAY_SIZE(bcm6856_gpio_pins); i++)
		bcm6856_set_pinmux(bcm6856_gpio_pins[i], BCM6856_PINMUX_GPIO_FUNC);

	/* Front-panel LEDs are active LOW: Power ON (0), others OFF (1). */
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	/* Keep 2.5G RTL8221B out of reset (GPIO 13 active-LOW -> HIGH). */
	bcm6856_gpio_init_output(BCM_GPIO_EXT_PHY_RST, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_POWER, false);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_USB2, true);
	hg5382a3_bca_leds_init();
#else
	bcm6856_gpio_init_output(TEWA_GPIO_LED_POWER, false);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_PON, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LOS, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_WAN, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_LAN5, true);
	bcm6856_gpio_init_output(TEWA_GPIO_LED_VOIP1, true);
#endif

	/* Reset button (GPIO 82) is an active-LOW input; allow pad settle. */
	bcm6856_gpio_init_input(TEWA_GPIO_BTN_RESET);
	udelay(50);
	tewa_reset_button_poll();

	/* Quick 1-pass marquee sweep while continuously sampling Reset button. */
	tewa_led_boot_sweep();
#endif

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
	static const unsigned int g3000t_gpio_pins[] = {
		G3000T_GPIO_LED_LINE,
		G3000T_GPIO_LED_ALARM,
		G3000T_GPIO_LED_WAN,
		G3000T_GPIO_LED_MODE_G,
		G3000T_GPIO_LED_MODE_R,
		G3000T_GPIO_LED_BLE,
		G3000T_GPIO_LED_SMARTHOME,
		G3000T_GPIO_LED_WPS,
		G3000T_GPIO_BTN_RESET,
		G3000T_GPIO_BTN_WPS,
		G3000T_GPIO_BTN_WIFI,
		G3000T_GPIO_XGPHY_EN,
	};
	int i;

	/*
	 * CRITICAL: Stop SoC WDT (0xff802780) and immediately configure + kick
	 * the external hardware watchdog on GPIO 2 (pinmux func 5, toggle <= 2s).
	 * Starving GPIO 2 triggers an immediate hard board reset!
	 */
	writel(0x0000ee00U, (void __iomem *)BCM6858_SOC_WDT_CTL);
	writel(0x000000eeU, (void __iomem *)BCM6858_SOC_WDT_CTL);
	g3000t_wdt_gpio_init();
	g3000t_wdt_gpio_register_cyclic();

	/* Capture prior-stage CFE FDT (/brcm_nvram, /brcm_cfever) before any reuse of low RAM. */
	g3000t_capture_cfe_fdt();

	for (i = 0; i < ARRAY_SIZE(g3000t_gpio_pins); i++)
		bcm6856_set_pinmux(g3000t_gpio_pins[i], BCM6858_PINMUX_GPIO_FUNC);

	/* Keep external BCM84891L 10GBASE-T PHY out of reset (GPIO 55 HIGH). */
	bcm6856_gpio_init_output(G3000T_GPIO_XGPHY_EN, true);

	/* 8 front-panel active-LOW LEDs: Mode Green ON (0), others OFF (1). */
	bcm6856_gpio_init_output(G3000T_GPIO_LED_LINE, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_ALARM, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_WAN, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_MODE_G, false);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_MODE_R, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_BLE, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_SMARTHOME, true);
	bcm6856_gpio_init_output(G3000T_GPIO_LED_WPS, true);

	/* Active-LOW push buttons (Reset=54, WPS=53, Wi-Fi=40); allow settle. */
	bcm6856_gpio_init_input(G3000T_GPIO_BTN_RESET);
	bcm6856_gpio_init_input(G3000T_GPIO_BTN_WPS);
	bcm6856_gpio_init_input(G3000T_GPIO_BTN_WIFI);
	udelay(50);
	g3000t_reset_button_poll();

	/* Quick 1-pass 8-LED marquee sweep while sampling Reset button & kicking WDT. */
	g3000t_led_boot_sweep();
#endif
	return 0;
}

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
int board_late_init(void)
{
	g3000t_wdt_gpio_register_cyclic();
	g3000t_wdt_gpio_kick();
	(void)g3000t_apply_mac();
	return 0;
}
#endif

#if defined(CONFIG_BCM685XX_BOARD_BCM6856_FLD) || \
    defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
static phys_size_t bcm685x_memc_detect_ram_size(void)
{
	u32 size_log2;

	/*
	 * lowlevel_init() disables any stale prior-stage MMU before dram_init().
	 * Guard against an active MMU with unknown mappings so we never fault.
	 */
	if (get_sctlr() & CR_M)
		return 0;

	size_log2 = readl((void __iomem *)BCM685X_MEMC_GLB_GCFG) &
		    BCM685X_MEMC_DRAM_SIZE_MASK;
	if (size_log2 < BCM685X_MEMC_MIN_LOG2_MB ||
	    size_log2 > BCM685X_MEMC_MAX_LOG2_MB)
		return 0;

	return (phys_size_t)1ULL << (size_log2 + 20U);
}
#endif

int dram_init(void)
{
	if (fdtdec_setup_mem_size_base() != 0)
		puts("fdtdec_setup_mem_size_base() has failed\n");

#if defined(CONFIG_BCM685XX_BOARD_BCM6856_FLD) || \
    defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
	{
		phys_size_t hw_size = bcm685x_memc_detect_ram_size();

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
#if defined(CONFIG_BCM685XX_BOARD_BCM6856_FLD) || \
    defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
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
