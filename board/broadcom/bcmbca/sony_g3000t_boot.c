// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Sony NSD-G3000T (MARINER / Broadcom BCM68580_B0 / 968580XREF) board support:
 *   - CRITICAL external hardware watchdog servicing on GPIO 2 (func 5, toggle <= 2 s)
 *   - 8-LED front-panel active-low marquee & Reset button (GPIO 54) latch
 *   - Strict MTD / UBI write protection preserving CFE, factory & Stock 2024 (kfs_2)
 *   - MAC provisioning from kfs_1 `factory` UBI -> mtd0 NVRAM_DATA -> CFE FDT /brcm_nvram
 *   - Dual-boot dispatcher (`g3000t_boot` / `g3000t_recovery`):
 *       * ImmortalWrt FIT from `kfs_1` `owrt` (auto-creating dynamic `rootfs_data`)
 *       * Stock 2024 Linux 4.1.52 directly from `kfs_2` `filestruct_full.bin` (vol 10)
 */

#include <autoboot.h>
#include <command.h>
#include <cyclic.h>
#include <env.h>
#include <image.h>
#include <lzma/LzmaTools.h>
#include <malloc.h>
#include <mapmem.h>
#include <memalign.h>
#include <mtd.h>
#include <net.h>
#include <net/httpd.h>
#include <stdio.h>
#include <time.h>
#include <u-boot/crc.h>
#include <ubi_uboot.h>
#include <asm/byteorder.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/partitions.h>
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"

DECLARE_GLOBAL_DATA_PTR;

#define G3000T_ARM64_IMAGE_MAGIC	0x644d5241U	/* "ARM\x64" */
#define G3000T_WDT_KICK_MS		1500UL		/* <= 2 s (stock toggles every 4.0 s) */
#define G3000T_WDT_CYCLIC_US		1000000ULL	/* 1.0 s cyclic interval */
#define G3000T_FDT_BUF_SIZE		0x10000U	/* 64 KiB DTB staging buffer */
#define G3000T_NAND_IMAGE_OFF		0x017a0000ULL	/* Fixed start of unified UBI 'image' */
#define G3000T_NAND_BBT_SIZE		0x00e20000ULL	/* 14.125 MiB tail BBT reservation */
#define G3000T_NAND_BASE_SIZE		0x10000000ULL	/* 256 MiB stock W29N02GV */

/*
 * Protected MTD partitions on Sony NSD-G3000T:
 * NEVER overwritten via raw MTD writes to protect Stage-1 CFE, flash_map,
 * Stage-2 U-Boot slots, unified UBI container, dedicated factory partition,
 * and NAND BBT (plus legacy stock partition names for backward safety).
 */
static const char *const g3000t_protected_mtds[] = {
	"boot",
	"loader",
	"image",
	"factory",
	"cferom",
	"flash_map",
	"cferam1",
	"cferam2",
	"kfs_info_2",
	"lib_info_2",
	"kfs_1",
	"kfs_2",
	"lib_2",
	"bootflag",
	"pcbasn",
	"protect",
	"configuration",
	"app_data",
	"bluetooth",
	"reserved_bbt",
};

/* Protected UBI volumes inside unified image (or legacy kfs_1) */
static const char *const g3000t_protected_vols[] = {
	BCM_VOL_ENV,
	BCM_VOL_ENV_R,
	BCM_VOL_MODE,
	BCM_LEGACY_G3000T_ENV,
	BCM_LEGACY_G3000T_ENV_R,
	BCM_LEGACY_G3000T_MODE,
	G3000T_VOL_FACTORY,
	G3000T_VOL_FILESTRUCT,
};

/* Verified 8 front-panel active-low GPIO LEDs (&gpio0) in marquee sweep order */
static const unsigned int g3000t_chase_leds[] = {
	G3000T_GPIO_LED_LINE,
	G3000T_GPIO_LED_ALARM,
	G3000T_GPIO_LED_WAN,
	G3000T_GPIO_LED_MODE_G,
	G3000T_GPIO_LED_MODE_R,
	G3000T_GPIO_LED_BLE,
	G3000T_GPIO_LED_SMARTHOME,
	G3000T_GPIO_LED_WPS,
};

/* External GPIO 2 Hardware Watchdog state */
static bool g3000t_wdt_inited;
static bool g3000t_wdt_level;
static ulong g3000t_wdt_last_ts;
static struct cyclic_info g3000t_wdt_cyclic;
static bool g3000t_wdt_cyclic_registered;

/* LED marquee & Reset button latch state */
static enum tewa_led_state g3000t_led_cur = TEWA_LED_OFF;
static ulong g3000t_led_ts;
static bool g3000t_led_phase;
static int g3000t_chase_pos;
static int g3000t_chase_dir = 1;

static bool g3000t_reset_pin_ready;
static bool g3000t_reset_latched;
static bool g3000t_reset_timing;
static ulong g3000t_reset_press_ts;

/* Captured prior-stage CFE FDT properties (/brcm_nvram & /brcm_cfever) */
static u8 g3000t_cached_nvram[G3000T_NVRAM_SIZE];
static bool g3000t_cached_nvram_valid;
static u8 g3000t_cached_cfever[G3000T_CFEVER_SIZE];
static bool g3000t_cached_cfever_valid;

/* -------------------------------------------------------------------------
 * CRITICAL External Hardware Watchdog (GPIO 2, pinmux func 5, toggle <= 2s)
 * ------------------------------------------------------------------------- */

static void g3000t_wdt_gpio_write(bool high)
{
	unsigned int bank = G3000T_GPIO_WDT / 32U;
	u32 bit = BIT(G3000T_GPIO_WDT % 32U);

	if (high)
		setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	else
		clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}

void g3000t_wdt_gpio_init(void)
{
	unsigned int bank = G3000T_GPIO_WDT / 32U;
	u32 bit = BIT(G3000T_GPIO_WDT % 32U);

	bcm6856_set_pinmux(G3000T_GPIO_WDT, BCM6858_PINMUX_GPIO_FUNC);
	g3000t_wdt_level = !(readl((void __iomem *)BCM6856_GPIO_DATA(bank)) & bit);
	g3000t_wdt_gpio_write(g3000t_wdt_level);
	g3000t_wdt_last_ts = get_timer(0);
	g3000t_wdt_inited = true;
}

void g3000t_wdt_gpio_force_kick(void)
{
	if (!g3000t_wdt_inited) {
		g3000t_wdt_gpio_init();
		return;
	}

	g3000t_wdt_level = !g3000t_wdt_level;
	g3000t_wdt_gpio_write(g3000t_wdt_level);
	g3000t_wdt_last_ts = get_timer(0);
}

/*
 * Final forced toggle right before jumping to Linux (after FIT SHA1/CRC,
 * decompression, and device teardown) so Linux starts with the full 4.0 s window.
 */
void board_cleanup_before_linux(void)
{
	g3000t_wdt_gpio_force_kick();
}

/*
 * Dynamically expand U-Boot's own OF NAND 'image' partition and relocate
 * 'reserved_bbt' to the top of flash when a larger TSOP-48 SLC NAND chip
 * (e.g., 512 MiB W29N04GVSIAA or 1 GiB W29N08GVSIAA) is installed.
 * On stock 256 MiB W29N02GV this produces byte-identical offsets/sizes.
 */
void board_mtd_fixup_of_part(struct mtd_info *master,
			     struct mtd_partition *part)
{
	if (!master || !part || !part->name)
		return;
	if (master->type != MTD_NANDFLASH)
		return;
	if (master->size <= G3000T_NAND_IMAGE_OFF + G3000T_NAND_BBT_SIZE)
		return;

	if (!strcmp(part->name, G3000T_UBI_PART) &&
	    part->offset == G3000T_NAND_IMAGE_OFF) {
		part->size = master->size - G3000T_NAND_IMAGE_OFF -
			     G3000T_NAND_BBT_SIZE;
	} else if (!strcmp(part->name, "reserved_bbt") &&
		   part->size == G3000T_NAND_BBT_SIZE) {
		part->offset = master->size - G3000T_NAND_BBT_SIZE;
	}
}

static u64 g3000t_detect_nand_size(void)
{
	struct mtd_info *mtd;

	mtd_probe_devices();
	mtd_for_each_device(mtd) {
		if (mtd->type == MTD_NANDFLASH && !mtd_is_partition(mtd) &&
		    mtd->size >= G3000T_NAND_BASE_SIZE)
			return mtd->size;
	}
	return 0;
}

#ifdef CONFIG_OF_BOARD_SETUP
/*
 * Patch Linux's FDT before bootm/booti so a single unified ImmortalWrt FIT
 * image seamlessly supports:
 *   1. 512 MiB / 1 GiB / 2 GiB DDR3: updates PCIe RC0/RC2 `dma-ranges` &
 *      `brcm,scb-sizes` to match detected `gd->ram_size` (alongside U-Boot's
 *      standard `fdt_fixup_memory_banks()` update of `/memory@0`).
 *   2. 256 MiB / 512 MiB / 1 GiB TSOP-48 SLC NAND: expands `image` and places
 *      `reserved_bbt` at `nand_size - 0x00e20000`.
 */
int ft_board_setup(void *blob, struct bd_info *bd)
{
	u64 ram_bytes = (gd && gd->ram_size) ? (u64)gd->ram_size : 0x20000000ULL;
	u64 pcie_win = 0x08000000ULL;
	u64 nand_size = g3000t_detect_nand_size();
	int node;

	(void)bd;
	g3000t_wdt_gpio_kick();

	/* Round up to power-of-2 inbound PCIe BAR2 / SCB window, capped at 2 GiB */
	while (pcie_win < 0x80000000ULL && pcie_win < ram_bytes)
		pcie_win <<= 1;

	/* 1. Patch PCIe RC0 / RC2 dma-ranges & brcm,scb-sizes for live DRAM size */
	node = fdt_node_offset_by_compatible(blob, -1, "brcm,bcm6858-pcie");
	while (node >= 0) {
		fdt32_t dma_ranges[7] = {
			cpu_to_fdt32(0x42000000U),
			cpu_to_fdt32(0U), cpu_to_fdt32(0U),
			cpu_to_fdt32(0U), cpu_to_fdt32(0U),
			cpu_to_fdt32((u32)(pcie_win >> 32)),
			cpu_to_fdt32((u32)pcie_win),
		};
		fdt32_t scb_sizes[2] = {
			cpu_to_fdt32((u32)(pcie_win >> 32)),
			cpu_to_fdt32((u32)pcie_win),
		};

		(void)fdt_setprop(blob, node, "dma-ranges", dma_ranges,
				  sizeof(dma_ranges));
		(void)fdt_setprop(blob, node, "brcm,scb-sizes", scb_sizes,
				  sizeof(scb_sizes));
		node = fdt_node_offset_by_compatible(blob, node,
						     "brcm,bcm6858-pcie");
	}

	/* 2. Patch Linux NAND fixed-partitions for 256 MiB / 512 MiB / 1 GiB chips */
	if (nand_size > G3000T_NAND_IMAGE_OFF + G3000T_NAND_BBT_SIZE &&
	    nand_size < 0x100000000ULL) {
		int nand_node = fdt_node_offset_by_compatible(blob, -1,
							      "brcm,nandcs");
		int parts_node = (nand_node >= 0) ?
				 fdt_subnode_offset(blob, nand_node, "partitions") : -1;

		if (parts_node >= 0) {
			u32 img_sz = (u32)(nand_size - G3000T_NAND_IMAGE_OFF -
					   G3000T_NAND_BBT_SIZE);
			u32 bbt_off = (u32)(nand_size - G3000T_NAND_BBT_SIZE);
			int child, bbt_node = -1;

			/* Pass 1: update same-size 8-byte reg properties in place */
			fdt_for_each_subnode(child, blob, parts_node) {
				const char *lbl = fdt_getprop(blob, child,
							      "label", NULL);
				fdt32_t reg[2];

				if (!lbl)
					continue;
				if (!strcmp(lbl, G3000T_UBI_PART)) {
					reg[0] = cpu_to_fdt32((u32)G3000T_NAND_IMAGE_OFF);
					reg[1] = cpu_to_fdt32(img_sz);
					(void)fdt_setprop(blob, child, "reg",
							  reg, sizeof(reg));
				} else if (!strcmp(lbl, "reserved_bbt")) {
					reg[0] = cpu_to_fdt32(bbt_off);
					reg[1] = cpu_to_fdt32((u32)G3000T_NAND_BBT_SIZE);
					(void)fdt_setprop(blob, child, "reg",
							  reg, sizeof(reg));
					bbt_node = child;
				}
			}

			/* Pass 2: rename reserved_bbt node unit-address after loop */
			if (bbt_node >= 0 && nand_size != G3000T_NAND_BASE_SIZE) {
				char new_name[32];

				snprintf(new_name, sizeof(new_name),
					 "partition@%x", bbt_off);
				(void)fdt_set_name(blob, bbt_node, new_name);
			}

			printf("Sony G3000T FDT fixup: RAM=%llu MiB, PCIe-DMA=%llu MiB, NAND=%llu MiB (image=%u MiB)\n",
			       (unsigned long long)(ram_bytes >> 20),
			       (unsigned long long)(pcie_win >> 20),
			       (unsigned long long)(nand_size >> 20),
			       img_sz >> 20);
		}
	}

	g3000t_wdt_gpio_kick();
	return 0;
}
#endif

void g3000t_wdt_gpio_kick(void)
{
	if (!g3000t_wdt_inited) {
		g3000t_wdt_gpio_init();
		return;
	}

	if (get_timer(g3000t_wdt_last_ts) >= G3000T_WDT_KICK_MS)
		g3000t_wdt_gpio_force_kick();
}

static void g3000t_wdt_cyclic_cb(struct cyclic_info *c)
{
	(void)c;
	/* Always toggle on every 1.0 s cyclic tick (never defer to 2.5 s) */
	g3000t_wdt_gpio_force_kick();
}

void g3000t_wdt_gpio_register_cyclic(void)
{
	if (!g3000t_wdt_inited)
		g3000t_wdt_gpio_init();

	if (IS_ENABLED(CONFIG_CYCLIC) && !g3000t_wdt_cyclic_registered) {
		cyclic_register(&g3000t_wdt_cyclic, g3000t_wdt_cyclic_cb,
				G3000T_WDT_CYCLIC_US, "g3000t_wdt");
		g3000t_wdt_cyclic_registered = true;
	}
}

/* -------------------------------------------------------------------------
 * Protection Policies
 * ------------------------------------------------------------------------- */

bool g3000t_is_protected_mtd(const char *name)
{
	int i;

	if (!name || !*name)
		return true;

	for (i = 0; i < ARRAY_SIZE(g3000t_protected_mtds); i++) {
		if (!strcmp(name, g3000t_protected_mtds[i]))
			return true;
	}

	return false;
}

bool g3000t_is_protected_vol(const char *name)
{
	int i;

	if (!name || !*name)
		return true;

	for (i = 0; i < ARRAY_SIZE(g3000t_protected_vols); i++) {
		if (!strcmp(name, g3000t_protected_vols[i]))
			return true;
	}

	return false;
}

/* -------------------------------------------------------------------------
 * Reset Button (GPIO 54, active-low) & 8-LED Front-Panel Marquee
 * ------------------------------------------------------------------------- */

static void g3000t_reset_button_ensure_init(void)
{
	unsigned int bank = G3000T_GPIO_BTN_RESET / 32U;
	u32 bit = BIT(G3000T_GPIO_BTN_RESET % 32U);

	if (!g3000t_reset_pin_ready ||
	    (readl((void __iomem *)BCM6856_GPIO_DIR(bank)) & bit)) {
		bcm6856_set_pinmux(G3000T_GPIO_BTN_RESET,
				   BCM6858_PINMUX_GPIO_FUNC);
		clrbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
		udelay(20);
		g3000t_reset_pin_ready = true;
	}
}

u32 g3000t_reset_button_raw(void)
{
	unsigned int bank = G3000T_GPIO_BTN_RESET / 32U;

	g3000t_reset_button_ensure_init();
	return readl((void __iomem *)BCM6856_GPIO_DATA(bank));
}

bool g3000t_reset_button_pressed(void)
{
	u32 bit = BIT(G3000T_GPIO_BTN_RESET % 32U);

	/* Active LOW: 0 = pressed, 1 = released */
	return !(g3000t_reset_button_raw() & bit);
}

bool g3000t_reset_button_poll(void)
{
	g3000t_wdt_gpio_kick();

	if (g3000t_reset_latched)
		return true;

	if (g3000t_reset_button_pressed()) {
		if (!g3000t_reset_timing) {
			g3000t_reset_timing = true;
			g3000t_reset_press_ts = get_timer(0);
		} else if (get_timer(g3000t_reset_press_ts) >= 120) {
			g3000t_reset_latched = true;
			return true;
		}
	} else {
		g3000t_reset_timing = false;
	}

	return false;
}

bool g3000t_reset_button_latched(void)
{
	return g3000t_reset_latched;
}

void g3000t_reset_button_clear_latch(void)
{
	g3000t_reset_latched = false;
	g3000t_reset_timing = false;
}

bool board_autoboot_skip_delay(void)
{
	g3000t_wdt_gpio_kick();
	return g3000t_reset_button_poll();
}

static bool g3000t_reset_button_held(void)
{
	int i;

	if (g3000t_reset_latched)
		return true;

	for (i = 0; i < 5; i++) {
		g3000t_wdt_gpio_kick();
		if (!g3000t_reset_button_pressed())
			return false;
		mdelay(30);
	}

	return true;
}

void g3000t_led_set(unsigned int gpio, bool on)
{
	unsigned int bank = gpio / 32U;
	u32 bit = BIT(gpio % 32U);

	/* All 8 front-panel LEDs are active LOW: 0 = ON, 1 = OFF. */
	if (on)
		clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	else
		setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
	setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
}

static void g3000t_led_set_all(bool on)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(g3000t_chase_leds); i++)
		g3000t_led_set(g3000t_chase_leds[i], on);
}

static void g3000t_led_show_index(int active_idx)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(g3000t_chase_leds); i++)
		g3000t_led_set(g3000t_chase_leds[i], i == active_idx);
}

void g3000t_led_boot_sweep(void)
{
	int i, step;

	for (i = 0; i < ARRAY_SIZE(g3000t_chase_leds); i++) {
		g3000t_led_show_index(i);
		for (step = 0; step < 3; step++) {
			mdelay(15);
			g3000t_wdt_gpio_kick();
			g3000t_reset_button_poll();
		}
	}

	if (g3000t_reset_button_latched()) {
		g3000t_led_set_all(true);
		mdelay(120);
		g3000t_wdt_gpio_kick();
		g3000t_led_apply(TEWA_LED_IDLE);
		return;
	}

	g3000t_led_set_all(false);
	g3000t_led_set(G3000T_GPIO_LED_MODE_G, true);
}

void g3000t_led_apply(enum tewa_led_state state)
{
	g3000t_wdt_gpio_kick();
	g3000t_led_cur = state;
	g3000t_led_ts = get_timer(0);
	g3000t_led_phase = true;

	switch (state) {
	case TEWA_LED_OFF:
		g3000t_led_set_all(false);
		g3000t_led_set(G3000T_GPIO_LED_MODE_G, true);
		break;
	case TEWA_LED_IDLE:
		g3000t_chase_pos = 0;
		g3000t_chase_dir = 1;
		g3000t_led_show_index(g3000t_chase_pos);
		break;
	case TEWA_LED_BUSY:
		g3000t_chase_pos = 0;
		g3000t_led_show_index(g3000t_chase_pos);
		break;
	case TEWA_LED_DONE:
		g3000t_led_set_all(true);
		break;
	case TEWA_LED_FAILED:
		g3000t_led_set_all(false);
		g3000t_led_set(G3000T_GPIO_LED_ALARM, true);
		g3000t_led_set(G3000T_GPIO_LED_MODE_R, true);
		break;
	}
}

void g3000t_led_busy(size_t done, size_t total)
{
	(void)done;
	(void)total;

	g3000t_wdt_gpio_kick();
	if (g3000t_led_cur != TEWA_LED_BUSY) {
		g3000t_led_apply(TEWA_LED_BUSY);
		return;
	}

	g3000t_led_poll();
}

void g3000t_led_poll(void)
{
	int n = ARRAY_SIZE(g3000t_chase_leds);

	g3000t_wdt_gpio_kick();

	switch (g3000t_led_cur) {
	case TEWA_LED_IDLE:
		if (get_timer(g3000t_led_ts) < 150)
			return;
		g3000t_led_ts = get_timer(0);
		g3000t_chase_pos += g3000t_chase_dir;
		if (g3000t_chase_pos >= n - 1) {
			g3000t_chase_pos = n - 1;
			g3000t_chase_dir = -1;
		} else if (g3000t_chase_pos <= 0) {
			g3000t_chase_pos = 0;
			g3000t_chase_dir = 1;
		}
		g3000t_led_show_index(g3000t_chase_pos);
		break;
	case TEWA_LED_BUSY:
		if (get_timer(g3000t_led_ts) < 60)
			return;
		g3000t_led_ts = get_timer(0);
		g3000t_chase_pos = (g3000t_chase_pos + 1) % n;
		g3000t_led_show_index(g3000t_chase_pos);
		break;
	case TEWA_LED_DONE:
		if (get_timer(g3000t_led_ts) < 2000)
			return;
		g3000t_led_apply(TEWA_LED_IDLE);
		break;
	case TEWA_LED_FAILED:
		if (get_timer(g3000t_led_ts) < 150)
			return;
		g3000t_led_ts = get_timer(0);
		g3000t_led_phase = !g3000t_led_phase;
		g3000t_led_set(G3000T_GPIO_LED_ALARM, g3000t_led_phase);
		g3000t_led_set(G3000T_GPIO_LED_MODE_R, g3000t_led_phase);
		break;
	default:
		return;
	}
}

/* -------------------------------------------------------------------------
 * Broadcom NVRAM_DATA & CFE FDT Capture (mtd0 @ 0x10580 + 6 mirrors + x0 FDT)
 * ------------------------------------------------------------------------- */

static bool g3000t_nvram_verify(const u8 *buf)
{
	u8 copy[G3000T_NVRAM_SIZE];
	u32 version, stored_crc, calc_crc;

	version = get_unaligned_le32(buf);
	if (version != G3000T_NVRAM_VERSION)
		return false;

	stored_crc = get_unaligned_le32(buf + G3000T_NVRAM_OFF_CHECKSUM);
	memcpy(copy, buf, sizeof(copy));
	memset(copy + G3000T_NVRAM_OFF_CHECKSUM, 0, 4);

	/* Broadcom getCrc32(): reflected IEEE CRC32, init 0xffffffff, NO final XOR */
	calc_crc = crc32_no_comp(0xffffffffU, copy, sizeof(copy));
	return calc_crc == stored_crc;
}

static bool g3000t_try_capture_fdt_at(ulong addr)
{
	const void *fdt;
	const void *prop;
	ulong max_addr = (gd && gd->ram_size > 0x01000000UL) ?
			 (ulong)(gd->ram_size - 0x01000000UL) : 0x1f000000UL;
	int len = 0;

	if (addr < G3000T_SPINTABLE_END || addr >= max_addr || (addr & 3UL))
		return false;

	fdt = (const void *)(uintptr_t)addr;
	if (fdt_check_header(fdt) != 0)
		return false;

	prop = fdt_getprop(fdt, 0, "brcm_nvram", &len);
	if (prop && len == G3000T_NVRAM_SIZE && g3000t_nvram_verify(prop)) {
		memcpy(g3000t_cached_nvram, prop, G3000T_NVRAM_SIZE);
		g3000t_cached_nvram_valid = true;
	}

	prop = fdt_getprop(fdt, 0, "brcm_cfever", &len);
	if (prop && len >= G3000T_CFEVER_SIZE) {
		memcpy(g3000t_cached_cfever, prop, G3000T_CFEVER_SIZE);
		g3000t_cached_cfever_valid = true;
	}

	return g3000t_cached_nvram_valid;
}

void g3000t_capture_cfe_fdt(void)
{
	if (g3000t_cfe_fdt_addr &&
	    g3000t_try_capture_fdt_at(g3000t_cfe_fdt_addr))
		return;

	if (g3000t_cfe_fdt_addr != G3000T_CFE_FDT_DEFAULT_ADDR)
		(void)g3000t_try_capture_fdt_at(G3000T_CFE_FDT_DEFAULT_ADDR);
}

static int g3000t_mtd_read_exact(struct mtd_info *mtd, u64 off,
				 void *buf, size_t len)
{
	size_t retlen = 0;
	int ret;

	if (off > mtd->size || len > mtd->size - off)
		return -EINVAL;
	if (mtd_block_isbad(mtd, round_down(off, mtd->erasesize)) > 0)
		return -EIO;

	ret = mtd_read(mtd, off, len, &retlen, buf);
	if (ret == -EUCLEAN)
		ret = 0;
	if (ret || retlen != len)
		return ret ? ret : -EIO;

	return 0;
}

static int g3000t_nvram_read_mtd0(u8 nvram_out[G3000T_NVRAM_SIZE],
				  u8 cfever_out[G3000T_CFEVER_SIZE],
				  bool *has_cfever_out)
{
	static const u32 mirror_offs[] = {
		0x031808U, 0x051808U, 0x072008U,
		0x092008U, 0x0b2808U, 0x0d2808U,
	};
	struct mtd_info *mtd;
	u8 tag[8];
	u8 buf[G3000T_NVRAM_SIZE];
	int i, ret = -ENOENT;

	if (has_cfever_out)
		*has_cfever_out = false;

	mtd_probe_devices();
	mtd = get_mtd_device_nm(G3000T_MTD_CFEROM);
	if (IS_ERR(mtd))
		return -ENODEV;

	/* Read 10-byte CFE version tag at mtd0 + 0x10570 if valid ("cfe-v...") */
	if (cfever_out &&
	    !g3000t_mtd_read_exact(mtd, G3000T_CFEVER_PRIMARY_OFF,
				   cfever_out, G3000T_CFEVER_SIZE) &&
	    !memcmp(cfever_out, "cfe-v", 5)) {
		if (has_cfever_out)
			*has_cfever_out = true;
	}

	/* Primary NVRAM_DATA @ 0x10580 */
	if (!g3000t_mtd_read_exact(mtd, G3000T_NVRAM_PRIMARY_OFF,
				   buf, sizeof(buf)) &&
	    g3000t_nvram_verify(buf)) {
		memcpy(nvram_out, buf, sizeof(buf));
		ret = 0;
		goto out_put;
	}

	/* Fallback to the 6 redundant "nVrAmDaT"-prefixed mirrors */
	for (i = 0; i < ARRAY_SIZE(mirror_offs); i++) {
		g3000t_wdt_gpio_kick();
		if (g3000t_mtd_read_exact(mtd, mirror_offs[i] - 8U,
					  tag, sizeof(tag)) ||
		    memcmp(tag, "nVrAmDaT", 8))
			continue;
		if (!g3000t_mtd_read_exact(mtd, mirror_offs[i],
					   buf, sizeof(buf)) &&
		    g3000t_nvram_verify(buf)) {
			memcpy(nvram_out, buf, sizeof(buf));
			ret = 0;
			goto out_put;
		}
	}

out_put:
	put_mtd_device(mtd);
	return ret;
}

int g3000t_nvram_get(u8 nvram_out[G3000T_NVRAM_SIZE],
		     u8 cfever_out[G3000T_CFEVER_SIZE],
		     bool *has_cfever_out)
{
	int ret;

	if (has_cfever_out)
		*has_cfever_out = false;

	/* Prefer direct mtd0 read (always authoritative) with CFE FDT cache fallback */
	ret = g3000t_nvram_read_mtd0(nvram_out, cfever_out, has_cfever_out);
	if (!ret) {
		memcpy(g3000t_cached_nvram, nvram_out, G3000T_NVRAM_SIZE);
		g3000t_cached_nvram_valid = true;
		if (cfever_out && has_cfever_out && *has_cfever_out) {
			memcpy(g3000t_cached_cfever, cfever_out,
			       G3000T_CFEVER_SIZE);
			g3000t_cached_cfever_valid = true;
		} else if (cfever_out && g3000t_cached_cfever_valid) {
			memcpy(cfever_out, g3000t_cached_cfever,
			       G3000T_CFEVER_SIZE);
			if (has_cfever_out)
				*has_cfever_out = true;
		}
		return 0;
	}

	if (g3000t_cached_nvram_valid) {
		memcpy(nvram_out, g3000t_cached_nvram, G3000T_NVRAM_SIZE);
		if (cfever_out && g3000t_cached_cfever_valid) {
			memcpy(cfever_out, g3000t_cached_cfever,
			       G3000T_CFEVER_SIZE);
			if (has_cfever_out)
				*has_cfever_out = true;
		}
		return 0;
	}

	return -ENOENT;
}

/* -------------------------------------------------------------------------
 * UBI Persistence & 64 KiB Factory Support (kfs_1)
 * ------------------------------------------------------------------------- */

#if IS_ENABLED(CONFIG_CMD_UBI)
static int g3000t_ubi_norm_err(int ret)
{
	if (!ret)
		return 0;

	return ret > 0 ? -ret : ret;
}

int g3000t_ubi_attach_kfs1(void)
{
	int ret;

	g3000t_wdt_gpio_kick();
	if (ubi_devices[0] && ubi_devices[0]->mtd &&
	    !strcmp(ubi_devices[0]->mtd->name, G3000T_UBI_PART))
		return 0;

	ret = ubi_part((char *)G3000T_UBI_PART, NULL);
	g3000t_wdt_gpio_kick();
	if (ret || !ubi_devices[0])
		return ret < 0 ? ret : -ENODEV;

	return 0;
}

/* Never allocate CFE's hardcoded vol_id=10 (filestruct_full.bin) to another volume */
int g3000t_find_free_vol_id(int preferred_id)
{
	struct ubi_device *ubi = ubi_devices[0];
	int id;

	if (!ubi)
		return -ENODEV;

	if (preferred_id >= 0 && preferred_id != G3000T_VOL_FILESTRUCT_ID &&
	    preferred_id < ubi->vtbl_slots && !ubi->volumes[preferred_id])
		return preferred_id;

	for (id = 0; id < ubi->vtbl_slots; id++) {
		if (id == G3000T_VOL_FILESTRUCT_ID)
			continue;
		if (!ubi->volumes[id])
			return id;
	}

	return -ENOSPC;
}

static int g3000t_ensure_vol(const char *name, int preferred_id,
			     int64_t size, bool dynamic, bool *created)
{
	struct ubi_device *ubi = ubi_devices[0];
	int vol_id, ret;

	if (created)
		*created = false;
	if (!ubi)
		return -ENODEV;
	if (ubi_volume_exists(name))
		return 0;
	if (ubi->ro_mode)
		return -EROFS;

	vol_id = g3000t_find_free_vol_id(preferred_id);
	if (vol_id < 0)
		return vol_id;

	ret = ubi_volume_create_id(name, size, dynamic, vol_id);
	g3000t_wdt_gpio_kick();
	if (ret)
		return g3000t_ubi_norm_err(ret);

	if (created)
		*created = true;
	return 0;
}

static const char *g3000t_resolve_vol(const char *canonical, const char *legacy)
{
	if (ubi_devices[0]) {
		if (ubi_volume_exists(canonical))
			return canonical;
		if (legacy && ubi_volume_exists(legacy))
			return legacy;
	}
	return canonical;
}

const char *g3000t_vol_mode(void)
{
	return g3000t_resolve_vol(BCM_VOL_MODE, BCM_LEGACY_G3000T_MODE);
}

const char *g3000t_vol_env(void)
{
	return g3000t_resolve_vol(BCM_VOL_ENV, BCM_LEGACY_G3000T_ENV);
}

const char *g3000t_vol_env_r(void)
{
	return g3000t_resolve_vol(BCM_VOL_ENV_R, BCM_LEGACY_G3000T_ENV_R);
}

const char *env_ubi_get_vol_name(void)
{
	return g3000t_vol_env();
}

const char *env_ubi_get_vol_name_redund(void)
{
	return g3000t_vol_env_r();
}

const char *g3000t_env_get_boot_default(void)
{
	const char *v = env_get("boot_default");

	if (v && *v)
		return v;
	v = env_get("g3000t_boot_default");
	if (v && *v)
		return v;
	return NULL;
}

const char *g3000t_env_get_boot_once(void)
{
	const char *v = env_get("boot_once");

	if (v && *v)
		return v;
	v = env_get("g3000t_boot_once");
	if (v && *v)
		return v;
	return NULL;
}

void g3000t_env_set_boot_default(const char *val)
{
	env_set("boot_default", val);
	env_set("g3000t_boot_default", NULL);
}

void g3000t_env_set_boot_once(const char *val)
{
	env_set("boot_once", val);
	env_set("g3000t_boot_once", NULL);
}

int g3000t_mode_read(u32 *mode_out)
{
	const char *mode_vol;
	__le32 raw = 0;
	int ret;

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;

	mode_vol = g3000t_vol_mode();
	if (!ubi_volume_exists(mode_vol))
		return -ENOENT;

	ret = ubi_volume_read_quiet((char *)mode_vol, (char *)&raw, 0,
				    sizeof(raw));
	if (ret)
		return g3000t_ubi_norm_err(ret);

	if (mode_out)
		*mode_out = le32_to_cpu(raw);
	return 0;
}

int g3000t_mode_write(u32 mode)
{
	const char *mode_vol;
	__le32 raw = cpu_to_le32(mode);
	int ret;

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;
	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	mode_vol = g3000t_vol_mode();
	ret = g3000t_ensure_vol(mode_vol, G3000T_VOL_MODE_ID,
				(int64_t)ubi_devices[0]->leb_size, true, NULL);
	if (ret)
		return ret;

	ret = ubi_volume_write((char *)mode_vol, &raw, 0, sizeof(raw));
	g3000t_wdt_gpio_kick();
	return g3000t_ubi_norm_err(ret);
}

int g3000t_init_persist_vols(void)
{
	const char *mode_vol, *env_vol, *env_r_vol;
	bool mode_created = false, env_created = false, env_r_created = false;
	int64_t one_leb;
	int ret;

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;
	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	one_leb = (int64_t)ubi_devices[0]->leb_size;
	mode_vol = g3000t_vol_mode();
	env_vol = g3000t_vol_env();
	env_r_vol = g3000t_vol_env_r();

	ret = g3000t_ensure_vol(mode_vol, G3000T_VOL_MODE_ID,
				one_leb, true, &mode_created);
	if (ret)
		return ret;
	if (mode_created) {
		ret = g3000t_mode_write(G3000T_MODE_OPENWRT);
		if (ret)
			return ret;
	}

	ret = g3000t_ensure_vol(env_vol, G3000T_VOL_ENV_ID,
				one_leb, true, &env_created);
	if (ret)
		return ret;

	ret = g3000t_ensure_vol(env_r_vol, G3000T_VOL_ENV_R_ID,
				one_leb, true, &env_r_created);
	if (ret)
		return ret;

	if (!env_get("httpd_dhcp"))
		env_set("httpd_dhcp", "1");
	if (!g3000t_env_get_boot_default())
		g3000t_env_set_boot_default("openwrt");

	if (env_save()) {
		puts("Failed to save persistent UBI environment.\n");
		return -EIO;
	}
	if (env_r_created)
		(void)env_save();

	g3000t_wdt_gpio_kick();
	printf("Persistent volumes ready in %s: %s, %s, %s.\n",
	       G3000T_UBI_PART, mode_vol, env_vol, env_r_vol);
	return 0;
}

static void g3000t_fac_copy_ascii(const u8 *src, size_t max_len, char *dst,
				  size_t dst_size)
{
	size_t i, n;
	bool all_ff = true;

	if (!dst || !dst_size)
		return;
	dst[0] = '\0';

	for (i = 0; i < max_len; i++) {
		if (src[i] != 0xff) {
			all_ff = false;
			break;
		}
	}
	if (all_ff)
		return;

	n = min(max_len, dst_size - 1);
	for (i = 0; i < n && src[i] != '\0'; i++) {
		if (src[i] < 0x20 || src[i] >= 0x7f)
			break;
		dst[i] = (char)src[i];
	}
	dst[i] = '\0';
}

static bool g3000t_factory_magic_ok(const u8 *raw)
{
	return !memcmp(raw, TEWA_FACTORY_MAGIC, TEWA_FACTORY_MAGIC_LEN) ||
	       !memcmp(raw, "SONYG3000TFAC", 13) ||
	       !memcmp(raw, "BCM685XXFAC", 11);
}

int g3000t_factory_validate(const void *buf, size_t size,
			    struct tewa_factory_info *out)
{
	const u8 *raw = buf;
	u8 hdr_copy[TEWA_FACTORY_HEADER_SIZE];
	u32 version, img_size, payload_crc, header_crc;
	u32 calc_hcrc, calc_pcrc;

	if (out)
		memset(out, 0, sizeof(*out));

	if (!raw || size != TEWA_FACTORY_IMAGE_SIZE)
		return -EINVAL;
	if (!g3000t_factory_magic_ok(raw))
		return -EINVAL;

	version = get_unaligned_le32(raw + TEWA_FAC_HDR_VERSION);
	img_size = get_unaligned_le32(raw + TEWA_FAC_HDR_IMAGE_SIZE);
	payload_crc = get_unaligned_le32(raw + TEWA_FAC_HDR_PAYLOAD_CRC);
	header_crc = get_unaligned_le32(raw + TEWA_FAC_HDR_HEADER_CRC);

	if (version != TEWA_FACTORY_VERSION || img_size != TEWA_FACTORY_IMAGE_SIZE)
		return -EINVAL;

	memcpy(hdr_copy, raw, sizeof(hdr_copy));
	memset(hdr_copy + TEWA_FAC_HDR_HEADER_CRC, 0, 4);
	calc_hcrc = crc32_no_comp(0xffffffffU, hdr_copy, sizeof(hdr_copy)) ^
		    0xffffffffU;
	if (calc_hcrc != header_crc)
		return -EBADMSG;

	calc_pcrc = crc32_no_comp(0xffffffffU, raw + TEWA_FACTORY_PAYLOAD_OFF,
				  TEWA_FACTORY_IMAGE_SIZE - TEWA_FACTORY_PAYLOAD_OFF) ^
		    0xffffffffU;
	if (calc_pcrc != payload_crc)
		return -EBADMSG;

	if (out) {
		out->present = true;
		out->valid = true;
		out->size = size;
		out->flags = get_unaligned_le32(raw + TEWA_FAC_HDR_FLAGS);
		out->payload_crc32 = payload_crc;
		out->mac_count = get_unaligned_le32(raw + TEWA_FAC_OFF_MAC_COUNT);
		out->bosa_cal_len = get_unaligned_le32(raw + TEWA_FAC_HDR_BOSA_CAL_LEN);
		out->bosa_bak_len = get_unaligned_le32(raw + TEWA_FAC_HDR_BOSA_BAK_LEN);
		out->scratchpad_len = get_unaligned_le32(raw + TEWA_FAC_HDR_SCRATCHPAD_LEN);
		out->license_a_len = get_unaligned_le32(raw + TEWA_FAC_HDR_LIC_A_LEN);
		out->license_b_len = get_unaligned_le32(raw + TEWA_FAC_HDR_LIC_B_LEN);

		memcpy(out->base_mac, raw + TEWA_FAC_OFF_BASE_MAC, 6);
		if (is_valid_ethaddr(out->base_mac)) {
			out->has_mac = true;
			snprintf(out->mac_str, sizeof(out->mac_str),
				 "%02x:%02x:%02x:%02x:%02x:%02x",
				 out->base_mac[0], out->base_mac[1],
				 out->base_mac[2], out->base_mac[3],
				 out->base_mac[4], out->base_mac[5]);
		}
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_GPON_SN, 16,
				      out->gpon_sn, sizeof(out->gpon_sn));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_SN, 32,
				      out->device_sn, sizeof(out->device_sn));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_BOARD_ID, 32,
				      out->board_id, sizeof(out->board_id));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_MODEL, 16,
				      out->device_model, sizeof(out->device_model));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_CHIPTYPE, 16,
				      out->bob_chiptype, sizeof(out->bob_chiptype));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_FCSN, 32,
				      out->bob_fcsn, sizeof(out->bob_fcsn));
		g3000t_fac_copy_ascii(raw + TEWA_FAC_OFF_MFG_DATE, 16,
				      out->mfg_date, sizeof(out->mfg_date));
	}

	return 0;
}

int g3000t_factory_read_info(struct tewa_factory_info *out)
{
	size_t used_size = 0;
	u8 *buf;
	int ret;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;
	if (!ubi_volume_exists(G3000T_VOL_FACTORY))
		return -ENOENT;

	out->present = true;
	if (ubi_volume_get_size(G3000T_VOL_FACTORY, &used_size, NULL))
		return 0;
	out->size = used_size;
	if (used_size != TEWA_FACTORY_IMAGE_SIZE)
		return 0;

	buf = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!buf)
		return -ENOMEM;

	ret = ubi_volume_read_quiet((char *)G3000T_VOL_FACTORY, (char *)buf, 0,
				    TEWA_FACTORY_IMAGE_SIZE);
	if (!ret)
		(void)g3000t_factory_validate(buf, TEWA_FACTORY_IMAGE_SIZE, out);
	out->present = true;
	out->size = used_size;
	free(buf);
	return 0;
}

int g3000t_factory_flash(const void *data, size_t size, void (*service)(void))
{
	static const char stage_name[] = "factory.new";
	struct tewa_factory_info info;
	struct ubi_device *ubi;
	u8 *verify;
	int vol_id, ret;

	g3000t_wdt_gpio_kick();
	ret = g3000t_factory_validate(data, size, &info);
	if (ret) {
		printf("Invalid 64 KiB factory image (err=%d).\n", ret);
		return ret;
	}

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (ubi_volume_exists(stage_name)) {
		ret = g3000t_ubi_norm_err(ubi_volume_remove(stage_name));
		if (ret)
			return ret;
	}

	vol_id = g3000t_find_free_vol_id(G3000T_VOL_FACTORY_ID);
	if (vol_id < 0)
		return vol_id;

	ret = g3000t_ubi_norm_err(ubi_volume_create_id(stage_name,
						       TEWA_FACTORY_IMAGE_SIZE,
						       false, vol_id));
	if (ret)
		return ret;
	if (service)
		service();
	g3000t_wdt_gpio_kick();

	ret = g3000t_ubi_norm_err(ubi_volume_write((char *)stage_name,
						   (void *)data, 0, size));
	if (ret) {
		ubi_volume_remove(stage_name);
		return ret;
	}

	verify = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!verify) {
		ubi_volume_remove(stage_name);
		return -ENOMEM;
	}
	ret = g3000t_ubi_norm_err(ubi_volume_read_quiet((char *)stage_name,
							(char *)verify, 0, size));
	if (ret || memcmp(verify, data, size)) {
		free(verify);
		ubi_volume_remove(stage_name);
		puts("Factory volume readback verification failed.\n");
		return -EIO;
	}
	free(verify);
	g3000t_wdt_gpio_kick();

	if (ubi_volume_exists(G3000T_VOL_FACTORY)) {
		ret = g3000t_ubi_norm_err(ubi_volume_remove(G3000T_VOL_FACTORY));
		if (ret) {
			ubi_volume_remove(stage_name);
			return ret;
		}
	}
	ret = g3000t_ubi_norm_err(ubi_volume_rename(stage_name,
						    G3000T_VOL_FACTORY));
	if (ret)
		return ret;

	if (info.has_mac && !env_get("ethaddr")) {
		env_set("ethaddr", info.mac_str);
		if (ubi_volume_exists(g3000t_vol_env()) &&
		    ubi_volume_exists(g3000t_vol_env_r()))
			(void)env_save();
	}

	printf("Flashed '%s' static volume (vol_id=%d, 65536 B, verified): MAC=%s\n",
	       G3000T_VOL_FACTORY, vol_id,
	       info.has_mac ? info.mac_str : "(unset)");
	return 0;
}

int g3000t_ensure_rootfs_data(void)
{
	struct ubi_device *ubi;
	int vol_id, pebs, ret;
	int64_t bytes;

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (ubi_volume_exists(G3000T_VOL_ROOTFS_DATA))
		return 0;

	/* Reserve 2 PEBs for Linux CONFIG_MTD_UBI_FASTMAP so ubi_eba_init keeps full BEB quota */
	pebs = ubi->avail_pebs > 2 ? ubi->avail_pebs - 2 : 0;
	if (pebs < G3000T_ROOTFS_DATA_MIN_PEBS) {
		printf("Warning: only %d free PEB(s) in %s; skipping '%s' creation.\n",
		       pebs, G3000T_UBI_PART, G3000T_VOL_ROOTFS_DATA);
		return 0;
	}

	vol_id = g3000t_find_free_vol_id(G3000T_VOL_ROOTFS_DATA_ID);
	if (vol_id < 0)
		return vol_id;

	bytes = (int64_t)pebs * (int64_t)ubi->leb_size;
	ret = g3000t_ubi_norm_err(ubi_volume_create_id(G3000T_VOL_ROOTFS_DATA,
						       bytes, true, vol_id));
	g3000t_wdt_gpio_kick();
	if (ret)
		return ret;

	printf("Created dynamic '%s' overlay volume (vol_id=%d, ~%lld MiB, %d PEBs).\n",
	       G3000T_VOL_ROOTFS_DATA, vol_id,
	       (long long)(bytes >> 20), pebs);
	return 0;
}
#else
const char *g3000t_vol_mode(void) { return BCM_VOL_MODE; }
const char *g3000t_vol_env(void) { return BCM_VOL_ENV; }
const char *g3000t_vol_env_r(void) { return BCM_VOL_ENV_R; }
const char *g3000t_env_get_boot_default(void) { return env_get("boot_default") ?: env_get("g3000t_boot_default"); }
const char *g3000t_env_get_boot_once(void) { return env_get("boot_once") ?: env_get("g3000t_boot_once"); }
void g3000t_env_set_boot_default(const char *val) { env_set("boot_default", val); env_set("g3000t_boot_default", NULL); }
void g3000t_env_set_boot_once(const char *val) { env_set("boot_once", val); env_set("g3000t_boot_once", NULL); }
int g3000t_ubi_attach_kfs1(void) { return -ENOSYS; }
int g3000t_find_free_vol_id(int preferred_id) { return -ENOSYS; }
int g3000t_mode_read(u32 *mode_out) { return -ENOSYS; }
int g3000t_mode_write(u32 mode) { return -ENOSYS; }
int g3000t_init_persist_vols(void) { return -ENOSYS; }
int g3000t_factory_validate(const void *buf, size_t size,
			    struct tewa_factory_info *out) { return -ENOSYS; }
int g3000t_factory_read_info(struct tewa_factory_info *out) { return -ENOSYS; }
int g3000t_factory_flash(const void *data, size_t size, void (*service)(void)) { return -ENOSYS; }
int g3000t_ensure_rootfs_data(void) { return -ENOSYS; }
#endif /* CONFIG_CMD_UBI */

int g3000t_apply_mac(void)
{
	struct tewa_factory_info info;
	u8 nvram[G3000T_NVRAM_SIZE];
	const char *cur = env_get("ethaddr");
	char mac_str[18];

	if (cur && *cur)
		return 0;

	/* 1. Try 64 KiB factory static UBI volume in kfs_1 */
	if (!g3000t_factory_read_info(&info) && info.valid && info.has_mac) {
		env_set("ethaddr", info.mac_str);
		printf("Applied base MAC %s from '%s' UBI volume.\n",
		       info.mac_str, G3000T_VOL_FACTORY);
		return 0;
	}

	/* 2. Fallback to mtd0 NVRAM_DATA @ 0x10580 (or CFE FDT /brcm_nvram) */
	if (!g3000t_nvram_get(nvram, NULL, NULL) &&
	    is_valid_ethaddr(nvram + G3000T_NVRAM_OFF_BASE_MAC)) {
		const u8 *m = nvram + G3000T_NVRAM_OFF_BASE_MAC;

		snprintf(mac_str, sizeof(mac_str),
			 "%02x:%02x:%02x:%02x:%02x:%02x",
			 m[0], m[1], m[2], m[3], m[4], m[5]);
		env_set("ethaddr", mac_str);
		printf("Applied base MAC %s from Broadcom NVRAM_DATA.\n",
		       mac_str);
		return 0;
	}

	return -ENOENT;
}

/* -------------------------------------------------------------------------
 * Boot Path 1: ImmortalWrt FIT from kfs_1 `owrt` volume
 * ------------------------------------------------------------------------- */

int g3000t_boot_openwrt(void)
{
#if IS_ENABLED(CONFIG_CMD_UBI) && IS_ENABLED(CONFIG_FIT)
	ulong addr = env_get_ulong("loadaddr", 16, G3000T_DEFAULT_LOADADDR);
	phys_addr_t safe_end = min_t(phys_addr_t,
				     gd->ram_base + gd->ram_size,
				     gd->start_addr_sp);
	size_t used_bytes = 0;
	void *buf;
	int ret;

	g3000t_wdt_gpio_kick();
	ret = g3000t_ubi_attach_kfs1();
	if (ret) {
		printf("UBI attach '%s' failed (%d).\n", G3000T_UBI_PART, ret);
		return ret;
	}

	if (!ubi_volume_exists(G3000T_VOL_OWRT)) {
		printf("OpenWrt volume '%s' does not exist in '%s'.\n",
		       G3000T_VOL_OWRT, G3000T_UBI_PART);
		return -ENOENT;
	}

	/* Auto-create dynamic rootfs_data overlay volume if absent */
	(void)g3000t_ensure_rootfs_data();

	ret = ubi_volume_get_size(G3000T_VOL_OWRT, &used_bytes, NULL);
	if (ret || !used_bytes) {
		printf("Cannot determine size of '%s' (%d).\n",
		       G3000T_VOL_OWRT, ret);
		return ret ? g3000t_ubi_norm_err(ret) : -ENOENT;
	}

	/* Keep well above spin-table (0x0..0x20000) and FIT kernel loadaddr (0x02000000..0x03ffffff) */
	if (addr < 0x04000000UL ||
	    (phys_addr_t)addr + used_bytes < (phys_addr_t)addr ||
	    (phys_addr_t)addr + used_bytes > safe_end)
		addr = G3000T_DEFAULT_LOADADDR;

	if ((phys_addr_t)addr + used_bytes > safe_end) {
		printf("Volume '%s' (%zu bytes) does not fit at 0x%lx.\n",
		       G3000T_VOL_OWRT, used_bytes, addr);
		return -ENOMEM;
	}

	buf = map_sysmem(addr, used_bytes);
	ret = ubi_volume_read((char *)G3000T_VOL_OWRT, (char *)buf, 0,
			      used_bytes);
	g3000t_wdt_gpio_kick();
	if (ret) {
		unmap_sysmem(buf);
		printf("Failed to read '%s' (%d).\n", G3000T_VOL_OWRT, ret);
		return g3000t_ubi_norm_err(ret);
	}

	ret = fit_check_format(buf, used_bytes);
	unmap_sysmem(buf);
	if (ret) {
		printf("Volume '%s' is not a valid FIT image (%d).\n",
		       G3000T_VOL_OWRT, ret);
		return -EINVAL;
	}

	g3000t_led_apply(TEWA_LED_OFF);
	/*
	 * Do not call eth_halt() before bootm: bootm_final() tears down active
	 * DM_ETH via DM_FLAG_ACTIVE_DMA|DM_FLAG_OS_PREPARE on successful handoff,
	 * whereas keeping eth active on error lets Web Recovery keep serving.
	 */
	g3000t_wdt_gpio_force_kick();
	printf("Booting ImmortalWrt FIT from '%s:%s' at 0x%lx (%zu bytes)...\n",
	       G3000T_UBI_PART, G3000T_VOL_OWRT, addr, used_bytes);
	ret = run_commandf("bootm 0x%lx", addr);
	return ret ? -EIO : 0;
#else
	return -ENOSYS;
#endif
}

/* -------------------------------------------------------------------------
 * Boot Path 2: Dual-Boot Stock 2024 (kfs_2 / mtd10, Linux 4.1.52)
 * ------------------------------------------------------------------------- */

/*
 * Ensure mtd12 ("bootflag") begins with "eRcOmM.022" so stock Linux 4.1.52
 * setup_mtd_parts() attaches ubi0 to mtd10 (kfs_2) and ubi1 to mtd11 (lib_2).
 * Always preserves the full eraseblock (including button flags at 0x100..0x102)
 * and skips erasing flash if already set to "eRcOmM.022".
 */
static int g3000t_ensure_bootflag_slot2(void)
{
	static const char want[10] = "eRcOmM.022";
	struct mtd_info *mtd;
	u8 *blk = NULL;
	u64 off;
	size_t retlen = 0;
	int ret = -ENODEV;

	mtd_probe_devices();
	mtd = get_mtd_device_nm(G3000T_MTD_BOOTFLAG);
	if (IS_ERR(mtd)) {
		printf("Warning: MTD '%s' not found; continuing stock boot.\n",
		       G3000T_MTD_BOOTFLAG);
		return 0;
	}

	blk = malloc_cache_aligned(mtd->erasesize);
	if (!blk) {
		put_mtd_device(mtd);
		return -ENOMEM;
	}

	for (off = 0; off < mtd->size; off += mtd->erasesize) {
		struct erase_info ei;

		g3000t_wdt_gpio_kick();
		if (mtd_block_isbad(mtd, off) > 0)
			continue;

		ret = mtd_read(mtd, off, mtd->erasesize, &retlen, blk);
		if (ret == -EUCLEAN)
			ret = 0;
		if (ret || retlen != mtd->erasesize) {
			ret = -EIO;
			break;
		}

		if (!memcmp(blk, want, sizeof(want))) {
			puts("mtd12 bootflag already set to eRcOmM.022.\n");
			ret = 0;
			break;
		}

		/* Preserve bytes 0x100..0x102 (bootloader button flags) and rest of block */
		memcpy(blk, want, sizeof(want));

		memset(&ei, 0, sizeof(ei));
		ei.mtd = mtd;
		ei.addr = off;
		ei.len = mtd->erasesize;
		ret = mtd_erase(mtd, &ei);
		if (ret)
			break;

		g3000t_wdt_gpio_kick();
		retlen = 0;
		ret = mtd_write(mtd, off, mtd->erasesize, &retlen, blk);
		if (!ret && retlen != mtd->erasesize)
			ret = -EIO;
		if (!ret)
			puts("Updated mtd12 bootflag -> eRcOmM.022 (0x100..0x102 preserved).\n");
		break;
	}

	free(blk);
	put_mtd_device(mtd);
	return ret;
}

/*
 * Parse Broadcom big-endian filestruct_full.bin container (01_cfe_boot_migration_report.md §1.1):
 *   { be32 total_len, be32 data_ptr, be32 data_len, be32 hdr_crc }
 *   + NUL-terminated name + payload[data_len] + be32 data_crc
 *   Terminated by be32 total_len == 0.
 */
static int g3000t_filestruct_find(const u8 *buf, size_t buf_len,
				  const char *target,
				  const u8 **data_out, size_t *len_out)
{
	size_t off = 0;

	while (off + 4 <= buf_len) {
		u32 total_len, data_ptr, data_len, hdr_crc, data_crc;
		u32 calc_hcrc, calc_dcrc;
		size_t name_bytes, payload_off, crc_off;
		const char *name;

		total_len = get_unaligned_be32(buf + off);
		if (total_len == 0)
			break;
		if (total_len < 16U || off + 4U + total_len > buf_len)
			return -EBADMSG;

		data_ptr = get_unaligned_be32(buf + off + 4U);
		data_len = get_unaligned_be32(buf + off + 8U);
		hdr_crc = get_unaligned_be32(buf + off + 12U);

		if (data_ptr < 9U || data_ptr > total_len ||
		    data_len > total_len ||
		    (size_t)data_ptr + (size_t)data_len + 8U > (size_t)total_len + 4U)
			return -EBADMSG;

		calc_hcrc = crc32_no_comp(0xffffffffU, buf + off, 12U);
		if (calc_hcrc != hdr_crc)
			return -EBADMSG;

		name = (const char *)(buf + off + 16U);
		name_bytes = data_ptr - 8U;
		payload_off = off + 8U + data_ptr;
		crc_off = payload_off + data_len;
		if (crc_off + 4U > off + 4U + total_len)
			return -EBADMSG;

		if (strnlen(name, name_bytes) < name_bytes &&
		    !strcmp(name, target)) {
			data_crc = get_unaligned_be32(buf + crc_off);
			calc_dcrc = crc32_no_comp(0xffffffffU,
						  buf + off + 16U,
						  name_bytes + data_len);
			if (calc_dcrc != data_crc) {
				printf("filestruct '%s' data CRC mismatch: 0x%08x != 0x%08x\n",
				       target, calc_dcrc, data_crc);
				return -EBADMSG;
			}
			*data_out = buf + payload_off;
			*len_out = data_len;
			return 0;
		}

		off += 4U + total_len;
	}

	return -ENOENT;
}

#if IS_ENABLED(CONFIG_CMD_UBI) && IS_ENABLED(CONFIG_LZMA)
static void g3000t_fdt_fixup_stock_reserved_mem(void *fdt, const u8 *nvram)
{
	struct {
		const char *name;
		u32 size_mb;
		u32 align_mb;
		bool del_if_zero;
	} regions[5];
	int rmem_off, i;
	u64 top = (gd && gd->ram_size) ? (u64)gd->ram_size : 0x20000000ULL;
	u8 rdp1_mb = nvram[0x2d8];
	u8 rdp2_mb = nvram[0x2d9];

	if (rdp1_mb == 0 || rdp1_mb == 0xff || rdp1_mb > 128)
		rdp1_mb = 64;
	if (rdp2_mb == 0 || rdp2_mb == 0xff || rdp2_mb > 64)
		rdp2_mb = 8;

	regions[0].name = "dt_reserved_rdp1";
	regions[0].size_mb = ALIGN((u32)rdp1_mb, 4U);
	regions[0].align_mb = (regions[0].size_mb >= 64U) ? 64U :
			      ((regions[0].size_mb >= 32U) ? 32U : 4U);
	regions[0].del_if_zero = false;

	regions[1].name = "dt_reserved_rdp2";
	regions[1].size_mb = ALIGN((u32)rdp2_mb, 4U);
	regions[1].align_mb = (regions[1].size_mb >= 8U) ? 8U : 4U;
	regions[1].del_if_zero = false;

	for (i = 0; i < 3; i++) {
		static const char *const dhd_names[3] = {
			"dt_reserved_dhd0",
			"dt_reserved_dhd1",
			"dt_reserved_dhd2",
		};
		u8 raw_mb = nvram[0x2e8 + i];
		u32 mb = (raw_mb == 0 || raw_mb == 0xff || raw_mb > 64) ?
			 0U : ALIGN((u32)raw_mb, 4U);

		regions[2 + i].name = dhd_names[i];
		regions[2 + i].size_mb = mb;
		regions[2 + i].align_mb = 4U;
		regions[2 + i].del_if_zero = true;
	}

	rmem_off = fdt_path_offset(fdt, "/reserved-memory");
	if (rmem_off < 0)
		return;

	for (i = 0; i < 5; i++) {
		int node = fdt_subnode_offset(fdt, rmem_off, regions[i].name);
		fdt32_t reg_cells[4];
		u64 sz, al;

		if (node < 0)
			continue;
		if (regions[i].size_mb == 0U) {
			if (regions[i].del_if_zero)
				fdt_del_node(fdt, node);
			continue;
		}
		sz = (u64)regions[i].size_mb << 20;
		al = (u64)regions[i].align_mb << 20;
		if (top < sz)
			continue;
		top = (top - sz) & ~(al - 1ULL);
		reg_cells[0] = cpu_to_fdt32((u32)(top >> 32));
		reg_cells[1] = cpu_to_fdt32((u32)top);
		reg_cells[2] = cpu_to_fdt32((u32)(sz >> 32));
		reg_cells[3] = cpu_to_fdt32((u32)sz);
		fdt_setprop(fdt, node, "reg", reg_cells, sizeof(reg_cells));
	}
}
#endif

int g3000t_boot_stock(void)
{
#if IS_ENABLED(CONFIG_CMD_UBI) && IS_ENABLED(CONFIG_LZMA)
	ulong stage_addr = G3000T_DEFAULT_LOADADDR;
	phys_addr_t safe_end = min_t(phys_addr_t,
				     gd->ram_base + gd->ram_size,
				     gd->start_addr_sp);
	struct ubi_device *ubi;
	struct ubi_volume *vol;
	u8 *fs_buf = NULL;
	const u8 *dtb_src = NULL, *vmlz_src = NULL;
	size_t fs_size = 0, dtb_len = 0, vmlz_len = 0;
	u32 load_addr, entry_point, comp_len, comp_type;
	SizeT out_size;
	void *fdt_dst;
	u8 nvram[G3000T_NVRAM_SIZE];
	u8 cfever[G3000T_CFEVER_SIZE];
	bool has_cfever = false;
	char *saved_bootargs = NULL;
	int ret;

	g3000t_wdt_gpio_kick();

	/* Check whether legacy stock kfs_2 partition exists (absent in unified image layout) */
	mtd_probe_devices();
	{
		struct mtd_info *stock_mtd = get_mtd_device_nm(G3000T_STOCK_UBI_PART);

		if (IS_ERR(stock_mtd)) {
			printf("Unified image layout: stock '%s' partition is absent.\n",
			       G3000T_STOCK_UBI_PART);
			return -ENOENT;
		}
		put_mtd_device(stock_mtd);
	}

	/* 1. Ensure mtd12 bootflag = eRcOmM.022 so stock Linux mounts kfs_2 + lib_2 */
	ret = g3000t_ensure_bootflag_slot2();
	if (ret) {
		printf("Warning: bootflag update returned %d.\n", ret);
	}

	/* 2. Attach kfs_2 (mtd10) UBI read-only-intent and fetch vol_id=10 */
	ret = ubi_part((char *)G3000T_STOCK_UBI_PART, NULL);
	g3000t_wdt_gpio_kick();
	if (ret || !ubi_devices[0]) {
		printf("Failed to attach Stock 2024 UBI '%s' (%d).\n",
		       G3000T_STOCK_UBI_PART, ret);
		ret = -ENODEV;
		goto err_reattach;
	}

	ubi = ubi_devices[0];
	if (G3000T_VOL_FILESTRUCT_ID >= ubi->vtbl_slots ||
	    !ubi->volumes[G3000T_VOL_FILESTRUCT_ID]) {
		printf("Stock '%s' missing vol_id=%d (filestruct_full.bin).\n",
		       G3000T_STOCK_UBI_PART, G3000T_VOL_FILESTRUCT_ID);
		ret = -ENOENT;
		goto err_reattach;
	}

	vol = ubi->volumes[G3000T_VOL_FILESTRUCT_ID];
	fs_size = vol->used_bytes;
	if (!fs_size || (phys_addr_t)stage_addr + fs_size > safe_end) {
		printf("Invalid filestruct_full.bin size (%zu bytes).\n", fs_size);
		ret = -ENOMEM;
		goto err_reattach;
	}

	fs_buf = map_sysmem(stage_addr, fs_size);
	ret = ubi_volume_read(vol->name, (char *)fs_buf, 0, fs_size);
	g3000t_wdt_gpio_kick();
	if (ret) {
		printf("Failed to read stock '%s' (%d).\n", vol->name, ret);
		ret = g3000t_ubi_norm_err(ret);
		goto err_unmap;
	}

	/* 3. Extract 96858.dtb and vmlinux.lz with full Broadcom CRC32 verification */
	ret = g3000t_filestruct_find(fs_buf, fs_size, "96858.dtb",
				     &dtb_src, &dtb_len);
	if (ret) {
		printf("Stock 96858.dtb not found or corrupt (%d).\n", ret);
		goto err_unmap;
	}

	ret = g3000t_filestruct_find(fs_buf, fs_size, "vmlinux.lz",
				     &vmlz_src, &vmlz_len);
	if (ret) {
		printf("Stock vmlinux.lz not found or corrupt (%d).\n", ret);
		goto err_unmap;
	}

	/* 4. Validate 20-byte LE BRCM header & LZMA-alone decompress to 0x00080000 */
	if (vmlz_len < 33U || memcmp(vmlz_src + 12U, "BRCM", 4)) {
		puts("Invalid stock vmlinux.lz BRCM header.\n");
		ret = -EINVAL;
		goto err_unmap;
	}
	load_addr = get_unaligned_le32(vmlz_src + 0U) & 0x00ffffffU;
	entry_point = get_unaligned_le32(vmlz_src + 4U) & 0x00ffffffU;
	comp_len = get_unaligned_le32(vmlz_src + 8U);
	comp_type = get_unaligned_le32(vmlz_src + 16U);

	if (comp_type != 0 || 20U + (size_t)comp_len > vmlz_len ||
	    load_addr < G3000T_SPINTABLE_END ||
	    load_addr >= G3000T_CFE_FDT_DEFAULT_ADDR) {
		printf("Unsupported vmlinux.lz params (load=0x%x entry=0x%x type=%u len=%u).\n",
		       load_addr, entry_point, comp_type, comp_len);
		ret = -EINVAL;
		goto err_unmap;
	}

	out_size = (SizeT)(G3000T_CFE_FDT_DEFAULT_ADDR - load_addr);
	printf("Decompressing Stock 2024 vmlinux.lz (%u B) -> 0x%08x...\n",
	       comp_len, load_addr);
	g3000t_wdt_gpio_force_kick();
	ret = lzmaBuffToBuffDecompress((unsigned char *)(uintptr_t)load_addr,
				       &out_size, vmlz_src + 20U, comp_len);
	g3000t_wdt_gpio_kick();
	if (ret != 0) {
		printf("LZMA decompression of vmlinux.lz failed (%d).\n", ret);
		ret = -EIO;
		goto err_unmap;
	}

	if (out_size < 64U ||
	    get_unaligned_le32((const u8 *)(uintptr_t)(load_addr + 0x38U)) !=
	    G3000T_ARM64_IMAGE_MAGIC) {
		puts("Decompressed stock kernel lacks ARM64 Image magic.\n");
		ret = -EINVAL;
		goto err_unmap;
	}

	/* 5. Copy 96858.dtb to 0x00f00000 and inject /brcm_nvram + /brcm_cfever */
	if (dtb_len > G3000T_FDT_BUF_SIZE - 2048U) {
		ret = -ENOSPC;
		goto err_unmap;
	}
	fdt_dst = (void *)(uintptr_t)G3000T_CFE_FDT_DEFAULT_ADDR;
	ret = fdt_open_into(dtb_src, fdt_dst, G3000T_FDT_BUF_SIZE);
	if (ret) {
		printf("fdt_open_into(96858.dtb) failed (%d).\n", ret);
		ret = -EINVAL;
		goto err_unmap;
	}

	if (!g3000t_nvram_get(nvram, cfever, &has_cfever)) {
		g3000t_fdt_fixup_stock_reserved_mem(fdt_dst, nvram);
		ret = fdt_setprop(fdt_dst, 0, "brcm_nvram", nvram,
				  sizeof(nvram));
		if (ret)
			printf("Warning: failed to set /brcm_nvram (%d).\n", ret);
		if (has_cfever) {
			ret = fdt_setprop(fdt_dst, 0, "brcm_cfever", cfever,
					  sizeof(cfever));
			if (ret)
				printf("Warning: failed to set /brcm_cfever (%d).\n", ret);
		}
	} else {
		puts("Warning: NVRAM_DATA unavailable; booting stock without /brcm_nvram.\n");
	}

	unmap_sysmem(fs_buf);
	fs_buf = NULL;

	/* Preserve stock 96858.dtb chosen/bootargs by clearing U-Boot bootargs temporarily */
	if (env_get("bootargs")) {
		saved_bootargs = strdup(env_get("bootargs"));
		env_set("bootargs", NULL);
	}

	g3000t_led_apply(TEWA_LED_OFF);
	/* Rely on bootm_final() -> dm_remove_devices_active() on handoff */
	g3000t_wdt_gpio_force_kick();
	printf("Booting Stock 2024 Linux 4.1.52 (kernel=0x%08x %zu B, dtb=0x%08lx)...\n",
	       load_addr, (size_t)out_size, G3000T_CFE_FDT_DEFAULT_ADDR);
	ret = run_commandf("booti 0x%08x - 0x%08lx",
			   entry_point, G3000T_CFE_FDT_DEFAULT_ADDR);

	if (saved_bootargs) {
		env_set("bootargs", saved_bootargs);
		free(saved_bootargs);
	}
	return ret ? -EIO : 0;

err_unmap:
	if (fs_buf)
		unmap_sysmem(fs_buf);
err_reattach:
	(void)g3000t_ubi_attach_kfs1();
	return ret;
#else
	return -ENOSYS;
#endif
}

/* -------------------------------------------------------------------------
 * Web Recovery Entry & CLI Commands (`g3000t_boot`, `g3000t_recovery`, `dhcpd`)
 * ------------------------------------------------------------------------- */

int g3000t_run_recovery(void)
{
	g3000t_wdt_gpio_kick();
	(void)g3000t_apply_mac();
#if IS_ENABLED(CONFIG_CMD_HTTPD)
	return uboot_httpd_start(env_get_yesno("httpd_dhcp") != 0);
#else
	puts("This U-Boot was built without the HTTP recovery service.\n");
	return -ENOSYS;
#endif
}

void board_autoboot_fail(void)
{
	puts("Autoboot failed -> entering Sony G3000T Web Recovery\n");
	g3000t_run_recovery();
}

static int do_g3000t_boot(struct cmd_tbl *cmdtp, int flag, int argc,
			  char *const argv[])
{
	const char *once;
	char target[32];
	int ret;

	g3000t_wdt_gpio_kick();

	/* 1. Physical Reset button (GPIO 54, latched early or held now) -> Web Recovery */
	if (g3000t_reset_button_latched() || g3000t_reset_button_held()) {
		bool was_latched = g3000t_reset_button_latched();
		u32 raw = g3000t_reset_button_raw();

		g3000t_reset_button_clear_latch();
		printf("Reset button detected (GPIO54=%d, raw=0x%08x, latched=%d) -> entering Sony G3000T Web Recovery\n",
		       (raw & BIT(G3000T_GPIO_BTN_RESET % 32U)) ? 1 : 0,
		       raw, was_latched ? 1 : 0);
		g3000t_led_apply(TEWA_LED_IDLE);
		return g3000t_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}
	printf("G3000T Reset button (GPIO54): released (raw=0x%08x)\n",
	       g3000t_reset_button_raw());

	/* 2. Consume one-shot boot override if set */
	once = g3000t_env_get_boot_once();
	if (once && *once) {
		strlcpy(target, once, sizeof(target));
		g3000t_env_set_boot_once(NULL);
#if IS_ENABLED(CONFIG_CMD_UBI)
		if (!g3000t_ubi_attach_kfs1() &&
		    ubi_volume_exists(g3000t_vol_env()) &&
		    ubi_volume_exists(g3000t_vol_env_r()))
			(void)env_save();
#endif
		printf("One-shot boot target: %s\n", target);
	} else {
		const char *def = g3000t_env_get_boot_default();

		strlcpy(target, (def && *def) ? def : "openwrt",
			sizeof(target));
	}

	/* 3. Dispatch target with automatic fallback to Web Recovery */
	if (!strcmp(target, "openwrt")) {
		ret = g3000t_boot_openwrt();
		if (ret) {
			printf("OpenWrt boot failed (%d) -> entering Sony G3000T Web Recovery\n",
			       ret);
			return g3000t_run_recovery() ? CMD_RET_FAILURE :
						       CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(target, "stock")) {
		ret = g3000t_boot_stock();
		if (ret) {
			printf("Stock boot unavailable (%d) -> entering Sony G3000T Web Recovery\n",
			       ret);
			return g3000t_run_recovery() ? CMD_RET_FAILURE :
						       CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	return g3000t_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_boot, 1, 0, do_g3000t_boot,
	   "BCM685xx OpenWrt / Web Recovery boot dispatcher",
	   "");

U_BOOT_CMD(g3000t_boot, 1, 0, do_g3000t_boot,
	   "alias for bcm_boot (legacy Sony NSD-G3000T compatibility)",
	   "");

static int do_g3000t_recovery(struct cmd_tbl *cmdtp, int flag, int argc,
			      char *const argv[])
{
	return g3000t_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_recovery, 1, 0, do_g3000t_recovery,
	   "start BCM685xx HTTP recovery service", "");

U_BOOT_CMD(g3000t_recovery, 1, 0, do_g3000t_recovery,
	   "alias for bcm_recovery (legacy compatibility)", "");

static int do_dhcpd(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
#if IS_ENABLED(CONFIG_CMD_HTTPD)
	return uboot_httpd_start(true) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
#else
	puts("This U-Boot was built without the HTTP recovery service.\n");
	return CMD_RET_FAILURE;
#endif
}

U_BOOT_CMD(dhcpd, 1, 0, do_dhcpd,
	   "start HTTP recovery service with DHCP enabled", "");
