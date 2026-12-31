/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Broadcom BCM685xx (TEWA-1108V / FiberHome HG5382A3 / Sony NSD-G3000T)
 * unified recovery, dual-boot, GPIO, watchdog & UBI layout definitions.
 */
#ifndef __TEWA_RECOVERY_H
#define __TEWA_RECOVERY_H

#include <linux/types.h>
#include <stdbool.h>
#include <stddef.h>

/* Shared BCM6856 / BCM6858 GPIO & indirect Pinmux MMIO (0xff800500, Device-nGnRnE) */
#define BCM6856_GPIO_BASE		0xff800500UL
#define BCM6856_GPIO_DIR(bank)		(BCM6856_GPIO_BASE + 0x00UL + 4UL * (bank))
#define BCM6856_GPIO_DATA(bank)		(BCM6856_GPIO_BASE + 0x20UL + 4UL * (bank))
#define BCM6856_PINMUX_TEST		(BCM6856_GPIO_BASE + 0x54UL)
#define BCM6856_PINMUX_DATA		(BCM6856_GPIO_BASE + 0x58UL)
#define BCM6856_PINMUX_CTRL		(BCM6856_GPIO_BASE + 0x5cUL)
#define BCM6856_PINMUX_PER_LED_FUNC	2U
#define BCM6856_PINMUX_MDIO5_FUNC	3U
#define BCM6856_PINMUX_GPIO_FUNC	4U
#define BCM6856_PINMUX_LOAD_CMD		0x21U

/* BCM6858 uses func 5 for GPIO pinmux (except GPIO 80/81 which use func 4) */
#define BCM6858_PINMUX_GPIO_FUNC	5U
#define BCM6858_SOC_WDT_VAL		0xff802780UL
#define BCM6858_SOC_WDT_CTL		0xff802784UL

/*
 * Unified board-agnostic BCM685xx UBI partition, volume names, boot mode
 * cookies, and RAM load conventions (shared across all BCM6856/BCM6858 boards).
 */
#define BCM_UBI_PART			"image"
#define BCM_VOL_UBOOT			"uboot"
#define BCM_VOL_MODE			"uboot_mode"
#define BCM_VOL_ENV			"uboot_env"
#define BCM_VOL_ENV_R			"uboot_env_r"
#define BCM_VOL_OWRT			"owrt"
#define BCM_VOL_ROOTFS_DATA		"rootfs_data"
#define BCM_VOL_FACTORY			"factory"

/* Legacy volume names recognized automatically for zero-breakage upgrades */
#define BCM_LEGACY_TEWA_UBOOT		"tewa_uboot"
#define BCM_LEGACY_TEWA_MODE		"tewa_mode"
#define BCM_LEGACY_TEWA_ENV		"tewa_env"
#define BCM_LEGACY_TEWA_ENV_R		"tewa_env_r"
#define BCM_LEGACY_HG_UBOOT		"hg5382a3_uboot"
#define BCM_LEGACY_HG_MODE		"hg5382a3_mode"
#define BCM_LEGACY_HG_ENV		"hg5382a3_env"
#define BCM_LEGACY_HG_ENV_R		"hg5382a3_env_r"
#define BCM_LEGACY_G3000T_MODE		"g3000t_mode"
#define BCM_LEGACY_G3000T_ENV		"g3000t_env"
#define BCM_LEGACY_G3000T_ENV_R		"g3000t_env_r"

/*
 * Unified 4-byte LE boot mode cookies stored at offset 0 of `uboot_mode`:
 *   0x00000000 ("")    : normal boot into custom U-Boot
 *   0x4f4e4345 ("ONCE"): one-shot stock boot (OEM chain clears to 0 via mw+ubi write)
 *   0x53544f4b ("STOK"): permanent stock direct boot (skip custom U-Boot)
 *   0x54525931 ("TRY1"): one-shot OpenWrt/custom trial (custom U-Boot re-arms
 *                        STOK before bootm so a crash/power-cycle returns to stock)
 */
#define BCM_MODE_CUSTOM			0x00000000U
#define BCM_MODE_STOCK_ONCE		0x4f4e4345U	/* "ONCE" */
#define BCM_MODE_STOCK_PERM		0x53544f4bU	/* "STOK" */
#define BCM_MODE_TRIAL_ONCE		0x54525931U	/* "TRY1" */

/* Unified RAM staging defaults (PIE U-Boot TEXT_BASE=0x06000000, kernel=0x02000000, PMC=0x04000000) */
#define BCM_DEFAULT_LOADADDR		0x08000000UL
#define BCM_MIN_SAFE_FIT_ADDR		0x06000000UL

void bcm6856_set_pinmux(unsigned int pin, unsigned int func);

enum tewa_led_state {
	TEWA_LED_OFF = 0,
	TEWA_LED_IDLE,
	TEWA_LED_BUSY,
	TEWA_LED_DONE,
	TEWA_LED_FAILED,
};

struct tewa_factory_info;

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
/*
 * FiberHome HG5382A3 (968560REF, BCM68560_B1):
 *   Plain GPIO active-low LEDs: POWER (GPIO 51), USB2 (GPIO 55)
 *   BCA parallel LED controller @ 0xff800800: LAN4/USB1/LAN3/LAN2/VOIP/LOS/PON/WAN
 *   External 2.5G RTL8221B reset: GPIO 13 (active-low)
 *   MDIO5: pins 60/61 (func 3), Reset button: GPIO 82 (gpio2 bit 18, active-low)
 */
#define TEWA_GPIO_LED_POWER		51U
#define TEWA_GPIO_LED_USB2		55U
#define BCM_GPIO_EXT_PHY_RST		13U

#define BCM6856_LED_BASE		0xff800800UL
#define BCM6856_LED_GLB_CTRL		(BCM6856_LED_BASE + 0x00UL)
#define BCM6856_LED_MASK		(BCM6856_LED_BASE + 0x04UL)
#define BCM6856_LED_HW_EN		(BCM6856_LED_BASE + 0x08UL)
#define BCM6856_LED_FLASH_RATE1		(BCM6856_LED_BASE + 0x10UL)
#define BCM6856_LED_BRIGHT1		(BCM6856_LED_BASE + 0x20UL)
#define BCM6856_LED_SW_DATA		(BCM6856_LED_BASE + 0xb8UL)
#define BCM6856_LED_PAR_POL		(BCM6856_LED_BASE + 0xc0UL)
#define BCM6856_LED_SER_POL		(BCM6856_LED_BASE + 0xc4UL)

#define TEWA_BCLED_SHIFT		16U
#define TEWA_BCLED(bit)			((1U << TEWA_BCLED_SHIFT) | (bit))
#define TEWA_IS_BCLED(id)		(((id) >> TEWA_BCLED_SHIFT) & 1U)
#define TEWA_BCLED_BIT(id)		((id) & 31U)

#define HG5382A3_LED_LAN4		TEWA_BCLED(3)	/* pin 48 */
#define HG5382A3_LED_USB1		TEWA_BCLED(4)	/* pin 49 */
#define HG5382A3_LED_LAN3		TEWA_BCLED(5)	/* pin 50 */
#define HG5382A3_LED_LAN2		TEWA_BCLED(7)	/* pin 52 */
#define HG5382A3_LED_VOIP		TEWA_BCLED(8)	/* pin 53 */
#define HG5382A3_LED_LOS		TEWA_BCLED(11)	/* pin 56 (red) */
#define HG5382A3_LED_PON		TEWA_BCLED(12)	/* pin 57 */
#define HG5382A3_LED_WAN		TEWA_BCLED(14)	/* pin 59 (INTERNET) */

void hg5382a3_bca_leds_init(void);
bool hg5382a3_is_expanded(void);
void hg5382a3_invalidate_layout_cache(void);
int hg5382a3_expand_to_253m(void (*service)(void));
#else
/* Verified TEWA-1108V front-panel LEDs (&gpio0), 2.5G PHY RST (GPIO 23), MDIO5, Reset (GPIO 82) */
#define TEWA_GPIO_LED_VOIP1		2U
#define TEWA_GPIO_LED_LOS		13U
#define TEWA_GPIO_LED_LAN5		14U
#define TEWA_GPIO_LED_WAN		15U
#define TEWA_GPIO_LED_POWER		16U
#define TEWA_GPIO_LED_PON		17U
#define BCM_GPIO_EXT_PHY_RST		23U
#endif /* CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3 */

#define TEWA_GPIO_YT8821_RST		BCM_GPIO_EXT_PHY_RST
#define TEWA_PIN_MDIO5_MDC		60U
#define TEWA_PIN_MDIO5_MDIO		61U
#define TEWA_GPIO_BTN_RESET		82U

/*
 * Unified BCM68560 FLD UBI partition & custom volume conventions.
 *
 * Stock firmware occupies vol_id 0..19 ("apps", "metadata1/2", "bootfs1/2",
 * "rootfs1/2", "data", "bob", "frwk1/2", "felix1/2"). Every custom volume
 * MUST use vol_id >= 20 so TPL ubispl and stock Linux gluebi stay intact.
 */
#define TEWA_UBI_PART			BCM_UBI_PART
#define TEWA_UBI_MIN_CUSTOM_VOL_ID	20

#define TEWA_VOL_UBOOT			BCM_VOL_UBOOT
#define TEWA_VOL_UBOOT_ID		20
#define TEWA_VOL_MODE			BCM_VOL_MODE
#define TEWA_VOL_MODE_ID		21
#define TEWA_VOL_ENV			BCM_VOL_ENV
#define TEWA_VOL_ENV_ID			22
#define TEWA_VOL_ENV_R			BCM_VOL_ENV_R
#define TEWA_VOL_ENV_R_ID		23
#define TEWA_VOL_OWRT			BCM_VOL_OWRT
#define TEWA_VOL_OWRT_ID		24
#define TEWA_VOL_ROOTFS_DATA		BCM_VOL_ROOTFS_DATA
#define TEWA_VOL_ROOTFS_DATA_ID		25
#define TEWA_ROOTFS_DATA_MIN_PEBS	8
#define TEWA_VOL_FACTORY		BCM_VOL_FACTORY
#define TEWA_VOL_FACTORY_ID		26

#define TEWA_MODE_CUSTOM		BCM_MODE_CUSTOM
#define TEWA_MODE_STOCK_ONCE		BCM_MODE_STOCK_ONCE
#define TEWA_MODE_STOCK_PERM		BCM_MODE_STOCK_PERM
#define TEWA_MODE_TRIAL_ONCE		BCM_MODE_TRIAL_ONCE

/* RAM upload & validation bounds */
#define TEWA_DEFAULT_LOADADDR		BCM_DEFAULT_LOADADDR
#define TEWA_UPLOAD_MIN_ADDR		0x01000000UL
#define TEWA_UPLOAD_MAX_SIZE		(128U * 1024U * 1024U)
#define TEWA_UBOOT_MIN_SIZE		(64U * 1024U)
#define TEWA_UBOOT_MAX_SIZE		1200000U

/* Runtime volume-name & env resolvers (unified canonical with legacy fallback) */
const char *bcm_vol_uboot(void);
const char *bcm_vol_mode(void);
const char *bcm_vol_env(void);
const char *bcm_vol_env_r(void);
const char *bcm_env_get_boot_default(void);
const char *bcm_env_get_boot_once(void);
void bcm_env_set_boot_default(const char *val);
void bcm_env_set_boot_once(const char *val);

/* GPIO/LED helpers */
void tewa_led_set(unsigned int gpio, bool on);
void tewa_led_boot_sweep(void);
void tewa_led_apply(enum tewa_led_state state);
void tewa_led_busy(size_t done, size_t total);
void tewa_led_poll(void);
u32 tewa_reset_button_raw(void);
bool tewa_reset_button_pressed(void);
bool tewa_reset_button_poll(void);
bool tewa_reset_button_latched(void);
void tewa_reset_button_clear_latch(void);

/* UBI protection, factory data, rebuild, boot mode & dual-boot operations */
bool tewa_is_core_locked_vol(const char *name);
bool tewa_is_protected_vol(const char *name);
int tewa_stock_vol_spec(const char *name, int *vol_id_out, bool *dynamic_out);
int tewa_ubi_attach_image(void);
int tewa_mode_read(u32 *mode_out);
int tewa_mode_write(u32 mode);
int tewa_init_persist_vols(void);
int tewa_factory_validate(const void *buf, size_t size,
			  struct tewa_factory_info *out);
int tewa_factory_read_info(struct tewa_factory_info *out);
int tewa_factory_flash(const void *data, size_t size, void (*service)(void));
int tewa_factory_apply_mac(void);
int tewa_rebuild_ubi(void (*service)(void));
int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void));
int tewa_boot_openwrt(void);
int tewa_boot_stock(bool permanent);
int tewa_run_recovery(void);
#endif /* CONFIG_BCM685XX_BOARD_BCM6856_FLD */

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
/*
 * Verified Sony NSD-G3000T (BCM68580_B0 / 968580XREF) GPIOs:
 *   External hardware watchdog: GPIO 2 (func 5, output, toggle <= 2 s!)
 *   8 front-panel active-low LEDs (&gpio0): 12, 15, 4, 13, 14, 6, 7, 8
 *   3 active-low push buttons (&gpio1): Reset 54, WPS 53, Wi-Fi 40
 *   10G BCM84891L PHY enable: GPIO 55 (func 5, output HIGH)
 */
#define G3000T_GPIO_WDT			2U
#define G3000T_GPIO_LED_WAN		4U
#define G3000T_GPIO_LED_BLE		6U
#define G3000T_GPIO_LED_SMARTHOME	7U
#define G3000T_GPIO_LED_WPS		8U
#define G3000T_GPIO_LED_LINE		12U
#define G3000T_GPIO_LED_MODE_G		13U
#define G3000T_GPIO_LED_MODE_R		14U
#define G3000T_GPIO_LED_ALARM		15U
#define G3000T_GPIO_BTN_WIFI		40U
#define G3000T_GPIO_BTN_WPS		53U
#define G3000T_GPIO_BTN_RESET		54U
#define G3000T_GPIO_XGPHY_EN		55U

/* Sony NSD-G3000T unified BCM685xx UBI / MTD conventions */
#define G3000T_UBI_PART			BCM_UBI_PART
#define G3000T_MTD_FACTORY		"factory"
#define G3000T_STOCK_UBI_PART		"kfs_2"
#define G3000T_MTD_CFEROM		"cferom"
#define G3000T_MTD_BOOTFLAG		"bootflag"

#define G3000T_VOL_OWRT			BCM_VOL_OWRT
#define G3000T_VOL_OWRT_ID		0
#define G3000T_VOL_ENV			BCM_VOL_ENV
#define G3000T_VOL_ENV_ID		1
#define G3000T_VOL_ENV_R		BCM_VOL_ENV_R
#define G3000T_VOL_ENV_R_ID		2
#define G3000T_VOL_MODE			BCM_VOL_MODE
#define G3000T_VOL_MODE_ID		3
#define G3000T_VOL_FACTORY		BCM_VOL_FACTORY
#define G3000T_VOL_FACTORY_ID		4
#define G3000T_VOL_ROOTFS_DATA		BCM_VOL_ROOTFS_DATA
#define G3000T_VOL_ROOTFS_DATA_ID	5
#define G3000T_VOL_FILESTRUCT		"filestruct_full.bin"
#define G3000T_VOL_FILESTRUCT_ID	10
#define G3000T_ROOTFS_DATA_MIN_PEBS	8

/* 4-byte LE boot mode cookie stored at offset 0 of `uboot_mode` (or legacy `g3000t_mode`) */
#define G3000T_MODE_OPENWRT		BCM_MODE_CUSTOM
#define G3000T_MODE_STOCK_ONCE		BCM_MODE_STOCK_ONCE
#define G3000T_MODE_STOCK_PERM		BCM_MODE_STOCK_PERM

/* RAM & CFE handoff bounds (preserve 0x00000000..0x0001ffff spin-table!) */
#define G3000T_SPINTABLE_END		0x00020000UL
#define G3000T_STOCK_KERNEL_ADDR	0x00080000UL
#define G3000T_CFE_FDT_DEFAULT_ADDR	0x00f00000UL
#define G3000T_DEFAULT_LOADADDR		BCM_DEFAULT_LOADADDR
#define G3000T_UPLOAD_MIN_ADDR		0x02000000UL
#define G3000T_UPLOAD_MAX_SIZE		(128U * 1024U * 1024U)

/* CFE NVRAM_DATA layout inside mtd0 (cferom) */
#define G3000T_NVRAM_SIZE		1024U
#define G3000T_CFEVER_SIZE		10U
#define G3000T_NVRAM_PRIMARY_OFF	0x00010580UL
#define G3000T_CFEVER_PRIMARY_OFF	0x00010570UL
#define G3000T_NVRAM_VERSION		6U
#define G3000T_NVRAM_OFF_BOARD_ID	0x104U
#define G3000T_NVRAM_OFF_BASE_MAC	0x120U
#define G3000T_NVRAM_OFF_CHECKSUM	0x3fcU

extern ulong g3000t_cfe_fdt_addr;

/* Runtime volume-name & env resolvers (unified canonical with legacy g3000t_* fallback) */
const char *g3000t_vol_mode(void);
const char *g3000t_vol_env(void);
const char *g3000t_vol_env_r(void);
const char *g3000t_env_get_boot_default(void);
const char *g3000t_env_get_boot_once(void);
void g3000t_env_set_boot_default(const char *val);
void g3000t_env_set_boot_once(const char *val);

/* Critical External GPIO 2 Watchdog servicing */
void g3000t_wdt_gpio_init(void);
void g3000t_wdt_gpio_register_cyclic(void);
void g3000t_wdt_gpio_kick(void);
void g3000t_wdt_gpio_force_kick(void);

/* Prior-stage CFE FDT capture & NVRAM / MAC helpers */
void g3000t_capture_cfe_fdt(void);
int g3000t_nvram_get(u8 nvram_out[G3000T_NVRAM_SIZE],
		     u8 cfever_out[G3000T_CFEVER_SIZE],
		     bool *has_cfever_out);
int g3000t_apply_mac(void);

/* 8-LED marquee & Reset button */
void g3000t_led_set(unsigned int gpio, bool on);
void g3000t_led_boot_sweep(void);
void g3000t_led_apply(enum tewa_led_state state);
void g3000t_led_busy(size_t done, size_t total);
void g3000t_led_poll(void);
u32 g3000t_reset_button_raw(void);
bool g3000t_reset_button_pressed(void);
bool g3000t_reset_button_poll(void);
bool g3000t_reset_button_latched(void);
void g3000t_reset_button_clear_latch(void);

/* Protection, persistence, factory & dual-boot */
bool g3000t_is_protected_mtd(const char *name);
bool g3000t_is_protected_vol(const char *name);
int g3000t_ubi_attach_kfs1(void);
int g3000t_find_free_vol_id(int preferred_id);
int g3000t_mode_read(u32 *mode_out);
int g3000t_mode_write(u32 mode);
int g3000t_init_persist_vols(void);
int g3000t_factory_validate(const void *buf, size_t size,
			    struct tewa_factory_info *out);
int g3000t_factory_read_info(struct tewa_factory_info *out);
int g3000t_factory_flash(const void *data, size_t size, void (*service)(void));
int g3000t_ensure_rootfs_data(void);
int g3000t_boot_openwrt(void);
int g3000t_boot_stock(void);
int g3000t_run_recovery(void);
#endif /* CONFIG_BCM685XX_BOARD_SONY_G3000T */

#endif /* __TEWA_RECOVERY_H */
