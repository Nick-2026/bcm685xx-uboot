// SPDX-License-Identifier: GPL-2.0+
/*
 * TEWA-1108V (Broadcom BCM68560_B1) GPIO/LED control, UBI boot mode,
 * dual-boot dispatcher (OpenWrt / Stock / Web Recovery), and serial commands.
 */

#include <autoboot.h>
#include <command.h>
#include <env.h>
#include <image.h>
#include <malloc.h>
#include <mapmem.h>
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
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"

DECLARE_GLOBAL_DATA_PTR;

/*
 * Core FLD bootloader chain & custom U-Boot persistence volumes:
 * NEVER deleted or overwritten, even during UBI rebuild.
 * Includes both unified board-agnostic names (`uboot`/`uboot_mode`/`uboot_env`*)
 * and legacy board-prefixed names (`tewa_*`, `hg5382a3_*`) for zero-breakage upgrades.
 */
static const char *const tewa_core_locked_vols[] = {
	"metadata1",
	"metadata2",
	"bootfs1",
	"bootfs2",
	BCM_VOL_UBOOT,
	BCM_VOL_MODE,
	BCM_VOL_ENV,
	BCM_VOL_ENV_R,
	BCM_LEGACY_TEWA_UBOOT,
	BCM_LEGACY_TEWA_MODE,
	BCM_LEGACY_TEWA_ENV,
	BCM_LEGACY_TEWA_ENV_R,
	BCM_LEGACY_HG_UBOOT,
	BCM_LEGACY_HG_MODE,
	BCM_LEGACY_HG_ENV,
	BCM_LEGACY_HG_ENV_R,
};

/*
 * Removable stock OS volumes (protected from accidental casual UBI removal,
 * cleanly removed by `ubi-rebuild` and restorable to original vol_id via
 * `restore-stock-vol`).
 */
static const struct {
	const char *name;
	int vol_id;
	bool dynamic;
} tewa_stock_os_vols[] = {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	{ "rootfs1", 4,  true },
	{ "rootfs2", 6,  true },
	{ "felix1",  7,  true },
	{ "felix2",  8,  true },
#else
	{ "apps",    0,  true },
	{ "rootfs1", 4,  true },
	{ "rootfs2", 6,  true },
	{ "data",    10, true },
	{ "bob",     13, true },
	{ "frwk1",   17, true },
	{ "frwk2",   18, true },
#endif
};

/* Front-panel active-LOW LED order for chasing marquee. */
static const unsigned int tewa_chase_leds[] = {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	TEWA_GPIO_LED_POWER,
	HG5382A3_LED_PON,
	HG5382A3_LED_LOS,
	HG5382A3_LED_LAN4,
	HG5382A3_LED_LAN3,
	HG5382A3_LED_LAN2,
	HG5382A3_LED_USB1,
	TEWA_GPIO_LED_USB2,
#else
	TEWA_GPIO_LED_POWER,
	TEWA_GPIO_LED_PON,
	TEWA_GPIO_LED_LOS,
	TEWA_GPIO_LED_WAN,
	TEWA_GPIO_LED_VOIP1,
	TEWA_GPIO_LED_LAN5,
#endif
};

static enum tewa_led_state tewa_led_cur = TEWA_LED_OFF;
static ulong tewa_led_ts;
static bool tewa_led_phase;
static int tewa_chase_pos;
static int tewa_chase_dir = 1;

static bool tewa_reset_pin_ready;
static bool tewa_reset_latched;
static bool tewa_reset_timing;
static ulong tewa_reset_press_ts;

/*
 * Runtime volume-name resolution:
 * Prefer unified board-agnostic names (`uboot`/`uboot_mode`/`uboot_env`/`uboot_env_r`),
 * seamlessly falling back to legacy `tewa_*` or `hg5382a3_*` volumes when an
 * already-migrated flash layout is detected.
 */
static const char *bcm_resolve_vol(const char *canonical,
				   const char *legacy_tewa,
				   const char *legacy_hg)
{
#if IS_ENABLED(CONFIG_CMD_UBI)
	if (ubi_devices[0]) {
		if (ubi_volume_exists(canonical))
			return canonical;
		if (legacy_tewa && ubi_volume_exists(legacy_tewa))
			return legacy_tewa;
		if (legacy_hg && ubi_volume_exists(legacy_hg))
			return legacy_hg;
	}
#endif
	return canonical;
}

const char *bcm_vol_uboot(void)
{
	return bcm_resolve_vol(BCM_VOL_UBOOT, BCM_LEGACY_TEWA_UBOOT,
			       BCM_LEGACY_HG_UBOOT);
}

const char *bcm_vol_mode(void)
{
	return bcm_resolve_vol(BCM_VOL_MODE, BCM_LEGACY_TEWA_MODE,
			       BCM_LEGACY_HG_MODE);
}

const char *bcm_vol_env(void)
{
	return bcm_resolve_vol(BCM_VOL_ENV, BCM_LEGACY_TEWA_ENV,
			       BCM_LEGACY_HG_ENV);
}

const char *bcm_vol_env_r(void)
{
	return bcm_resolve_vol(BCM_VOL_ENV_R, BCM_LEGACY_TEWA_ENV_R,
			       BCM_LEGACY_HG_ENV_R);
}

const char *env_ubi_get_vol_name(void)
{
	return bcm_vol_env();
}

const char *env_ubi_get_vol_name_redund(void)
{
	return bcm_vol_env_r();
}

const char *bcm_env_get_boot_default(void)
{
	const char *v = env_get("boot_default");

	if (v && *v)
		return v;
	v = env_get("tewa_boot_default");
	if (v && *v)
		return v;
	v = env_get("hg5382a3_boot_default");
	if (v && *v)
		return v;
	return NULL;
}

const char *bcm_env_get_boot_once(void)
{
	const char *v = env_get("boot_once");

	if (v && *v)
		return v;
	v = env_get("tewa_boot_once");
	if (v && *v)
		return v;
	v = env_get("hg5382a3_boot_once");
	if (v && *v)
		return v;
	return NULL;
}

void bcm_env_set_boot_default(const char *val)
{
	env_set("boot_default", val);
	env_set("tewa_boot_default", NULL);
	env_set("hg5382a3_boot_default", NULL);
}

void bcm_env_set_boot_once(const char *val)
{
	env_set("boot_once", val);
	env_set("tewa_boot_once", NULL);
	env_set("hg5382a3_boot_once", NULL);
}

bool tewa_is_core_locked_vol(const char *name)
{
	int i;

	if (!name || !*name)
		return false;

	for (i = 0; i < ARRAY_SIZE(tewa_core_locked_vols); i++) {
		if (!strcmp(name, tewa_core_locked_vols[i]))
			return true;
	}

	return false;
}

int tewa_stock_vol_spec(const char *name, int *vol_id_out, bool *dynamic_out)
{
	int i;

	if (!name || !*name)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(tewa_stock_os_vols); i++) {
		if (!strcmp(name, tewa_stock_os_vols[i].name)) {
			if (vol_id_out)
				*vol_id_out = tewa_stock_os_vols[i].vol_id;
			if (dynamic_out)
				*dynamic_out = tewa_stock_os_vols[i].dynamic;
			return 0;
		}
	}

	return -ENOENT;
}

bool tewa_is_protected_vol(const char *name)
{
	if (!name || !*name)
		return false;
	if (tewa_is_core_locked_vol(name))
		return true;
	if (!tewa_stock_vol_spec(name, NULL, NULL))
		return true;
	if (!strcmp(name, TEWA_VOL_FACTORY))
		return true;

	return false;
}

static void tewa_reset_button_ensure_init(void)
{
	unsigned int bank = TEWA_GPIO_BTN_RESET / 32;
	u32 bit = BIT(TEWA_GPIO_BTN_RESET % 32);

	if (!tewa_reset_pin_ready ||
	    (readl((void __iomem *)BCM6856_GPIO_DIR(bank)) & bit)) {
		bcm6856_set_pinmux(TEWA_GPIO_BTN_RESET,
				   BCM6856_PINMUX_GPIO_FUNC);
		clrbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
		udelay(20);
		tewa_reset_pin_ready = true;
	}
}

u32 tewa_reset_button_raw(void)
{
	unsigned int bank = TEWA_GPIO_BTN_RESET / 32;

	tewa_reset_button_ensure_init();
	return readl((void __iomem *)BCM6856_GPIO_DATA(bank));
}

bool tewa_reset_button_pressed(void)
{
	u32 bit = BIT(TEWA_GPIO_BTN_RESET % 32);

	/* Active LOW: 0 = pressed, 1 = released */
	return !(tewa_reset_button_raw() & bit);
}

bool tewa_reset_button_poll(void)
{
	if (tewa_reset_latched)
		return true;

	if (tewa_reset_button_pressed()) {
		if (!tewa_reset_timing) {
			tewa_reset_timing = true;
			tewa_reset_press_ts = get_timer(0);
		} else if (get_timer(tewa_reset_press_ts) >= 120) {
			tewa_reset_latched = true;
			return true;
		}
	} else {
		tewa_reset_timing = false;
	}

	return false;
}

bool tewa_reset_button_latched(void)
{
	return tewa_reset_latched;
}

void tewa_reset_button_clear_latch(void)
{
	tewa_reset_latched = false;
	tewa_reset_timing = false;
}

bool board_autoboot_skip_delay(void)
{
	return tewa_reset_button_poll();
}

static bool tewa_reset_button_held(void)
{
	int i;

	if (tewa_reset_latched)
		return true;

	/* Sample 5 times x 30ms (150ms debounce) if pressed at dispatch time. */
	for (i = 0; i < 5; i++) {
		if (!tewa_reset_button_pressed())
			return false;
		mdelay(30);
	}

	return true;
}

void tewa_led_set(unsigned int gpio, bool on)
{
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (TEWA_IS_BCLED(gpio)) {
		unsigned int b = TEWA_BCLED_BIT(gpio);
		u32 bit = BIT(b);

		if (on) {
			u32 sh = (b & 7U) * 4U;
			u32 v = readl((void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						       (b >> 3) * 4));
			writel(v & ~(0xfU << sh),
			       (void __iomem *)(BCM6856_LED_FLASH_RATE1 +
						(b >> 3) * 4));
			v = readl((void __iomem *)(BCM6856_LED_BRIGHT1 +
						   (b >> 3) * 4));
			writel((v & ~(0xfU << sh)) | (9U << sh),
			       (void __iomem *)(BCM6856_LED_BRIGHT1 +
						(b >> 3) * 4));
			setbits_32((void __iomem *)BCM6856_LED_SW_DATA, bit);
		} else {
			clrbits_32((void __iomem *)BCM6856_LED_SW_DATA, bit);
		}
		clrbits_32((void __iomem *)BCM6856_LED_PAR_POL, bit);
		clrbits_32((void __iomem *)BCM6856_LED_MASK, bit);
		return;
	}
#endif
	{
		unsigned int bank = gpio / 32;
		u32 bit = BIT(gpio % 32);

		/* Plain GPIO front-panel LEDs are active LOW: 0 = ON, 1 = OFF. */
		if (on)
			clrbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
		else
			setbits_32((void __iomem *)BCM6856_GPIO_DATA(bank), bit);
		setbits_32((void __iomem *)BCM6856_GPIO_DIR(bank), bit);
	}
}

static void tewa_led_set_all(bool on)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++)
		tewa_led_set(tewa_chase_leds[i], on);
}

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
extern u32 tewa_hw_get_port_link_mask(void);

static int hg5382a3_led_to_switch_port(unsigned int led_id)
{
	switch (led_id) {
	case HG5382A3_LED_LAN2:
		return 2;	/* UNIMAC2 / eth1 / EGPHY3 */
	case HG5382A3_LED_LAN3:
		return 1;	/* UNIMAC1 / eth2 / EGPHY2 */
	case HG5382A3_LED_LAN4:
		return 0;	/* UNIMAC0 / eth3 / EGPHY1 */
	default:
		return -1;
	}
}
#endif

static void tewa_led_show_index(int active_idx)
{
	int i;
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	u32 link_mask = tewa_hw_get_port_link_mask();
#endif

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++) {
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		int port = hg5382a3_led_to_switch_port(tewa_chase_leds[i]);

		/* Lock-free cached link state from Ethernet driver: zero MDIO race. */
		if (port >= 0 && (link_mask & BIT(port))) {
			tewa_led_set(tewa_chase_leds[i], true);
			continue;
		}
#endif
		tewa_led_set(tewa_chase_leds[i], i == active_idx);
	}
}

void tewa_led_boot_sweep(void)
{
	int i, step;

	for (i = 0; i < ARRAY_SIZE(tewa_chase_leds); i++) {
		tewa_led_show_index(i);
		for (step = 0; step < 3; step++) {
			mdelay(15);
			tewa_reset_button_poll();
		}
	}

	if (tewa_reset_button_latched()) {
		/* Immediate visual confirmation: all 6 LEDs ON briefly before recovery chase. */
		tewa_led_set_all(true);
		mdelay(120);
		tewa_led_apply(TEWA_LED_IDLE);
		return;
	}

	tewa_led_set_all(false);
	tewa_led_set(TEWA_GPIO_LED_POWER, true);
}

void tewa_led_apply(enum tewa_led_state state)
{
	tewa_led_cur = state;
	tewa_led_ts = get_timer(0);
	tewa_led_phase = true;

	switch (state) {
	case TEWA_LED_OFF:
		tewa_led_set_all(false);
		tewa_led_set(TEWA_GPIO_LED_POWER, true);
		break;
	case TEWA_LED_IDLE:
		/* Recovery idle: 6-LED back-and-forth chasing marquee. */
		tewa_chase_pos = 0;
		tewa_chase_dir = 1;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_BUSY:
		/* Flashing/busy: fast one-way 6-LED chase. */
		tewa_chase_pos = 0;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_DONE:
		/* Operation done: all 6 LEDs solid ON briefly, then resume idle chase. */
		tewa_led_set_all(true);
		break;
	case TEWA_LED_FAILED:
		/* Error: red LOS rapid blink only. */
		tewa_led_set_all(false);
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		tewa_led_set(HG5382A3_LED_LOS, true);
#else
		tewa_led_set(TEWA_GPIO_LED_LOS, true);
#endif
		break;
	}
}

void tewa_led_busy(size_t done, size_t total)
{
	(void)done;
	(void)total;

	if (tewa_led_cur != TEWA_LED_BUSY) {
		tewa_led_apply(TEWA_LED_BUSY);
		return;
	}

	tewa_led_poll();
}

void tewa_led_poll(void)
{
	int n = ARRAY_SIZE(tewa_chase_leds);

	switch (tewa_led_cur) {
	case TEWA_LED_IDLE:
		if (get_timer(tewa_led_ts) < 160)
			return;
		tewa_led_ts = get_timer(0);
		tewa_chase_pos += tewa_chase_dir;
		if (tewa_chase_pos >= n - 1) {
			tewa_chase_pos = n - 1;
			tewa_chase_dir = -1;
		} else if (tewa_chase_pos <= 0) {
			tewa_chase_pos = 0;
			tewa_chase_dir = 1;
		}
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_BUSY:
		if (get_timer(tewa_led_ts) < 65)
			return;
		tewa_led_ts = get_timer(0);
		tewa_chase_pos = (tewa_chase_pos + 1) % n;
		tewa_led_show_index(tewa_chase_pos);
		break;
	case TEWA_LED_DONE:
		if (get_timer(tewa_led_ts) < 2000)
			return;
		tewa_led_apply(TEWA_LED_IDLE);
		break;
	case TEWA_LED_FAILED:
		if (get_timer(tewa_led_ts) < 150)
			return;
		tewa_led_ts = get_timer(0);
		tewa_led_phase = !tewa_led_phase;
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
		tewa_led_set(HG5382A3_LED_LOS, tewa_led_phase);
#else
		tewa_led_set(TEWA_GPIO_LED_LOS, tewa_led_phase);
#endif
		break;
	default:
		return;
	}
}

#if IS_ENABLED(CONFIG_CMD_UBI)
static int tewa_ubi_norm_err(int ret)
{
	if (!ret)
		return 0;

	return ret > 0 ? -ret : ret;
}

int tewa_ubi_attach_image(void)
{
	int ret;

	if (ubi_devices[0] && ubi_devices[0]->mtd &&
	    !strcmp(ubi_devices[0]->mtd->name, TEWA_UBI_PART))
		return 0;

	ret = ubi_part((char *)TEWA_UBI_PART, NULL);
	if (ret || !ubi_devices[0])
		return ret < 0 ? ret : -ENODEV;

	return 0;
}

static int tewa_ensure_custom_vol(const char *name, int preferred_id,
				  int64_t size, bool dynamic, bool *created)
{
	struct ubi_device *ubi = ubi_devices[0];
	int vol_id = preferred_id;
	int ret;

	if (created)
		*created = false;

	if (!ubi)
		return -ENODEV;

	if (ubi_volume_exists(name))
		return 0;

	if (ubi->ro_mode)
		return -EROFS;

	if (vol_id < TEWA_UBI_MIN_CUSTOM_VOL_ID ||
	    vol_id >= ubi->vtbl_slots || ubi->volumes[vol_id]) {
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0)
			return -ENOSPC;
	}

	ret = ubi_volume_create_id(name, size, dynamic, vol_id);
	if (ret)
		return tewa_ubi_norm_err(ret);

	if (created)
		*created = true;

	return 0;
}

int tewa_mode_read(u32 *mode_out)
{
	const char *mode_vol;
	__le32 raw = 0;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	mode_vol = bcm_vol_mode();
	if (!ubi_volume_exists(mode_vol))
		return -ENOENT;

	ret = ubi_volume_read_quiet((char *)mode_vol, (char *)&raw, 0,
				    sizeof(raw));
	if (ret)
		return tewa_ubi_norm_err(ret);

	if (mode_out)
		*mode_out = le32_to_cpu(raw);

	return 0;
}

int tewa_mode_write(u32 mode)
{
	const char *mode_vol;
	__le32 raw = cpu_to_le32(mode);
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	mode_vol = bcm_vol_mode();
	ret = tewa_ensure_custom_vol(mode_vol, TEWA_VOL_MODE_ID,
				     (int64_t)ubi_devices[0]->leb_size,
				     true, NULL);
	if (ret)
		return ret;

	ret = ubi_volume_write((char *)mode_vol, &raw, 0, sizeof(raw));
	return tewa_ubi_norm_err(ret);
}

int tewa_init_persist_vols(void)
{
	const char *mode_vol, *env_vol, *env_r_vol;
	bool mode_created = false, env_created = false, env_r_created = false;
	int64_t one_leb;
	int ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_devices[0] || ubi_devices[0]->ro_mode)
		return -EROFS;

	one_leb = (int64_t)ubi_devices[0]->leb_size;
	mode_vol = bcm_vol_mode();
	env_vol = bcm_vol_env();
	env_r_vol = bcm_vol_env_r();

	ret = tewa_ensure_custom_vol(mode_vol, TEWA_VOL_MODE_ID,
				     one_leb, true, &mode_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", mode_vol, ret);
		return ret;
	}
	if (mode_created) {
		ret = tewa_mode_write(TEWA_MODE_CUSTOM);
		if (ret) {
			printf("Failed to initialize '%s' (%d).\n",
			       mode_vol, ret);
			return ret;
		}
	}

	ret = tewa_ensure_custom_vol(env_vol, TEWA_VOL_ENV_ID,
				     one_leb, true, &env_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", env_vol, ret);
		return ret;
	}

	ret = tewa_ensure_custom_vol(env_r_vol, TEWA_VOL_ENV_R_ID,
				     one_leb, true, &env_r_created);
	if (ret) {
		printf("Failed to create '%s' (%d).\n", env_r_vol, ret);
		return ret;
	}

	if (!env_get("httpd_dhcp"))
		env_set("httpd_dhcp", "1");
	if (!bcm_env_get_boot_default())
		bcm_env_set_boot_default("recovery");

	if (env_save()) {
		puts("Failed to save persistent UBI environment.\n");
		return -EIO;
	}
	/* Populate redundant slot too when freshly created. */
	if (env_r_created)
		(void)env_save();

	printf("Persistent volumes ready: %s (vol %d), %s (vol %d), %s (vol %d).\n",
	       mode_vol, TEWA_VOL_MODE_ID,
	       env_vol, TEWA_VOL_ENV_ID,
	       env_r_vol, TEWA_VOL_ENV_R_ID);

	return 0;
}

static void tewa_fac_copy_ascii(const u8 *src, size_t max_len, char *dst,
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

int tewa_factory_validate(const void *buf, size_t size,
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

	if (memcmp(raw + TEWA_FAC_HDR_MAGIC, TEWA_FACTORY_MAGIC,
		   TEWA_FACTORY_MAGIC_LEN) &&
	    memcmp(raw + TEWA_FAC_HDR_MAGIC, "BCM685XXFAC", 11))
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
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_GPON_SN, 16,
				    out->gpon_sn, sizeof(out->gpon_sn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_SN, 32,
				    out->device_sn, sizeof(out->device_sn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOARD_ID, 32,
				    out->board_id, sizeof(out->board_id));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_DEVICE_MODEL, 16,
				    out->device_model, sizeof(out->device_model));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_CHIPTYPE, 16,
				    out->bob_chiptype, sizeof(out->bob_chiptype));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_BOB_FCSN, 32,
				    out->bob_fcsn, sizeof(out->bob_fcsn));
		tewa_fac_copy_ascii(raw + TEWA_FAC_OFF_MFG_DATE, 16,
				    out->mfg_date, sizeof(out->mfg_date));
	}

	return 0;
}

int tewa_factory_read_info(struct tewa_factory_info *out)
{
	size_t used_size = 0;
	u8 *buf;
	int ret;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	if (!ubi_volume_exists(TEWA_VOL_FACTORY))
		return -ENOENT;

	out->present = true;
	if (ubi_volume_get_size(TEWA_VOL_FACTORY, &used_size, NULL))
		return 0;
	out->size = used_size;
	if (used_size != TEWA_FACTORY_IMAGE_SIZE)
		return 0;

	buf = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!buf)
		return -ENOMEM;

	ret = ubi_volume_read_quiet((char *)TEWA_VOL_FACTORY, (char *)buf, 0,
				    TEWA_FACTORY_IMAGE_SIZE);
	if (!ret)
		(void)tewa_factory_validate(buf, TEWA_FACTORY_IMAGE_SIZE, out);
	out->present = true;
	out->size = used_size;
	free(buf);

	return 0;
}

int tewa_factory_apply_mac(void)
{
	struct tewa_factory_info info;
	const char *cur = env_get("ethaddr");

	if (cur && *cur)
		return 0;

	if (tewa_factory_read_info(&info) || !info.valid || !info.has_mac)
		return -ENOENT;

	env_set("ethaddr", info.mac_str);
	printf("Applied factory base MAC %s from '%s' volume.\n",
	       info.mac_str, TEWA_VOL_FACTORY);
	return 0;
}

int tewa_factory_flash(const void *data, size_t size, void (*service)(void))
{
	static const char stage_name[] = "factory.new";
	struct tewa_factory_info info;
	struct ubi_device *ubi;
	u8 *verify;
	int vol_id, ret;

	ret = tewa_factory_validate(data, size, &info);
	if (ret) {
		printf("Invalid TEWA-1108V factory image (expected 65536 B with valid TEWA1108VFAC header & CRC32, err=%d).\n",
		       ret);
		return ret;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (ubi_volume_exists(stage_name)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(stage_name));
		if (ret)
			return ret;
	}

	vol_id = TEWA_VOL_FACTORY_ID;
	if (vol_id >= ubi->vtbl_slots || ubi->volumes[vol_id]) {
		vol_id = ubi_find_free_vol_id(TEWA_UBI_MIN_CUSTOM_VOL_ID);
		if (vol_id < 0)
			return -ENOSPC;
	}

	ret = tewa_ubi_norm_err(ubi_volume_create_id(stage_name,
						     TEWA_FACTORY_IMAGE_SIZE,
						     false, vol_id));
	if (ret) {
		printf("Failed to create staging volume '%s' (%d).\n",
		       stage_name, ret);
		return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)stage_name,
						 (void *)data, 0, size));
	if (ret) {
		ubi_volume_remove(stage_name);
		printf("Failed to write '%s' (%d).\n", stage_name, ret);
		return ret;
	}

	verify = malloc(TEWA_FACTORY_IMAGE_SIZE);
	if (!verify) {
		ubi_volume_remove(stage_name);
		return -ENOMEM;
	}
	ret = tewa_ubi_norm_err(ubi_volume_read_quiet((char *)stage_name,
						      (char *)verify, 0, size));
	if (ret || memcmp(verify, data, size)) {
		free(verify);
		ubi_volume_remove(stage_name);
		puts("Factory volume readback verification failed.\n");
		return -EIO;
	}
	free(verify);

	if (ubi_volume_exists(TEWA_VOL_FACTORY)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(TEWA_VOL_FACTORY));
		if (ret) {
			ubi_volume_remove(stage_name);
			return ret;
		}
	}
	ret = tewa_ubi_norm_err(ubi_volume_rename(stage_name, TEWA_VOL_FACTORY));
	if (ret)
		return ret;

	if (info.has_mac && !env_get("ethaddr")) {
		env_set("ethaddr", info.mac_str);
		if (ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
	}

	printf("Flashed '%s' static volume (vol_id=%d, 65536 B, verified): MAC=%s GPON_SN=%s BOB=%s\n",
	       TEWA_VOL_FACTORY, vol_id,
	       info.has_mac ? info.mac_str : "(unset)",
	       info.gpon_sn[0] ? info.gpon_sn : "-",
	       info.bob_chiptype[0] ? info.bob_chiptype : "-");

	return 0;
}

int tewa_rebuild_ubi(void (*service)(void))
{
	struct ubi_device *ubi;
	char name_copy[64];
	bool factory_existed;
	int i, removed = 0, ret;

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi)
		return -ENODEV;
	if (ubi->ro_mode)
		return -EROFS;

	/*
	 * FLD Secure safety precondition: never rebuild unless the mandatory
	 * TPL boot chain and persisted custom U-Boot are intact.
	 */
	if (!ubi_volume_exists("metadata1") || !ubi_volume_exists("metadata2") ||
	    (!ubi_volume_exists("bootfs1") && !ubi_volume_exists("bootfs2")) ||
	    !ubi_volume_exists(bcm_vol_uboot())) {
		printf("Refusing UBI rebuild: core FLD boot volumes (metadata1/2, bootfs1/2) or %s missing.\n",
		       bcm_vol_uboot());
		return -EPERM;
	}

	puts("Starting BCM68560 FLD-safe UBI rebuild...\n");
	printf("Preserving core locked volumes: metadata1, metadata2, bootfs1, bootfs2, %s, %s, %s, %s.\n",
	       bcm_vol_uboot(), bcm_vol_mode(), bcm_vol_env(), bcm_vol_env_r());

	for (i = 0; i < ubi->vtbl_slots; i++) {
		if (!ubi->volumes[i])
			continue;
		strlcpy(name_copy, ubi->volumes[i]->name, sizeof(name_copy));

		if (tewa_is_core_locked_vol(name_copy) ||
		    !strcmp(name_copy, TEWA_VOL_FACTORY)) {
			printf("  [KEEP] %s (vol_id=%d, %d PEBs)\n",
			       name_copy, ubi->volumes[i]->vol_id,
			       ubi->volumes[i]->reserved_pebs);
			continue;
		}

		printf("  [REMOVE] %s (vol_id=%d, %d PEBs)\n",
		       name_copy, ubi->volumes[i]->vol_id,
		       ubi->volumes[i]->reserved_pebs);
		ret = tewa_ubi_norm_err(ubi_volume_remove(name_copy));
		if (ret) {
			printf("Failed to remove '%s' (%d).\n", name_copy, ret);
			return ret;
		}
		removed++;
		if (service)
			service();
	}

	factory_existed = ubi_volume_exists(TEWA_VOL_FACTORY);
	if (!factory_existed) {
		ret = tewa_ensure_custom_vol(TEWA_VOL_FACTORY,
					     TEWA_VOL_FACTORY_ID,
					     TEWA_FACTORY_IMAGE_SIZE,
					     false, NULL);
		if (ret) {
			printf("Failed to create empty '%s' volume (%d).\n",
			       TEWA_VOL_FACTORY, ret);
			return ret;
		}
		puts("Created empty static 'factory' volume (64 KiB); import tewa-1108v-factory.bin next.\n");
	} else {
		puts("Preserved existing 'factory' volume.\n");
	}

	/* Ensure boot mode targets custom U-Boot recovery/OpenWrt, not removed stock OS. */
	if (ubi_volume_exists(bcm_vol_mode()))
		(void)tewa_mode_write(TEWA_MODE_CUSTOM);
	if (bcm_env_get_boot_default() &&
	    !strcmp(bcm_env_get_boot_default(), "stock")) {
		bcm_env_set_boot_default("recovery");
		if (ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
	}

	printf("UBI rebuild complete: removed %d volume(s), available space = %llu bytes (~%llu MiB, %d PEBs).\n",
	       removed,
	       (unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size,
	       ((unsigned long long)ubi->avail_pebs * (unsigned long long)ubi->leb_size) >> 20,
	       ubi->avail_pebs);

	return 0;
}

int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void))
{
	struct ubi_device *ubi;
	int vol_id = -1;
	bool dynamic = true;
	u64 avail_bytes, need_bytes;
	int ret;

	if (!name || !data || !size)
		return -EINVAL;
	if (tewa_is_core_locked_vol(name)) {
		printf("Refusing to modify core locked volume '%s'.\n", name);
		return -EPERM;
	}
	if (tewa_stock_vol_spec(name, &vol_id, &dynamic)) {
		printf("Unknown restorable stock volume '%s'.\n", name);
		return -EINVAL;
	}

	ret = tewa_ubi_attach_image();
	if (ret)
		return ret;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode)
		return -EROFS;

	if (vol_id >= ubi->vtbl_slots)
		return -EINVAL;
	if (ubi->volumes[vol_id] && strcmp(ubi->volumes[vol_id]->name, name)) {
		printf("Stock vol_id %d is currently occupied by '%s'; remove it first.\n",
		       vol_id, ubi->volumes[vol_id]->name);
		return -EEXIST;
	}

	avail_bytes = (u64)ubi->avail_pebs * (u64)ubi->leb_size;
	if (ubi_volume_exists(name))
		avail_bytes += (u64)ubi->volumes[vol_id]->reserved_pebs *
			       (u64)ubi->leb_size;
	need_bytes = ((u64)size + (u64)ubi->leb_size - 1ULL) /
		     (u64)ubi->leb_size * (u64)ubi->leb_size;
	if (need_bytes > avail_bytes) {
		printf("Insufficient UBI space for '%s': need %llu B, available %llu B.\n",
		       name, (unsigned long long)need_bytes,
		       (unsigned long long)avail_bytes);
		return -ENOSPC;
	}

	if (ubi_volume_exists(name)) {
		ret = tewa_ubi_norm_err(ubi_volume_remove(name));
		if (ret)
			return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_create_id(name, (int64_t)need_bytes,
						     dynamic, vol_id));
	if (ret) {
		printf("Failed to recreate stock volume '%s' (vol_id=%d, err=%d).\n",
		       name, vol_id, ret);
		return ret;
	}
	if (service)
		service();

	ret = tewa_ubi_norm_err(ubi_volume_write((char *)name, (void *)data,
						 0, size));
	if (ret) {
		printf("Failed to write stock volume '%s' (%d).\n", name, ret);
		return ret;
	}

	printf("Restored stock volume '%s' (vol_id=%d, %zu bytes written, reserved %llu bytes).\n",
	       name, vol_id, size, (unsigned long long)need_bytes);
	return 0;
}
#else
int tewa_ubi_attach_image(void)
{
	return -ENOSYS;
}

int tewa_mode_read(u32 *mode_out)
{
	return -ENOSYS;
}

int tewa_mode_write(u32 mode)
{
	return -ENOSYS;
}

int tewa_init_persist_vols(void)
{
	return -ENOSYS;
}

int tewa_factory_validate(const void *buf, size_t size,
			  struct tewa_factory_info *out)
{
	return -ENOSYS;
}

int tewa_factory_read_info(struct tewa_factory_info *out)
{
	return -ENOSYS;
}

int tewa_factory_flash(const void *data, size_t size, void (*service)(void))
{
	return -ENOSYS;
}

int tewa_factory_apply_mac(void)
{
	return -ENOSYS;
}

int tewa_rebuild_ubi(void (*service)(void))
{
	return -ENOSYS;
}

int tewa_restore_stock_vol(const char *name, const void *data, size_t size,
			   void (*service)(void))
{
	return -ENOSYS;
}
#endif /* CONFIG_CMD_UBI */

int tewa_boot_openwrt(void)
{
#if IS_ENABLED(CONFIG_CMD_UBI) && IS_ENABLED(CONFIG_FIT)
	ulong addr = env_get_ulong("loadaddr", 16, BCM_DEFAULT_LOADADDR);
	phys_addr_t safe_end = min_t(phys_addr_t,
				     gd->ram_base + gd->ram_size,
				     gd->start_addr_sp);
	size_t used_bytes = 0;
	void *buf;
	int ret;

	/*
	 * Legacy migration seeds wrote loadaddr=0x01000000 (which overlaps
	 * KERNEL_LOADADDR=0x02000000 / PMC@0x04000000 for FIT > 16 MiB).
	 * Clamp FIT staging to BCM_DEFAULT_LOADADDR (0x08000000) when below
	 * the safe staging boundary.
	 */
	if (addr < BCM_MIN_SAFE_FIT_ADDR)
		addr = BCM_DEFAULT_LOADADDR;

	ret = tewa_ubi_attach_image();
	if (ret) {
		printf("UBI attach '%s' failed (%d).\n", TEWA_UBI_PART, ret);
		return ret;
	}

	if (!ubi_volume_exists(TEWA_VOL_OWRT)) {
		printf("OpenWrt volume '%s' does not exist.\n", TEWA_VOL_OWRT);
		return -ENOENT;
	}

	ret = ubi_volume_get_size(TEWA_VOL_OWRT, &used_bytes, NULL);
	if (ret || !used_bytes) {
		printf("Cannot determine size of volume '%s' (%d).\n",
		       TEWA_VOL_OWRT, ret);
		return ret ? tewa_ubi_norm_err(ret) : -ENOENT;
	}

	if (addr < TEWA_UPLOAD_MIN_ADDR ||
	    (phys_addr_t)addr + used_bytes < (phys_addr_t)addr ||
	    (phys_addr_t)addr + used_bytes > safe_end) {
		printf("Volume '%s' (%zu bytes) does not fit at loadaddr 0x%lx.\n",
		       TEWA_VOL_OWRT, used_bytes, addr);
		return -ENOMEM;
	}

	buf = map_sysmem(addr, used_bytes);
	ret = ubi_volume_read((char *)TEWA_VOL_OWRT, (char *)buf, 0,
			      used_bytes);
	if (ret) {
		unmap_sysmem(buf);
		printf("Failed to read '%s' (%d).\n", TEWA_VOL_OWRT, ret);
		return tewa_ubi_norm_err(ret);
	}

	ret = fit_check_format(buf, used_bytes);
	unmap_sysmem(buf);
	if (ret) {
		printf("Volume '%s' is not a valid FIT image (%d).\n",
		       TEWA_VOL_OWRT, ret);
		return -EINVAL;
	}

	tewa_led_apply(TEWA_LED_OFF);
#if IS_ENABLED(CONFIG_DM_ETH) || IS_ENABLED(CONFIG_NET)
	eth_halt();
#endif
	printf("Booting OpenWrt FIT from '%s' at 0x%lx (%zu bytes)...\n",
	       TEWA_VOL_OWRT, addr, used_bytes);
	ret = run_commandf("bootm 0x%lx", addr);
	return ret ? -EIO : 0;
#else
	return -ENOSYS;
#endif
}

int tewa_boot_stock(bool permanent)
{
	u32 mode = permanent ? TEWA_MODE_STOCK_PERM : TEWA_MODE_STOCK_ONCE;
	int ret;

#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	if (!permanent) {
		puts("One-shot stock boot (ONCE) is not supported by HG5382A3 stock U-Boot (lacks mw); use stock-direct (STOK) instead.\n");
		return -EOPNOTSUPP;
	}
#endif

#if IS_ENABLED(CONFIG_CMD_UBI)
	if (!tewa_ubi_attach_image() &&
	    !ubi_volume_exists("rootfs1") && !ubi_volume_exists("rootfs2")) {
		puts("Stock rootfs1/rootfs2 volumes are absent (rebuilt UBI layout). Restore stock volumes before booting stock OS.\n");
		return -ENOENT;
	}
#endif

	ret = tewa_mode_write(mode);
	if (ret) {
		printf("Failed to write '%s' mode 0x%08x (%d).\n",
		       bcm_vol_mode(), mode, ret);
		return ret;
	}

	printf("Boot mode written to '%s': %s (0x%08x); resetting into stock firmware...\n",
	       bcm_vol_mode(),
	       permanent ? "stock-perm (STOK)" : "stock-once (ONCE)", mode);
	tewa_led_apply(TEWA_LED_OFF);
#if IS_ENABLED(CONFIG_DM_ETH) || IS_ENABLED(CONFIG_NET)
	eth_halt();
#endif
	flush();
	mdelay(100);
	do_reset(NULL, 0, 0, NULL);

	return 0;
}

int tewa_run_recovery(void)
{
	(void)tewa_factory_apply_mac();
#if IS_ENABLED(CONFIG_CMD_HTTPD)
	return uboot_httpd_start(env_get_yesno("httpd_dhcp") != 0);
#else
	puts("This U-Boot was built without the HTTP recovery service.\n");
	return -ENOSYS;
#endif
}

void board_autoboot_fail(void)
{
	puts("Autoboot failed -> entering TEWA Web Recovery\n");
	tewa_run_recovery();
}

static int do_tewa_boot(struct cmd_tbl *cmdtp, int flag, int argc,
			char *const argv[])
{
	const char *once;
	char target[32];
	int ret;

	/* 1. Physical Reset button (GPIO 82, latched from board_init/bootdelay or held now). */
	if (tewa_reset_button_latched() || tewa_reset_button_held()) {
		bool was_latched = tewa_reset_button_latched();
		u32 raw = tewa_reset_button_raw();

		tewa_reset_button_clear_latch();
		printf("Reset button detected (GPIO82=%d, raw=0x%08x, latched=%d) -> entering TEWA Web Recovery\n",
		       (raw & BIT(TEWA_GPIO_BTN_RESET % 32)) ? 1 : 0,
		       raw, was_latched ? 1 : 0);
		tewa_led_apply(TEWA_LED_IDLE);
		return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}
	printf("Reset button (GPIO82): released (raw=0x%08x)\n",
	       tewa_reset_button_raw());

	/*
	 * 1b. Unified one-shot custom/OpenWrt trial guard (`TRY1` = 0x54525931):
	 * Distinct from `ONCE` (0x4f4e4345 = one-shot stock!). When set, re-arm
	 * `STOK` BEFORE booting OpenWrt so any crash/power-cycle returns safely
	 * to stock firmware without needing a serial console.
	 */
	{
		u32 trial_mode = 0;

		if (tewa_mode_read(&trial_mode) == 0 &&
		    trial_mode == BCM_MODE_TRIAL_ONCE) {
			printf("One-shot trial cookie TRY1 detected in '%s': re-arming STOK guard before boot...\n",
			       bcm_vol_mode());
			(void)tewa_mode_write(BCM_MODE_STOCK_PERM);
		}
	}

	/* 2. Consume one-shot boot override if set. */
	once = bcm_env_get_boot_once();
	if (once && *once) {
		strlcpy(target, once, sizeof(target));
		bcm_env_set_boot_once(NULL);
#if IS_ENABLED(CONFIG_CMD_UBI)
		if (!tewa_ubi_attach_image() &&
		    ubi_volume_exists(bcm_vol_env()) &&
		    ubi_volume_exists(bcm_vol_env_r()))
			(void)env_save();
#endif
		printf("One-shot boot target: %s\n", target);
	} else {
		const char *def = bcm_env_get_boot_default();

		strlcpy(target, (def && *def) ? def : "recovery",
			sizeof(target));
	}

	/* 3. Dispatch target with automatic fallback to Web Recovery. */
	if (!strcmp(target, "openwrt")) {
		ret = tewa_boot_openwrt();
		if (ret) {
			printf("OpenWrt boot failed (%d) -> entering Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(target, "stock")) {
		ret = tewa_boot_stock(false);
		if (ret) {
			printf("Stock boot handoff failed (%d) -> entering Web Recovery\n",
			       ret);
			return tewa_run_recovery() ? CMD_RET_FAILURE :
						     CMD_RET_SUCCESS;
		}
		return CMD_RET_SUCCESS;
	}

	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_boot, 1, 0, do_tewa_boot,
	   "BCM685xx OpenWrt / Web Recovery boot dispatcher",
	   "");

U_BOOT_CMD(tewa_boot, 1, 0, do_tewa_boot,
	   "alias for bcm_boot (legacy TEWA-1108V bootcmd compatibility)",
	   "");

static int do_tewa_recovery(struct cmd_tbl *cmdtp, int flag, int argc,
			    char *const argv[])
{
	return tewa_run_recovery() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bcm_recovery, 1, 0, do_tewa_recovery,
	   "start BCM685xx HTTP recovery service", "");

U_BOOT_CMD(tewa_recovery, 1, 0, do_tewa_recovery,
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
