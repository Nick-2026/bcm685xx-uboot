// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Sony NSD-G3000T (BCM68580_B0) board hooks for the lwIP HTTP management
 * and Web Recovery service.
 */

#include <command.h>
#include <env.h>
#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <memalign.h>
#include <net.h>
#include <net/httpd-board.h>
#include <stdio.h>
#include <ubi_uboot.h>
#include <version_string.h>
#include <asm/global_data.h>
#include <asm/unaligned.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "bcm685xx_factory.h"
#include "bcm685xx_recovery.h"
#include "bcm685xx_stock_restore.h"

DECLARE_GLOBAL_DATA_PTR;

#define G3000T_ARM64_IMAGE_MAGIC	0x644d5241U	/* "ARM\x64" */
#define G3000T_WRITE_CHUNK		0x40000U	/* 256 KiB per service() */

static char g3000t_job_op[32];
static char g3000t_job_mode[24];
static u64 g3000t_job_offset;
static u64 g3000t_job_total_size;

extern const char *tewa_hw_ext_phy_name(void);

static int g3000t_ubi_norm_err(int ret)
{
	if (!ret)
		return 0;

	return ret > 0 ? -ret : ret;
}

static void g3000t_http_led(enum httpd_led_state state)
{
	switch (state) {
	case HTTPD_LED_OFF:
		g3000t_led_apply(TEWA_LED_OFF);
		break;
	case HTTPD_LED_BUSY:
		g3000t_led_apply(TEWA_LED_BUSY);
		break;
	case HTTPD_LED_DONE:
		g3000t_led_apply(TEWA_LED_DONE);
		break;
	case HTTPD_LED_FAILED:
		g3000t_led_apply(TEWA_LED_FAILED);
		break;
	case HTTPD_LED_IDLE:
	default:
		g3000t_led_apply(TEWA_LED_IDLE);
		break;
	}
}

static void g3000t_http_led_busy(size_t done, size_t total)
{
	g3000t_led_busy(done, total);
}

static void g3000t_http_poll(void)
{
	g3000t_wdt_gpio_kick();
	g3000t_led_poll();
}

static const char *g3000t_mode_string(bool ubi_ready)
{
	u32 mode = 0;

	if (!ubi_ready || !ubi_volume_exists(g3000t_vol_mode()))
		return "none";

	if (g3000t_mode_read(&mode))
		return "none";

	if (mode == G3000T_MODE_STOCK_ONCE)
		return "stock-once";
	if (mode == G3000T_MODE_STOCK_PERM)
		return "stock";

	return "openwrt";
}

static void g3000t_http_info(struct http_json *json)
{
	struct ubi_device *ubi = ubi_devices[0];
	bool ubi_ready = ubi && ubi->mtd &&
			 !strcmp(ubi->mtd->name, G3000T_UBI_PART);
	u64 free_bytes = 0;
	bool owrt_present = false;
	size_t owrt_size = 0;
	bool rootfs_data_present = false;
	size_t rootfs_data_size = 0;
	bool env_present = false;
	struct tewa_factory_info fac;
	const char *env_vol = g3000t_vol_env();
	const char *env_r_vol = g3000t_vol_env_r();
	const char *mode_vol = g3000t_vol_mode();
	const char *boot_default = g3000t_env_get_boot_default();
	const char *boot_once = g3000t_env_get_boot_once();
	const char *mode_str;
	char ports_buf[96];

	memset(&fac, 0, sizeof(fac));

	if (ubi_ready) {
		if (ubi->avail_pebs > 0)
			free_bytes = (u64)ubi->avail_pebs * (u64)ubi->leb_size;

		if (ubi_volume_exists(G3000T_VOL_OWRT)) {
			owrt_present = true;
			if (ubi_volume_get_size(G3000T_VOL_OWRT, &owrt_size,
						NULL))
				owrt_size = 0;
		}
		if (ubi_volume_exists(G3000T_VOL_ROOTFS_DATA)) {
			rootfs_data_present = true;
			if (ubi_volume_get_size(G3000T_VOL_ROOTFS_DATA, NULL,
						&rootfs_data_size))
				rootfs_data_size = 0;
		}
		env_present = ubi_volume_exists(env_vol) &&
			      ubi_volume_exists(env_r_vol);
		(void)g3000t_factory_read_info(&fac);
	}
	mode_str = g3000t_mode_string(ubi_ready);

	json_printf(json, ",\"board_id\":\"sony-g3000t\",\"board_name\":\"Sony NSD-G3000T\"");
	json_printf(json, ",\"soc\":\"BCM68580_B0\",\"boot_cmd\":\"bcm_boot\"");
	json_printf(json, ",\"env_vol\":");
	json_string(json, env_vol);
	json_printf(json, ",\"env_r_vol\":");
	json_string(json, env_r_vol);
	json_printf(json, ",\"mode_vol\":");
	json_string(json, mode_vol);
	json_printf(json, ",\"uboot_vol\":\"filestruct_cfe.bin\"");
	json_printf(json, ",\"led_count\":8,\"supports_rebuild\":false,\"supports_dualboot_stock\":false");
	json_printf(json, ",\"supports_return_to_stock\":false,\"supports_stock_direct\":false,\"supports_uboot_update\":false");
	json_printf(json, ",\"protected_mtds\":[\"cferom\",\"flash_map\",\"cferam1\",\"factory\",\"image\",\"reserved_bbt\"]");
	json_printf(json, ",\"protected_vols\":[");
	json_string(json, env_vol);
	json_printf(json, ",");
	json_string(json, env_r_vol);
	json_printf(json, ",");
	json_string(json, mode_vol);
	json_printf(json, ",\"factory\",\"filestruct_full.bin\"]");
	json_printf(json, ",\"stock_os_vols\":[]");
	json_printf(json, ",\"factory_backup_targets\":[\"cferom\",\"flash_map\",\"factory\"]");
	json_printf(json, ",\"stock_backup_targets\":[\"cferom\",\"flash_map\",\"cferam1\",\"factory\"]");

	json_printf(json, ",\"project_version\":");
	json_string(json, "Sony NSD-G3000T U-Boot 2026.07");
	json_printf(json, ",\"build_commit\":");
	json_string(json, version_string);

	snprintf(ports_buf, sizeof(ports_buf),
		 "3\xc3\x97" "1G QEGPHY + %s (LPORT/XRDP)",
		 tewa_hw_ext_phy_name());
	json_printf(json, ",\"ports\":");
	json_string(json, ports_buf);

	json_printf(json, ",\"ubi_part\":");
	json_string(json, G3000T_UBI_PART);
	json_printf(json, ",\"ubi_free_bytes\":%llu",
		    (unsigned long long)free_bytes);
	json_printf(json, ",\"owrt_present\":%s,\"owrt_size\":%zu",
		    owrt_present ? "true" : "false", owrt_size);
	json_printf(json, ",\"rootfs_data_present\":%s,\"rootfs_data_size\":%zu",
		    rootfs_data_present ? "true" : "false", rootfs_data_size);
	json_printf(json, ",\"uboot_present\":false,\"uboot_size\":0");
	json_printf(json, ",\"env_present\":%s",
		    env_present ? "true" : "false");
	json_printf(json, ",\"boot_mode\":");
	json_string(json, mode_str);
	json_printf(json, ",\"tewa_uboot_present\":false,\"tewa_uboot_size\":0");
	json_printf(json, ",\"tewa_env_present\":%s",
		    env_present ? "true" : "false");
	json_printf(json, ",\"stock_rootfs_present\":false,\"stock_apps_present\":false");
	json_printf(json, ",\"stock_bob_present\":false,\"stock_data_present\":false");
	json_printf(json, ",\"factory_present\":%s,\"factory_valid\":%s,\"factory_size\":%zu",
		    fac.present ? "true" : "false",
		    fac.valid ? "true" : "false", fac.size);
	json_printf(json, ",\"factory_mac\":");
	json_string(json, fac.has_mac ? fac.mac_str : (env_get("ethaddr") ?: ""));
	json_printf(json, ",\"factory_gpon_sn\":");
	json_string(json, fac.gpon_sn);
	json_printf(json, ",\"factory_device_sn\":");
	json_string(json, fac.device_sn);
	json_printf(json, ",\"factory_board_id\":");
	json_string(json, fac.board_id[0] ? fac.board_id : "968580XREF");
	json_printf(json, ",\"factory_bob_chip\":");
	json_string(json, fac.bob_chiptype);
	json_printf(json, ",\"factory_bob_fcsn\":");
	json_string(json, fac.bob_fcsn);
	json_printf(json, ",\"factory_bosa_cal_len\":%u,\"factory_scratchpad_len\":%u",
		    fac.bosa_cal_len, fac.scratchpad_len);
	json_printf(json, ",\"tewa_mode\":");
	json_string(json, mode_str);
	json_printf(json, ",\"boot_default\":");
	json_string(json, (boot_default && *boot_default) ? boot_default : "openwrt");
	json_printf(json, ",\"boot_once\":");
	json_string(json, boot_once ? boot_once : "");
	{
		u64 rs = 0, re = 0, fs = 0;

		if (!bcm_stock_restore_get_bounds(&rs, &re, &fs)) {
			json_printf(json,
				    ",\"supports_whole_restore\":true,\"whole_restore_start\":%llu,\"whole_restore_end\":%llu,\"whole_restore_flash_size\":%llu",
				    (unsigned long long)rs,
				    (unsigned long long)re,
				    (unsigned long long)fs);
		}
	}
}

static bool g3000t_http_upload_allowed(const char *uri, int content_len)
{
	if (!strcmp(uri, "/api/upload-all-flash"))
		return false;
	if (!strcmp(uri, "/api/upload"))
		return content_len > 0 && content_len <= G3000T_UPLOAD_MAX_SIZE;

	return true;
}

static bool g3000t_http_upload_safe(ulong addr, size_t size)
{
	phys_addr_t ram_end = gd->ram_base + gd->ram_size;
	phys_addr_t safe_end = min_t(phys_addr_t, ram_end, gd->start_addr_sp);
	phys_addr_t end = (phys_addr_t)addr + size;

	if (!size || end <= (phys_addr_t)addr)
		return false;

	return addr >= G3000T_UPLOAD_MIN_ADDR && end <= safe_end;
}

static int g3000t_http_boot_upload(ulong addr, size_t size)
{
	const u8 *buf;
	ulong fdt;

	if (!size || !g3000t_http_upload_safe(addr, size))
		return -EINVAL;

	buf = map_sysmem(addr, size);
	if (fit_check_format(buf, size) == 0) {
		unmap_sysmem(buf);
		g3000t_led_apply(TEWA_LED_OFF);
		g3000t_wdt_gpio_force_kick();
		return run_commandf("bootm 0x%lx", addr);
	}

	if (size >= 64 &&
	    get_unaligned_le32(buf + 0x38) == G3000T_ARM64_IMAGE_MAGIC) {
		unmap_sysmem(buf);
		fdt = env_get_ulong("fdtaddr", 16, 0);
		if (!fdt)
			fdt = env_get_ulong("fdtcontroladdr", 16, 0);
		if (!fdt && gd->fdt_blob)
			fdt = (ulong)map_to_sysmem(gd->fdt_blob);
		if (!fdt)
			return -EINVAL;
		g3000t_led_apply(TEWA_LED_OFF);
		g3000t_wdt_gpio_force_kick();
		return run_commandf("booti 0x%lx - 0x%lx", addr, fdt);
	}

	unmap_sysmem(buf);
	puts("Uploaded image is not a valid FIT or ARM64 Image.\n");
	return -EINVAL;
}

static int g3000t_http_install_system(ulong addr, size_t size,
				      void (*service)(void))
{
	static const char staging[] = G3000T_VOL_OWRT ".new";
	struct ubi_device *ubi;
	const void *data;
	const u8 *src;
	size_t off, chunk;
	size_t old_rsvd_bytes = 0, data_rsvd_bytes = 0;
	int need_pebs, old_pebs = 0, data_pebs = 0, vol_id, ret;

	if (!size || !g3000t_http_upload_safe(addr, size))
		return -EINVAL;

	data = map_sysmem(addr, size);
	if (fit_check_format(data, size)) {
		puts("Uploaded image is not a valid FIT firmware.\n");
		unmap_sysmem(data);
		return -EINVAL;
	}

	ret = g3000t_ubi_attach_kfs1();
	if (ret)
		goto out_unmap;

	ubi = ubi_devices[0];
	if (!ubi || ubi->ro_mode) {
		ret = -EROFS;
		goto out_unmap;
	}

	if (ubi_volume_exists(staging)) {
		ret = g3000t_ubi_norm_err(ubi_volume_remove(staging));
		if (ret)
			goto out_unmap;
	}

	need_pebs = DIV_ROUND_UP(size, (size_t)ubi->leb_size);
	if (ubi_volume_exists(G3000T_VOL_OWRT) &&
	    !ubi_volume_get_size(G3000T_VOL_OWRT, NULL, &old_rsvd_bytes))
		old_pebs = DIV_ROUND_UP(old_rsvd_bytes, (size_t)ubi->leb_size);
	if (ubi_volume_exists(G3000T_VOL_ROOTFS_DATA) &&
	    !ubi_volume_get_size(G3000T_VOL_ROOTFS_DATA, NULL, &data_rsvd_bytes))
		data_pebs = DIV_ROUND_UP(data_rsvd_bytes, (size_t)ubi->leb_size);

	if (ubi->avail_pebs < need_pebs) {
		if (ubi->avail_pebs + old_pebs >= need_pebs) {
			ret = g3000t_ubi_norm_err(ubi_volume_remove(G3000T_VOL_OWRT));
			if (ret)
				goto out_unmap;
		} else if (data_pebs > 0 &&
			   ubi->avail_pebs + old_pebs + data_pebs >=
			   need_pebs + G3000T_ROOTFS_DATA_MIN_PEBS) {
			ret = g3000t_ubi_norm_err(ubi_volume_remove(G3000T_VOL_ROOTFS_DATA));
			if (ret)
				goto out_unmap;
			if (ubi->avail_pebs < need_pebs && old_pebs > 0) {
				ret = g3000t_ubi_norm_err(ubi_volume_remove(G3000T_VOL_OWRT));
				if (ret)
					goto out_unmap;
			}
		} else {
			printf("Insufficient space in %s: need %d PEBs, have %d free.\n",
			       G3000T_UBI_PART, need_pebs, ubi->avail_pebs);
			ret = -ENOSPC;
			goto out_unmap;
		}
		if (ubi->avail_pebs < need_pebs) {
			ret = -ENOSPC;
			goto out_unmap;
		}
	}

	vol_id = g3000t_find_free_vol_id(G3000T_VOL_OWRT_ID);
	if (vol_id < 0) {
		ret = vol_id;
		goto out_unmap;
	}

	ret = g3000t_ubi_norm_err(ubi_volume_create_id(staging, (int64_t)size,
						       false, vol_id));
	if (ret)
		goto out_unmap;

	/*
	 * Stream the static volume in 256 KiB chunks so lwIP service(),
	 * LED marquee, and GPIO 2 watchdog keep running during a 33 MiB flash.
	 * On the final chunk ubi_volume_continue_write() runs full-volume UBI
	 * static CRC32 verification (ubi_check_volume()) and returns -EIO on
	 * any corruption, eliminating a redundant second full-NAND readback.
	 */
	src = data;
	for (off = 0; off < size; off += chunk) {
		chunk = min_t(size_t, G3000T_WRITE_CHUNK, size - off);
		if (off + chunk >= size)
			g3000t_wdt_gpio_force_kick();
		else
			g3000t_wdt_gpio_kick();

		if (off == 0)
			ret = g3000t_ubi_norm_err(
				ubi_volume_begin_write((char *)staging,
						       (void *)src,
						       chunk, size));
		else
			ret = g3000t_ubi_norm_err(
				ubi_volume_continue_write((char *)staging,
							  (void *)(src + off),
							  chunk));
		if (ret) {
			ubi_volume_remove(staging);
			goto out_unmap;
		}
		g3000t_led_busy(off + chunk, size);
		if (service)
			service();
	}

	if (ubi_volume_exists(G3000T_VOL_OWRT)) {
		ret = g3000t_ubi_norm_err(ubi_volume_remove(G3000T_VOL_OWRT));
		if (ret)
			goto out_unmap;
	}

	ret = g3000t_ubi_norm_err(ubi_volume_rename(staging, G3000T_VOL_OWRT));
	if (ret)
		goto out_unmap;

	printf("Installed OpenWrt FIT to '%s:%s' (vol_id=%d, %zu bytes, UBI-CRC verified).\n",
	       G3000T_UBI_PART, G3000T_VOL_OWRT, vol_id, size);
	(void)g3000t_ensure_rootfs_data();

out_unmap:
	unmap_sysmem(data);
	return ret;
}

static bool g3000t_boot_mode_valid(const char *mode, bool allow_empty)
{
	if (!mode)
		return false;
	if (!*mode)
		return allow_empty;
	return !strcmp(mode, "openwrt") || !strcmp(mode, "recovery");
}

static int g3000t_http_job_parse(struct http_json_request *request,
				 const char *operation, bool upload_ready)
{
	char kind[16], target[64];

	if (!strcmp(operation, "nand-scrub") ||
	    !strcmp(operation, "flash-all") ||
	    !strcmp(operation, "flash-uboot") ||
	    !strcmp(operation, "ubi-rebuild"))
		return -EPERM;

	if (!strcmp(operation, "write")) {
		if (!json_text(request, "kind", kind, sizeof(kind)) &&
		    !json_text(request, "target", target, sizeof(target))) {
			if (!strcmp(kind, "ubi") &&
			    g3000t_is_protected_vol(target))
				return -EPERM;
			if (!strcmp(kind, "mtd") &&
			    g3000t_is_protected_mtd(target))
				return -EPERM;
		}
		return 1;
	}

	if (!strcmp(operation, "boot-openwrt") ||
	    !strcmp(operation, "boot-production") ||
	    !strcmp(operation, "boot-stock-once") ||
	    !strcmp(operation, "init-persist-vols")) {
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		g3000t_job_mode[0] = '\0';
		return 0;
	}

	if (!strcmp(operation, "set-boot-mode")) {
		if (json_text(request, "mode", g3000t_job_mode,
			      sizeof(g3000t_job_mode)) ||
		    !g3000t_boot_mode_valid(g3000t_job_mode, false))
			return -EINVAL;
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	if (!strcmp(operation, "set-boot-once")) {
		if (json_text(request, "mode", g3000t_job_mode,
			      sizeof(g3000t_job_mode)) ||
		    !g3000t_boot_mode_valid(g3000t_job_mode, true))
			return -EINVAL;
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	if (!strcmp(operation, "flash-factory")) {
		if (!upload_ready)
			return -EINVAL;
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	if (!strcmp(operation, "restore-stock-prepare")) {
		if (!upload_ready ||
		    json_uint(request, "total_size", &g3000t_job_total_size) ||
		    !g3000t_job_total_size)
			return -EINVAL;
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	if (!strcmp(operation, "restore-stock-chunk")) {
		if (!upload_ready ||
		    json_uint(request, "offset", &g3000t_job_offset))
			return -EINVAL;
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	if (!strcmp(operation, "restore-stock-commit") ||
	    !strcmp(operation, "restore-stock-abort")) {
		strlcpy(g3000t_job_op, operation, sizeof(g3000t_job_op));
		return 0;
	}

	return 1;
}

static int g3000t_http_job_run(ulong addr, size_t size, void (*service)(void))
{
	int ret = -EINVAL;

	if (!strcmp(g3000t_job_op, "flash-factory")) {
		void *data;

		if (!size || !g3000t_http_upload_safe(addr, size))
			return -EINVAL;
		g3000t_led_apply(TEWA_LED_BUSY);
		data = map_sysmem(addr, size);
		ret = g3000t_factory_flash(data, size, service);
		unmap_sysmem(data);
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "restore-stock-prepare")) {
		void *data;

		if (!size || !g3000t_http_upload_safe(addr, size))
			return -EINVAL;
		g3000t_led_apply(TEWA_LED_BUSY);
		data = map_sysmem(addr, size);
		ret = bcm_stock_restore_prepare(data, size,
						g3000t_job_total_size, service);
		unmap_sysmem(data);
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_IDLE);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "restore-stock-chunk")) {
		void *data;

		if (!size || !g3000t_http_upload_safe(addr, size))
			return -EINVAL;
		g3000t_led_apply(TEWA_LED_BUSY);
		data = map_sysmem(addr, size);
		ret = bcm_stock_restore_chunk(g3000t_job_offset, data, size,
					      service);
		unmap_sysmem(data);
		if (ret)
			g3000t_led_apply(TEWA_LED_FAILED);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "restore-stock-commit")) {
		g3000t_led_apply(TEWA_LED_BUSY);
		ret = bcm_stock_restore_commit(service);
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "restore-stock-abort")) {
		bcm_stock_restore_abort();
		g3000t_led_apply(TEWA_LED_IDLE);
		return 0;
	}

	if (!strcmp(g3000t_job_op, "boot-openwrt") ||
	    !strcmp(g3000t_job_op, "boot-production")) {
		ret = g3000t_boot_openwrt();
		if (ret)
			g3000t_led_apply(TEWA_LED_FAILED);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "boot-stock-once")) {
		g3000t_led_apply(TEWA_LED_BUSY);
		ret = g3000t_boot_stock();
		if (ret)
			g3000t_led_apply(TEWA_LED_FAILED);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "init-persist-vols")) {
		g3000t_led_apply(TEWA_LED_BUSY);
		ret = g3000t_init_persist_vols();
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "set-boot-mode")) {
		g3000t_led_apply(TEWA_LED_BUSY);
		if (!g3000t_ubi_attach_kfs1() &&
		    ubi_volume_exists(g3000t_vol_mode())) {
			u32 m = !strcmp(g3000t_job_mode, "stock") ?
				G3000T_MODE_STOCK_PERM : G3000T_MODE_OPENWRT;
			(void)g3000t_mode_write(m);
		}
		g3000t_env_set_boot_default(g3000t_job_mode);
		if (!g3000t_ubi_attach_kfs1() &&
		    ubi_volume_exists(g3000t_vol_env()) &&
		    ubi_volume_exists(g3000t_vol_env_r())) {
			ret = env_save() ? -EIO : 0;
		} else {
			printf("Default boot mode set to '%s' in RAM; initialize persistent volumes to save.\n",
			       g3000t_job_mode);
			ret = -ENOENT;
		}
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	if (!strcmp(g3000t_job_op, "set-boot-once")) {
		g3000t_led_apply(TEWA_LED_BUSY);
		g3000t_env_set_boot_once(g3000t_job_mode[0] ? g3000t_job_mode : NULL);
		if (!g3000t_ubi_attach_kfs1() &&
		    ubi_volume_exists(g3000t_vol_env()) &&
		    ubi_volume_exists(g3000t_vol_env_r())) {
			ret = env_save() ? -EIO : 0;
		} else {
			ret = -ENOENT;
		}
		g3000t_led_apply(ret ? TEWA_LED_FAILED : TEWA_LED_DONE);
		return ret;
	}

	return -EINVAL;
}

static int g3000t_http_set_bootcmd(void)
{
	env_set("bootcmd", "bcm_boot");
	env_set("ipaddr", "192.168.1.1");
	env_set("netmask", "255.255.255.0");
	env_set("httpd_dhcp", "1");
	env_set("loadaddr", "0x08000000");

	if (!g3000t_ubi_attach_kfs1() &&
	    ubi_volume_exists(g3000t_vol_env()) &&
	    ubi_volume_exists(g3000t_vol_env_r())) {
		if (env_save())
			return -EIO;
	}

	return 0;
}

static bool g3000t_ubi_name_ok(const char *name)
{
	return name && name[0] && strlen(name) < 32;
}

static int g3000t_http_ubi_create(const char *name, u64 size, bool dynamic)
{
	struct ubi_device *ubi = ubi_devices[0];
	int vol_id;

	if (!g3000t_ubi_name_ok(name))
		return -EINVAL;
	if (g3000t_is_protected_vol(name))
		return -EPERM;
	if (!ubi)
		return -ENODEV;
	if (ubi->ro_mode)
		return -EROFS;
	if (ubi_volume_exists(name))
		return -EEXIST;

	vol_id = g3000t_find_free_vol_id(!strcmp(name, G3000T_VOL_OWRT) ?
					 G3000T_VOL_OWRT_ID :
					 !strcmp(name, G3000T_VOL_ROOTFS_DATA) ?
					 G3000T_VOL_ROOTFS_DATA_ID : -1);
	if (vol_id < 0)
		return vol_id;

	return g3000t_ubi_norm_err(ubi_volume_create_id(name, (int64_t)size,
							dynamic, vol_id));
}

static int g3000t_http_ubi_remove(const char *name)
{
	if (!g3000t_ubi_name_ok(name))
		return -EINVAL;
	if (g3000t_is_protected_vol(name))
		return -EPERM;
	if (!ubi_devices[0])
		return -ENODEV;
	if (!ubi_volume_exists(name))
		return -ENOENT;

	return g3000t_ubi_norm_err(ubi_volume_remove(name));
}

static int g3000t_http_ubi_rename(const char *old_name, const char *new_name)
{
	if (!g3000t_ubi_name_ok(old_name) || !g3000t_ubi_name_ok(new_name))
		return -EINVAL;
	if (g3000t_is_protected_vol(old_name) ||
	    g3000t_is_protected_vol(new_name))
		return -EPERM;
	if (!ubi_devices[0])
		return -ENODEV;
	if (!ubi_volume_exists(old_name))
		return -ENOENT;
	if (ubi_volume_exists(new_name))
		return -EEXIST;

	return g3000t_ubi_norm_err(ubi_volume_rename(old_name, new_name));
}

static int g3000t_http_ubi_attach(const char *mtd_name)
{
	if (!mtd_name || strcmp(mtd_name, G3000T_UBI_PART)) {
		printf("Only MTD partition '%s' may be attached as writable UBI.\n",
		       G3000T_UBI_PART);
		return -EPERM;
	}

	return g3000t_ubi_attach_kfs1();
}

static int g3000t_http_ubi_detach(void)
{
	return g3000t_ubi_norm_err(ubi_detach());
}

static const char *const g3000t_env_keys[] = {
	"boot_default", "boot_once", "bootcmd",
	"ipaddr", "netmask",
	"httpd_ipaddr", "httpd_netmask", "httpd_dhcp",
	"httpd_dhcp_start", "httpd_dhcp_end",
	"loadaddr", "ethaddr", "serverip",
	NULL,
};

const struct httpd_board_ops *httpd_board_ops(void)
{
	static const struct httpd_board_ops ops = {
		.ubi_partition	= BCM_UBI_PART,
		.env_vol_name	= BCM_VOL_ENV,
		.boot_cmd	= "bcm_boot",
		.env_keys	= g3000t_env_keys,
		.mtd_protected	= g3000t_is_protected_mtd,
		.ubi_protected	= g3000t_is_protected_vol,
		.led		= g3000t_http_led,
		.led_busy	= g3000t_http_led_busy,
		.poll		= g3000t_http_poll,
		.info		= g3000t_http_info,
		.upload_allowed	= g3000t_http_upload_allowed,
		.upload_safe	= g3000t_http_upload_safe,
		.job_parse	= g3000t_http_job_parse,
		.job_run	= g3000t_http_job_run,
		.job_abort	= bcm_stock_restore_abort,
		.boot_upload	= g3000t_http_boot_upload,
		.install_system	= g3000t_http_install_system,
		.set_bootcmd	= g3000t_http_set_bootcmd,
		.ubi_create	= g3000t_http_ubi_create,
		.ubi_remove	= g3000t_http_ubi_remove,
		.ubi_rename	= g3000t_http_ubi_rename,
		.ubi_attach	= g3000t_http_ubi_attach,
		.ubi_detach	= g3000t_http_ubi_detach,
	};

	(void)json_uint;
	return &ops;
}
