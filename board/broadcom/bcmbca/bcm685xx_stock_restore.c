// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Unified Broadcom BCM685xx chunked whole-flash stock backup restore engine.
 */

#include <malloc.h>
#include <memalign.h>
#include <mtd.h>
#include <stdio.h>
#include <u-boot/crc.h>
#include <ubi_uboot.h>
#include <asm/unaligned.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/mtd/mtd.h>
#include <linux/string.h>

#include "bcm685xx_recovery.h"
#include "bcm685xx_stock_restore.h"

#define BCM_PEB_SIZE			0x00020000U	/* 128 KiB */
#define BCM_PAGE_SIZE			0x00000800U	/* 2048 B */
#define BCM_UENV_MAGIC			0x75456e76U	/* "uEnv" */
#define BCM_UENV_ENV_SIZE		0x00004000U	/* 16 KiB */
#define BCM_UENV_RECORD_SIZE		0x00004008U	/* 12 B hdr + 16380 B data */
#define BCM_PEB2_OFF			0x00040000U
#define BCM_PEB5_OFF			0x000a0000U
#define BCM_UENV0_OFF			0x00040000U
#define BCM_UENV1_TEWA_OFF		0x000af000U
#define BCM_UENV1_HG_OFF		0x000b5000U
#define BCM6856_TAIL_BBT_SIZE		0x00100000ULL	/* tail 1 MiB BBT */
#define BCM6858_TAIL_BBT_SIZE		0x00e20000ULL	/* 14.125 MiB reserved_bbt */

struct bcm_stock_restore_state {
	bool armed;
	bool ubi_detached;
	u64 flash_size;
	u64 data_start;
	u64 data_end;
	u64 next_offset;
	u32 erasesize;
	u32 writesize;
	unsigned int skipped_bad;
#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
	u8 *peb5;
	u8 *peb2;
#endif
};

static struct bcm_stock_restore_state restore_st;

static inline void bcm_restore_kick(void (*service)(void))
{
#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
	g3000t_wdt_gpio_kick();
#endif
	if (service)
		service();
}

struct mtd_info *bcm_whole_nand_mtd(void)
{
	struct mtd_info *mtd, *best = NULL;

	mtd_probe_devices();
	mtd_for_each_device(mtd) {
		if (!mtd_is_partition(mtd) && mtd->type == MTD_NANDFLASH) {
			if (!best || mtd->size > best->size)
				best = mtd;
		}
	}
	if (!best)
		return ERR_PTR(-ENODEV);
	return get_mtd_device(best, -1);
}

static bool bcm_page_is_all_ff(const u8 *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (buf[i] != 0xff)
			return false;
	}
	return true;
}

/*
 * Erase one physical block, program ONLY non-0xFF pages (matching `mtd write`
 * skip-empty-pages semantics so Broadcom brcmnand never writes ECC onto empty
 * UBIFS/JFFS2 pages), and verify full-block readback byte-for-byte.
 */
int bcm_mtd_write_verify_peb(struct mtd_info *mtd, u64 offset,
			     const u8 *data, u8 *verify_buf,
			     void (*service)(void))
{
	struct erase_info ei;
	size_t p, retlen;
	int ret;

	bcm_restore_kick(service);

	memset(&ei, 0, sizeof(ei));
	ei.mtd = mtd;
	ei.addr = offset;
	ei.len = mtd->erasesize;
	ret = mtd_erase(mtd, &ei);
	if (ret) {
		printf("Erase failed at 0x%llx (%d).\n",
		       (unsigned long long)offset, ret);
		return ret;
	}

	for (p = 0; p < mtd->erasesize; p += mtd->writesize) {
		if (bcm_page_is_all_ff(data + p, mtd->writesize))
			continue;
		retlen = 0;
		ret = mtd_write(mtd, offset + p, mtd->writesize, &retlen,
				data + p);
		if (ret || retlen != mtd->writesize) {
			printf("Write failed at 0x%llx (%d, %zu/%u).\n",
			       (unsigned long long)(offset + p), ret,
			       retlen, mtd->writesize);
			return ret ? ret : -EIO;
		}
	}

	bcm_restore_kick(service);

	retlen = 0;
	ret = mtd_read(mtd, offset, mtd->erasesize, &retlen, verify_buf);
	if (ret == -EUCLEAN && retlen == mtd->erasesize)
		ret = 0;
	if (ret || retlen != mtd->erasesize) {
		printf("Readback failed at 0x%llx (%d, %zu/%u).\n",
		       (unsigned long long)offset, ret, retlen, mtd->erasesize);
		return ret ? ret : -EIO;
	}

	if (memcmp(verify_buf, data, mtd->erasesize)) {
		printf("Readback mismatch at 0x%llx.\n",
		       (unsigned long long)offset);
		return -EIO;
	}

	return 0;
}

void bcm_stock_restore_abort(void)
{
#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
	if (restore_st.peb5) {
		memset(restore_st.peb5, 0, BCM_PEB_SIZE);
		free(restore_st.peb5);
		restore_st.peb5 = NULL;
	}
	if (restore_st.peb2) {
		memset(restore_st.peb2, 0, BCM_PEB_SIZE);
		free(restore_st.peb2);
		restore_st.peb2 = NULL;
	}
#endif
	memset(&restore_st, 0, sizeof(restore_st));
}

int bcm_stock_restore_get_bounds(u64 *start_out, u64 *end_out,
				 u64 *flash_size_out)
{
	struct mtd_info *mtd = bcm_whole_nand_mtd();
	u64 tail_rsvd;

	if (IS_ERR(mtd))
		return PTR_ERR(mtd);

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
	tail_rsvd = BCM6858_TAIL_BBT_SIZE;
#else
	tail_rsvd = BCM6856_TAIL_BBT_SIZE;
#endif
	if (mtd->size <= BCM_STOCK_RESTORE_HDR_SIZE + tail_rsvd) {
		put_mtd_device(mtd);
		return -EINVAL;
	}

	if (start_out)
		*start_out = BCM_STOCK_RESTORE_HDR_SIZE;
	if (end_out)
		*end_out = mtd->size - tail_rsvd;
	if (flash_size_out)
		*flash_size_out = mtd->size;

	put_mtd_device(mtd);
	return 0;
}

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
static bool bcm_uenv_record_valid(const u8 *loader, u32 off)
{
	u32 magic, size, stored_crc, calc_crc;

	if (off + BCM_UENV_RECORD_SIZE > BCM_STOCK_RESTORE_HDR_SIZE)
		return false;

	magic = get_unaligned_le32(loader + off);
	size = get_unaligned_le32(loader + off + 4U);
	stored_crc = get_unaligned_le32(loader + off + 8U);
	if (magic != BCM_UENV_MAGIC || size != BCM_UENV_ENV_SIZE)
		return false;

	calc_crc = crc32_no_comp(0xffffffffU, loader + off + 12U,
				 BCM_UENV_ENV_SIZE - 4U) ^ 0xffffffffU;
	return calc_crc == stored_crc;
}

static int bcm_detect_uenv1_offset(const u8 *loader, u32 *off_out)
{
	if (!bcm_uenv_record_valid(loader, BCM_UENV0_OFF))
		return -EINVAL;

	if (bcm_uenv_record_valid(loader, BCM_UENV1_TEWA_OFF)) {
		*off_out = BCM_UENV1_TEWA_OFF;
		return 0;
	}
	if (bcm_uenv_record_valid(loader, BCM_UENV1_HG_OFF)) {
		*off_out = BCM_UENV1_HG_OFF;
		return 0;
	}

	return -EINVAL;
}

static int bcm_read_live_loader(struct mtd_info *mtd, u8 *buf,
				void (*service)(void))
{
	u64 off;
	size_t retlen;
	int ret;

	for (off = 0; off < BCM_STOCK_RESTORE_HDR_SIZE; off += mtd->erasesize) {
		bcm_restore_kick(service);
		if (mtd_block_isbad(mtd, off) > 0)
			return -EIO;
		retlen = 0;
		ret = mtd_read(mtd, off, mtd->erasesize, &retlen, buf + off);
		if (ret == -EUCLEAN && retlen == mtd->erasesize)
			ret = 0;
		if (ret || retlen != mtd->erasesize)
			return ret ? ret : -EIO;
	}
	return 0;
}

/*
 * Verify EVERY byte of the 2 MiB loader outside the two 16,392-byte uEnv
 * records matches the live device's loader byte-for-byte. This prevents
 * cross-board flashing (e.g. TEWA <-> HG5382A3) and guarantees SPL/MCB blocks
 * are identical before any erase occurs.
 */
static bool bcm_loader_siblings_identical(const u8 *live, const u8 *uploaded,
					  u32 uenv1_off)
{
	u32 i;

	for (i = 0; i < BCM_STOCK_RESTORE_HDR_SIZE; i++) {
		if (i >= BCM_UENV0_OFF &&
		    i < BCM_UENV0_OFF + BCM_UENV_RECORD_SIZE)
			continue;
		if (i >= uenv1_off && i < uenv1_off + BCM_UENV_RECORD_SIZE)
			continue;
		if (live[i] != uploaded[i])
			return false;
	}
	return true;
}
#endif /* CONFIG_BCM685XX_BOARD_BCM6856_FLD */

int bcm_stock_restore_prepare(const void *hdr_data, size_t hdr_size,
			      u64 total_size, void (*service)(void))
{
	const u8 *hdr = hdr_data;
	struct mtd_info *mtd;
	u64 start = 0, end = 0, flash_sz = 0;
	int ret;

	bcm_stock_restore_abort();

	if (!hdr || hdr_size != BCM_STOCK_RESTORE_HDR_SIZE) {
		printf("Invalid backup header size (%zu B; expected exact 2 MiB).\n",
		       hdr_size);
		return -EINVAL;
	}

	ret = bcm_stock_restore_get_bounds(&start, &end, &flash_sz);
	if (ret)
		return ret;

	if (total_size != flash_sz) {
		printf("Backup file size (%llu B) does not match NAND size (%llu B).\n",
		       (unsigned long long)total_size,
		       (unsigned long long)flash_sz);
		return -EINVAL;
	}

	mtd = bcm_whole_nand_mtd();
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);

	if (mtd->erasesize != BCM_PEB_SIZE || mtd->writesize != BCM_PAGE_SIZE) {
		printf("Unsupported NAND geometry (erase=%u, page=%u).\n",
		       mtd->erasesize, mtd->writesize);
		ret = -EINVAL;
		goto out_put;
	}

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
	{
		u8 *live;
		u32 live_u1 = 0, up_u1 = 0;

		live = malloc_cache_aligned(BCM_STOCK_RESTORE_HDR_SIZE);
		if (!live) {
			ret = -ENOMEM;
			goto out_put;
		}
		ret = bcm_read_live_loader(mtd, live, service);
		if (ret) {
			free(live);
			puts("Failed to read live loader partition.\n");
			goto out_put;
		}

		if (bcm_detect_uenv1_offset(live, &live_u1) ||
		    bcm_detect_uenv1_offset(hdr, &up_u1) ||
		    live_u1 != up_u1) {
			free(live);
			puts("Backup loader uEnv layout/CRC mismatch (wrong board or corrupt backup).\n");
			ret = -EINVAL;
			goto out_put;
		}

		if (!bcm_loader_siblings_identical(live, hdr, live_u1)) {
			free(live);
			puts("Refusing restore: backup loader SPL/MCB bytes do not match this board!\n");
			ret = -EPERM;
			goto out_put;
		}
		free(live);

		if (mtd_block_isbad(mtd, BCM_PEB5_OFF) > 0 ||
		    mtd_block_isbad(mtd, BCM_PEB2_OFF) > 0) {
			puts("Refusing restore: loader PEB 2 or PEB 5 is marked bad.\n");
			ret = -EIO;
			goto out_put;
		}

		restore_st.peb5 = malloc_cache_aligned(BCM_PEB_SIZE);
		restore_st.peb2 = malloc_cache_aligned(BCM_PEB_SIZE);
		if (!restore_st.peb5 || !restore_st.peb2) {
			bcm_stock_restore_abort();
			ret = -ENOMEM;
			goto out_put;
		}
		memcpy(restore_st.peb5, hdr + BCM_PEB5_OFF, BCM_PEB_SIZE);
		memcpy(restore_st.peb2, hdr + BCM_PEB2_OFF, BCM_PEB_SIZE);
	}
#elif defined(CONFIG_BCM685XX_BOARD_SONY_G3000T)
	{
		const u8 *up_nv = hdr + G3000T_NVRAM_PRIMARY_OFF;
		u8 copy[G3000T_NVRAM_SIZE];
		u8 live_nv[G3000T_NVRAM_SIZE];
		u32 ver, stored_crc, calc_crc;

		ver = get_unaligned_le32(up_nv);
		stored_crc = get_unaligned_le32(up_nv + G3000T_NVRAM_OFF_CHECKSUM);
		memcpy(copy, up_nv, sizeof(copy));
		memset(copy + G3000T_NVRAM_OFF_CHECKSUM, 0, 4);
		calc_crc = crc32_no_comp(0xffffffffU, copy, sizeof(copy));

		if (ver != G3000T_NVRAM_VERSION || calc_crc != stored_crc) {
			puts("Backup cferom lacks valid Broadcom NVRAM_DATA (CRC/version mismatch).\n");
			ret = -EINVAL;
			goto out_put;
		}

		if (!g3000t_nvram_get(live_nv, NULL, NULL)) {
			if (memcmp(live_nv + G3000T_NVRAM_OFF_BOARD_ID,
				   up_nv + G3000T_NVRAM_OFF_BOARD_ID, 16)) {
				puts("Refusing restore: backup board_id does not match this Sony G3000T!\n");
				ret = -EPERM;
				goto out_put;
			}
		}
	}
#endif

	restore_st.armed = true;
	restore_st.ubi_detached = false;
	restore_st.flash_size = flash_sz;
	restore_st.data_start = start;
	restore_st.data_end = end;
	restore_st.next_offset = start;
	restore_st.erasesize = mtd->erasesize;
	restore_st.writesize = mtd->writesize;
	restore_st.skipped_bad = 0;

	printf("Whole-flash stock restore verified & armed: data [0x%llx..0x%llx) (%llu MiB), "
	       "SPL/cferom & tail BBT strictly protected.\n",
	       (unsigned long long)start, (unsigned long long)end,
	       (unsigned long long)((end - start) >> 20));
	ret = 0;

out_put:
	put_mtd_device(mtd);
	return ret;
}

int bcm_stock_restore_chunk(u64 offset, const void *data, size_t size,
			    void (*service)(void))
{
	const u8 *src = data;
	struct mtd_info *mtd;
	u8 *verify = NULL;
	u64 pos;
	size_t off;
	int ret;

	if (!restore_st.armed) {
		puts("Restore session is not armed; run restore-stock-prepare first.\n");
		return -EINVAL;
	}
	if (!src || !size || size > BCM_STOCK_RESTORE_CHUNK_MAX ||
	    (offset % restore_st.erasesize) || (size % restore_st.erasesize) ||
	    offset != restore_st.next_offset ||
	    offset + size > restore_st.data_end) {
		printf("Invalid restore chunk [0x%llx, +0x%zx) (expected offset 0x%llx, end 0x%llx).\n",
		       (unsigned long long)offset, size,
		       (unsigned long long)restore_st.next_offset,
		       (unsigned long long)restore_st.data_end);
		return -EINVAL;
	}

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
	if (offset == restore_st.data_start) {
		if (size < 9 || memcmp(src, "SCFLMAPOK", 9)) {
			puts("Refusing Sony G3000T restore: offset 0x200000 lacks SCFLMAPOK flash_map!\n");
			bcm_stock_restore_abort();
			return -EINVAL;
		}
	}
#endif

	if (!restore_st.ubi_detached) {
#if IS_ENABLED(CONFIG_CMD_UBI)
		if (ubi_devices[0])
			(void)ubi_detach();
#endif
		restore_st.ubi_detached = true;
	}

	mtd = bcm_whole_nand_mtd();
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);

	verify = malloc_cache_aligned(mtd->erasesize);
	if (!verify) {
		ret = -ENOMEM;
		goto out_put;
	}

	for (off = 0; off < size; off += mtd->erasesize) {
		pos = offset + off;
		bcm_restore_kick(service);

		ret = mtd_block_isbad(mtd, pos);
		if (ret < 0)
			goto out_free;
		if (ret > 0) {
			printf("Skipping factory bad block at 0x%llx.\n",
			       (unsigned long long)pos);
			restore_st.skipped_bad++;
			continue;
		}

		ret = bcm_mtd_write_verify_peb(mtd, pos, src + off, verify,
					       service);
		if (ret)
			goto out_free;
	}

	restore_st.next_offset = offset + size;
	printf("Restored & verified [0x%llx..0x%llx) (%zu KiB, skip-FF pages).\n",
	       (unsigned long long)offset,
	       (unsigned long long)(offset + size), size >> 10);
	ret = 0;

out_free:
	free(verify);
out_put:
	put_mtd_device(mtd);
	return ret;
}

int bcm_stock_restore_commit(void (*service)(void))
{
	struct mtd_info *mtd;
	u8 *verify = NULL;
	int ret = 0;

	if (!restore_st.armed || restore_st.next_offset != restore_st.data_end) {
		printf("Cannot commit restore: progress 0x%llx != 0x%llx.\n",
		       (unsigned long long)restore_st.next_offset,
		       (unsigned long long)restore_st.data_end);
		return -EINVAL;
	}

	mtd = bcm_whole_nand_mtd();
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
	verify = malloc_cache_aligned(mtd->erasesize);
	if (!verify) {
		put_mtd_device(mtd);
		return -ENOMEM;
	}

	/* Atomic Broadcom uEnv commit: PEB 5 FIRST, verify 100%, ONLY THEN PEB 2! */
	puts("Committing stock loader uEnv: PEB 5 (0x0a0000) -> PEB 2 (0x040000)...\n");
	ret = bcm_mtd_write_verify_peb(mtd, BCM_PEB5_OFF, restore_st.peb5,
				       verify, service);
	if (ret) {
		puts("Commit failed on PEB 5; PEB 2 untouched.\n");
		goto out_free;
	}

	ret = bcm_mtd_write_verify_peb(mtd, BCM_PEB2_OFF, restore_st.peb2,
				       verify, service);
	if (ret) {
		puts("Commit failed on PEB 2.\n");
		goto out_free;
	}
	puts("Stock loader uEnv (PEB 5 & PEB 2) committed & readback verified!\n");
#ifdef CONFIG_BCM685XX_BOARD_FIBERHOME_HG5382A3
	hg5382a3_invalidate_layout_cache();
#endif
out_free:
	free(verify);
#else
	(void)verify;
	(void)service;
	puts("Sony NSD-G3000T stock partitions [0x200000..reserved_bbt) restored & verified (cferom & BBT untouched)!\n");
#endif
	put_mtd_device(mtd);

	if (!ret) {
		printf("Whole-flash stock restore COMPLETE (skipped %u bad block(s)). Reboot to enter stock firmware.\n",
		       restore_st.skipped_bad);
		bcm_stock_restore_abort();
	}
	return ret;
}
