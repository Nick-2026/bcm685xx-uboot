/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Unified Broadcom BCM685xx chunked whole-flash stock backup restore engine.
 *
 * Shared across TEWA-1108V, FiberHome HG5382A3 (BCM68560_B1 FLD), and
 * Sony NSD-G3000T (BCM68580_B0):
 *   - 4 MiB chunked streaming upload (fits comfortably in 256/512 MiB RAM)
 *   - Strict first-2 MiB board identity verification before any erase
 *   - Page-by-page skip of all-0xFF empty pages (matches `mtd write`, prevents
 *     brcmnand UBIFS/JFFS2 `-74 ECC error`) + full PEB readback verification
 *   - Never touches SPL/MCB/`cferom` or tail on-flash NAND BBT; on BCM68560
 *     commits loader uEnv PEB 5 -> PEB 2 atomically ONLY after data passes 100%
 */
#ifndef __BCM685XX_STOCK_RESTORE_H
#define __BCM685XX_STOCK_RESTORE_H

#include <linux/types.h>
#include <stddef.h>

#define BCM_STOCK_RESTORE_HDR_SIZE	0x00200000U	/* 2 MiB loader / cferom */
#define BCM_STOCK_RESTORE_CHUNK_MAX	0x00800000U	/* 8 MiB max chunk */

struct mtd_info;

struct mtd_info *bcm_whole_nand_mtd(void);
int bcm_mtd_write_verify_peb(struct mtd_info *mtd, u64 offset,
			     const u8 *data, u8 *verify_buf,
			     void (*service)(void));

int bcm_stock_restore_get_bounds(u64 *start_out, u64 *end_out,
				 u64 *flash_size_out);
int bcm_stock_restore_prepare(const void *hdr_data, size_t hdr_size,
			      u64 total_size, void (*service)(void));
int bcm_stock_restore_chunk(u64 offset, const void *data, size_t size,
			    void (*service)(void));
int bcm_stock_restore_commit(void (*service)(void));
void bcm_stock_restore_abort(void);

#endif /* __BCM685XX_STOCK_RESTORE_H */
