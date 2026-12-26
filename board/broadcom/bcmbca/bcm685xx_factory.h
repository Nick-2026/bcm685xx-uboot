/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * TEWA-1108V (Broadcom BCM68560_B1) 64 KiB fixed-layout Factory binary format.
 *
 * Mirrors lyq1996/rtl9617c-factory and OpenWrt `ubi-volume-factory`
 * `nvmem-layout` (`compatible = "fixed-layout"`). Generated on host by
 * `tools/tewa_factory_gen.py` from stock `loader` + `bob` + `data` backups.
 */
#ifndef __TEWA_FACTORY_H
#define __TEWA_FACTORY_H

#include <linux/types.h>
#include <stdbool.h>
#include <stddef.h>

#define TEWA_FACTORY_MAGIC		"TEWA1108VFAC"
#define TEWA_FACTORY_MAGIC_LEN		12U
#define TEWA_FACTORY_VERSION		1U
#define TEWA_FACTORY_IMAGE_SIZE		65536U	/* 64 KiB (1 static UBI PEB) */
#define TEWA_FACTORY_HEADER_SIZE	256U
#define TEWA_FACTORY_PAYLOAD_OFF	0x1000U

/* Header field offsets (little-endian) */
#define TEWA_FAC_HDR_MAGIC		0x0000U	/* 16 B */
#define TEWA_FAC_HDR_VERSION		0x0010U	/* u32 */
#define TEWA_FAC_HDR_IMAGE_SIZE		0x0014U	/* u32 */
#define TEWA_FAC_HDR_PAYLOAD_CRC	0x0018U	/* u32 */
#define TEWA_FAC_HDR_HEADER_CRC		0x001CU	/* u32 */
#define TEWA_FAC_HDR_FLAGS		0x0020U	/* u32 */
#define TEWA_FAC_HDR_BOSA_CAL_LEN	0x0024U	/* u32 */
#define TEWA_FAC_HDR_BOSA_BAK_LEN	0x0028U	/* u32 */
#define TEWA_FAC_HDR_SCRATCHPAD_LEN	0x002CU	/* u32 */
#define TEWA_FAC_HDR_LIC_A_LEN		0x0030U	/* u32 */
#define TEWA_FAC_HDR_LIC_B_LEN		0x0034U	/* u32 */

/* Payload nvmem fixed-layout offsets */
#define TEWA_FAC_OFF_BASE_MAC		0x1000U	/* 6 B raw */
#define TEWA_FAC_OFF_MAC_COUNT		0x1008U	/* u32 */
#define TEWA_FAC_OFF_EPON_MAC		0x1010U	/* 6 B raw */
#define TEWA_FAC_OFF_GPON_SN		0x1020U	/* 16 B */
#define TEWA_FAC_OFF_DEVICE_SN		0x1030U	/* 32 B */
#define TEWA_FAC_OFF_DEVICE_SN_EXT	0x1050U	/* 32 B */
#define TEWA_FAC_OFF_BOARD_ID		0x1070U	/* 32 B */
#define TEWA_FAC_OFF_DEVICE_MODEL	0x1090U	/* 16 B */
#define TEWA_FAC_OFF_TY_BOARD		0x10A0U	/* 16 B */
#define TEWA_FAC_OFF_OUI		0x10B0U	/* 16 B */
#define TEWA_FAC_OFF_SERIAL_HEAD	0x10C0U	/* 16 B */
#define TEWA_FAC_OFF_PON_TYPE		0x10D0U	/* 16 B */
#define TEWA_FAC_OFF_BOB_TYPE		0x10E0U	/* 16 B */
#define TEWA_FAC_OFF_VOICE_BOARD	0x10F0U	/* 32 B */
#define TEWA_FAC_OFF_MCB		0x1110U	/* 16 B */
#define TEWA_FAC_OFF_MFG_DATE		0x1120U	/* 16 B */
#define TEWA_FAC_OFF_BOB_CHIPTYPE	0x1130U	/* 16 B */
#define TEWA_FAC_OFF_BOB_BOSATYPE	0x1140U	/* 16 B */
#define TEWA_FAC_OFF_BOB_FCSN		0x1150U	/* 32 B */
#define TEWA_FAC_OFF_TY_LOCATION	0x1170U	/* 16 B */

#define TEWA_FAC_OFF_BOSA_CAL		0x2000U	/* 8 KiB */
#define TEWA_FAC_OFF_BOSA_CAL_BAK	0x4000U	/* 8 KiB */
#define TEWA_FAC_OFF_SCRATCHPAD		0x6000U	/* 8 KiB */
#define TEWA_FAC_OFF_LICENSE_A		0x8000U	/* 4 KiB */
#define TEWA_FAC_OFF_LICENSE_B		0x9000U	/* 4 KiB */

struct tewa_factory_info {
	bool present;
	bool valid;
	size_t size;
	u32 flags;
	u32 payload_crc32;
	u32 mac_count;
	u32 bosa_cal_len;
	u32 bosa_bak_len;
	u32 scratchpad_len;
	u32 license_a_len;
	u32 license_b_len;
	bool has_mac;
	u8 base_mac[6];
	char mac_str[18];
	char gpon_sn[17];
	char device_sn[33];
	char board_id[33];
	char device_model[17];
	char bob_chiptype[17];
	char bob_fcsn[33];
	char mfg_date[17];
};

#endif /* __TEWA_FACTORY_H */
