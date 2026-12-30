// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Pure-source BCM68580 B0 (Sony NSD-G3000T / 968580XREF) Ethernet HAL.
 *
 * 100% open-source GPL-2.0-or-later implementation with ZERO proprietary
 * binary blobs and ZERO vendor register access logs:
 *   - PMC v2 DQM (0x80200000) with PROCMON PMBM (0x802800c0) fallback to
 *     power on LPORT (0x0109) and XRDP (0x010c..0x0111)
 *   - Shared LPORT_MDIO (0x8013d400) Clause 22 & Clause 45 controller
 *   - Internal QEGPHY 8-step bringup (0x8013c040..48, PHYAD=1, EXT_PWR_DOWN=0x8)
 *     driving 3x 1G RJ45 LAN ports (eth0..eth2 = LPORT 0..2, MDIO 1..3)
 *     completely zero-blob with automatic hot-plug port switching
 *   - GPIO 55 (pinmux func 5, HIGH) + zero-blob warm-handoff detection of the
 *     external 10G BCM84891L B0 PHY (C45 MDIO 0x1e, eth3 = LPORT 4) when
 *     firmware is already running ((C45 30.0x400d & 0xc000) == 0x4000)
 *   - 64-bit indirect LPORT XLMAC + MAB + XLIF coupled enable/disable
 *   - Direct register bringup of UBUS_MSTR, UBUS_SLV, SBPM (4092 x 128 B BNs
 *     in 512 KiB PSRAM @ 0x82600000), DMA1/SDMA1, DSPTCHR, BBH_RX/BBH_TX
 *     (accounting for the BCM68580 EMAC_0 <-> EMAC_4 BBH fabric swap!), and
 *     clean-room GEN4 Runner Core 0 polled RX/TX microcode
 */

#include <vsprintf.h>
#include <env.h>
#include <cpu_func.h>
#include <time.h>
#include <asm/barriers.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <phy.h>

#include "bcm685xx_eth_hw.h"

DECLARE_GLOBAL_DATA_PTR;

__weak void g3000t_wdt_gpio_kick(void)
{
}

__weak void g3000t_led_poll(void)
{
}

__weak bool g3000t_reset_button_poll(void)
{
	return false;
}

#define REG32(a)		(*(volatile u32 *)(uintptr_t)(a))
#define REG16(a)		(*(volatile u16 *)(uintptr_t)(a))
#define REG8(a)			(*(volatile u8 *)(uintptr_t)(a))

static inline u32 bcm6858_b32(u32 v)
{
	return __builtin_bswap32(v);
}

static inline u16 bcm6858_b16(u16 v)
{
	return __builtin_bswap16(v);
}

/* =========================================================================
 * Physical MMIO Map (BCM68580 rev B0)
 * ========================================================================= */

/* PERF / GPIO / Pinmux (0xff800500; BCM6858 GPIO pinmux func = 5!) */
#define BCM6858_GPIO_BASE		0xff800500UL
#define BCM6858_GPIO_DIR(b)		(BCM6858_GPIO_BASE + 0x00UL + 4UL * (b))
#define BCM6858_GPIO_DATA(b)		(BCM6858_GPIO_BASE + 0x20UL + 4UL * (b))
#define BCM6858_PINMUX_TEST		(BCM6858_GPIO_BASE + 0x54UL)
#define BCM6858_PINMUX_DATA		(BCM6858_GPIO_BASE + 0x58UL)
#define BCM6858_PINMUX_CTRL		(BCM6858_GPIO_BASE + 0x5cUL)
#define BCM6858_PINMUX_FUNC_GPIO	5U
#define BCM6858_XGPHY_EN_GPIO		55U

/* PMC v2 DQM (0x80200000) & PROCMON PMBM fallback (0x80280000) */
#define BCM6858_PMC_BASE		0x80200000UL
#define BCM6858_PMC_DQM_NE_STS		(BCM6858_PMC_BASE + 0x1820UL)
#define BCM6858_PMC_DQM_Q0_DATA(i)	(BCM6858_PMC_BASE + 0x1c00UL + 4UL * (i))
#define BCM6858_PMC_DQM_Q1_DATA(i)	(BCM6858_PMC_BASE + 0x1c10UL + 4UL * (i))
#define BCM6858_PMC_CMD_READ_BPCM	0x0bU
#define BCM6858_PMC_CMD_WRITE_BPCM	0x0dU
#define BCM6858_PMC_CMD_POWER_ON_DEV	0x16U
#define BCM6858_PMC_DEV_UNIPLL		0x0005U
#define BCM6858_PMC_DEV_LPORT		0x0109U
#define BCM6858_PMC_DEV_XRDP_FIRST	0x010cU
#define BCM6858_PMC_DEV_XRDP_LAST	0x0111U

/* XRDP UBUS4 master blocks (credits + routes MUST be restored after XRDP reset) */
#define BCM6858_UBUS4_MBASE_0x16	0x834ac000UL /* XRDP QM */
#define BCM6858_UBUS4_MBASE_0x17	0x834a4000UL /* XRDP DQM */
#define BCM6858_UBUS4_MBASE_0x18	0x83464000UL /* XRDP DMA0 */
#define BCM6858_UBUS4_MBASE_0x19	0x83468000UL /* XRDP DMA1 */
#define BCM6858_UBUS4_MBASE_0x1a	0x834a0000UL /* XRDP NATC / QM */
#define BCM6858_UBUS4_MBASE_0x20	0x83480000UL /* XRDP Runner Quad 0 */
#define BCM6858_UBUS4_MBASE_0x21	0x83488000UL /* XRDP Runner Quad 1 */
#define BCM6858_UBUS4_MBASE_0x22	0x83490000UL /* XRDP Runner Quad 2 */
#define BCM6858_UBUS4_MBASE_0x23	0x83498000UL /* XRDP Runner Quad 3 */

#define BCM6858_PROCMON_PMBM(bus)	(0x802800c0UL + 0x20UL * (bus))
#define BCM6858_PMBM_CTRL		0x00UL
#define BCM6858_PMBM_WR_DATA		0x04UL
#define BCM6858_PMBM_RD_DATA		0x0cUL

/* LPORT (0x80138000, size 0x6000) */
#define BCM6858_LPORT_XLMAC_Q0		0x80138000UL
#define BCM6858_LPORT_XLMAC_Q1		0x8013a000UL
#define BCM6858_LPORT_CTRL		0x8013c000UL
#define BCM6858_LPORT_QEGPHY_TEST	(BCM6858_LPORT_CTRL + 0x40UL)
#define BCM6858_LPORT_QEGPHY_CNTRL	(BCM6858_LPORT_CTRL + 0x44UL)
#define BCM6858_LPORT_QEGPHY_STATUS	(BCM6858_LPORT_CTRL + 0x48UL)
#define BCM6858_LPORT_XLMAC_CONF_Q0	0x8013d000UL
#define BCM6858_LPORT_XLMAC_CONF_Q1	0x8013d200UL
#define BCM6858_LPORT_MDIO_CMD		0x8013d400UL
#define BCM6858_LPORT_MDIO_CFG		0x8013d404UL
#define BCM6858_LPORT_INTR0_MASK_SET	0x8013d510UL
#define BCM6858_LPORT_INTR1_MASK_SET	0x8013d610UL
#define BCM6858_LPORT_MAB_Q0		0x8013d700UL
#define BCM6858_LPORT_MAB_Q1		0x8013d800UL

/* XLMAC 64-bit register offsets */
#define BCM6858_XLMAC_CTRL		0x00UL
#define BCM6858_XLMAC_MODE		0x08UL
#define BCM6858_XLMAC_TX_CTRL		0x20UL
#define BCM6858_XLMAC_RX_CTRL		0x30UL
#define BCM6858_XLMAC_RX_MAX_SIZE	0x40UL

/* XRDP Core 0 & PSRAM (0x82200000 / 0x82600000) */
#define BCM6858_RNR0_MEM		0x82200000UL
#define BCM6858_RNR0_INST		0x82210000UL
#define BCM6858_RNR0_CNTXT		0x82218000UL
#define BCM6858_RNR0_PRED		0x8221c000UL
#define BCM6858_RNR0_REGS		0x82280000UL
#define BCM6858_RNR0_QUAD		0x82288000UL
#define BCM6858_RNR_INST_WORDS		8192U
#define BCM6858_RNR_PRED_WORDS		512U
#define BCM6858_RNR_NOP			0xfc000000U
/*
 * BCM68580 (XRDP GEN4 v40) RNR_CNTXT layout (verified from rdpa.ko reg_id
 * and stock CFE): 16 threads x 32 words (0x80 B/thread, 2048 B total),
 * packing 3 registers per 16-byte group with 1 padding word every 3 regs:
 *   r8..r10  -> +0x00,+0x04,+0x08; r11..r13 -> +0x10,+0x14,+0x18;
 *   r14..r16 -> +0x20,+0x24,+0x28; r17..r19 -> +0x30,+0x34,+0x38; ...
 */
#define BCM6858_RNR_CNTXT_THREADS	16U
#define BCM6858_RNR_CNTXT_STRIDE	0x80U
#define BCM6858_RNR_CNTXT_REG_OFF(reg) \
	((((((reg) - 8U) / 3U) * 4U) + (((reg) - 8U) % 3U)) * 4U)
#define BCM6858_RNR_CNTXT_REG(thr, reg) \
	(BCM6858_RNR0_CNTXT + ((thr) * BCM6858_RNR_CNTXT_STRIDE) + \
	 BCM6858_RNR_CNTXT_REG_OFF(reg))

/* Core 0 Data SRAM host-channel layout (relative to 0x82200000) */
#define BCM6858_MEM_TX_HDR		(BCM6858_RNR0_MEM + 0x0050UL)
#define BCM6858_MEM_GLOBALS_R1		(BCM6858_RNR0_MEM + 0x0064UL)
#define BCM6858_MEM_TX_EGRESS		(BCM6858_RNR0_MEM + 0x00dcUL)
#define BCM6858_MEM_PD_TABLE		0x0140U
#define BCM6858_MEM_TX_SEQ_BASE		(BCM6858_RNR0_MEM + 0x1b00UL)
#define BCM6858_MEM_RX_FLOW_TABLE	(BCM6858_RNR0_MEM + 0x0400UL)
#define BCM6858_MEM_RX_RING		(BCM6858_RNR0_MEM + 0x0800UL)
#define BCM6858_RNR0_WAKEUP		(BCM6858_RNR0_REGS + 0x0004UL)

/* PSRAM packet memory (512 KiB = 4096 x 128 B BNs) */
#define BCM6858_PSRAM_BASE		0x82600000UL
#define BCM6858_SBPM_BLK_SIZE		0x80UL
#define BCM6858_SBPM_BN_MASK		0x3fffU
#define BCM6858_SBPM_NULL		0x3fffU
#define BCM6858_SBPM_INIT_SIZE		0x0ffbU /* 4092 usable BNs (0..4091) */
#define BCM6858_RX_SOP_OFFSET		0x12U
#define BCM6858_RX_FIRST_BYTES		(BCM6858_SBPM_BLK_SIZE - BCM6858_RX_SOP_OFFSET)

/* XRDP fabric blocks (0x82d00000..0x82d2ffff) */
#define BCM6858_BBH_TX(bbh)		(0x82d00000UL + 0x4000UL * (bbh))
#define BCM6858_BBH_RX(bbh)		(0x82d02000UL + 0x4000UL * (bbh))
#define BCM6858_DSPTCHR			0x82d20000UL
#define BCM6858_UBUS_MSTR(n)		(0x82d28000UL + 0x1000UL * (n))
#define BCM6858_UBUS_SLV		0x82d2a000UL
#define BCM6858_XLIF(p)			(0x82d2b000UL + 0x0200UL * (p))
#define BCM6858_SBPM			0x82d2c000UL
#define BCM6858_DMA1			0x82d2cc00UL
#define BCM6858_SDMA1			0x82d2d400UL

/* SBPM register offsets (relative to 0x82d2c000) */
#define BCM6858_SBPM_INIT_FREE_LIST	(BCM6858_SBPM + 0x000UL)
#define BCM6858_SBPM_ALLOC		(BCM6858_SBPM + 0x004UL)
#define BCM6858_SBPM_ALLOC_STAT		(BCM6858_SBPM + 0x008UL)
#define BCM6858_SBPM_LINK		(BCM6858_SBPM + 0x01cUL)
#define BCM6858_SBPM_LINK_STAT		(BCM6858_SBPM + 0x020UL)
#define BCM6858_SBPM_NEXT		(BCM6858_SBPM + 0x024UL)
#define BCM6858_SBPM_NEXT_STAT		(BCM6858_SBPM + 0x028UL)
#define BCM6858_SBPM_FREE		(BCM6858_SBPM + 0x038UL)
#define BCM6858_SBPM_FREE_STAT		(BCM6858_SBPM + 0x03cUL)
#define BCM6858_SBPM_GL_TRSH		(BCM6858_SBPM + 0x04cUL)
#define BCM6858_SBPM_UG0_TRSH		(BCM6858_SBPM + 0x050UL)
#define BCM6858_SBPM_UG1_TRSH		(BCM6858_SBPM + 0x054UL)
#define BCM6858_SBPM_GL_BAC		(BCM6858_SBPM + 0x098UL)
#define BCM6858_SBPM_UG0_EXCL_HIGH_TRSH	(BCM6858_SBPM + 0x09cUL)
#define BCM6858_SBPM_UG1_EXCL_HIGH_TRSH	(BCM6858_SBPM + 0x100UL)
#define BCM6858_SBPM_UG0_EXCL_LOW_TRSH	(BCM6858_SBPM + 0x104UL)
#define BCM6858_SBPM_UG1_EXCL_LOW_TRSH	(BCM6858_SBPM + 0x108UL)
#define BCM6858_SBPM_UG_MAP_LOW		(BCM6858_SBPM + 0x18cUL)
#define BCM6858_SBPM_UG_MAP_HIGH	(BCM6858_SBPM + 0x190UL)
#define BCM6858_SBPM_ISR		(BCM6858_SBPM + 0x200UL)

/* Broadcom Bus IDs (BCM68580 B0 verified) */
#define BCM6858_BB_ID_DISPATCHER	0x12U
#define BCM6858_BB_ID_DMA1		0x14U
#define BCM6858_BB_ID_SDMA1		0x16U
#define BCM6858_BB_ID_FPM		0x17U
#define BCM6858_BB_ID_SBPM		0x30U

/* Port & PHY topology (Sony NSD-G3000T / 968580XREF, port_map = 0x17) */
#define BCM6858_MAX_PORTS		5U	/* indices 0..4 (port 3 unused) */
#define BCM6858_PORT_10G		4U	/* eth3: BCM84891L B0 */
#define BCM6858_XGPHY_MDIO_ADDR		0x1eU
#define BCM6858_XGPHY_OUI1		0x3590U
#define BCM6858_XGPHY_OUI2		0x5081U

#define BCM6858_RX_BUF_SIZE		2048U
#define BCM6858_TX_BUF_SIZE		2048U
#define BCM6858_RX_RING_SIZE		64U
#define BCM6858_MAX_FRAME		0x7ffU

struct bcm6858_port_map {
	u8 lport;	/* LPORT / XLMAC / XLIF / DSPTCHR VIQ index (0,1,2,4) */
	u8 bbh;		/* XRDP BBH index (EMAC_0 <-> EMAC_4 swapped!) */
	u8 rx_bb_id;	/* BB_ID_RX_BBH_n */
	u8 tx_bb_id;	/* BB_ID_TX_BBH_n */
	u8 dma_slot;	/* Peripheral slot in DMA1 / SDMA1 (0..3) */
	u8 phy_addr;	/* MDIO address (1..3 C22 QEGPHY, 0x1e C45 BCM84891L) */
	bool is_10g;
	u16 sdma_addr;	/* BBH_RX SDMAADDR (+0x1c) */
	u16 sdma_cfg;	/* BBH_RX SDMACFG (+0x20) */
	u32 tx_dmacfg;	/* BBH_TX DMACFG (+0x20) / SDMACFG (+0x24) */
	u32 tx_dfifo;	/* BBH_TX DFIFOCTRL (+0x3c) */
	u32 tx_thresh;	/* BBH_TX LAN_TXTHRESH (+0x608) */
	u8 dma_wr;	/* SDMA1 NUM_OF_WRITES */
	u8 dma_rd;	/* DMA1/SDMA1 NUM_OF_READS */
	u16 dma_uth;	/* DMA1/SDMA1 U_THRESH */
};

/*
 * Active Sony NSD-G3000T ports (EMAC_0 <-> EMAC_4 BBH swap verified):
 *   eth0 (LPORT 0, MDIO 1)  -> BBH 4 (RX 0x27 / TX 0x28), DMA1/SDMA1 slot 3
 *   eth1 (LPORT 1, MDIO 2)  -> BBH 1 (RX 0x21 / TX 0x22), DMA1/SDMA1 slot 1
 *   eth2 (LPORT 2, MDIO 3)  -> BBH 2 (RX 0x23 / TX 0x24), DMA1/SDMA1 slot 2
 *   eth3 (LPORT 4, MDIO 30) -> BBH 0 (RX 0x1f / TX 0x20), DMA1/SDMA1 slot 0
 */
static const struct bcm6858_port_map bcm6858_ports[] = {
	{
		.lport = 0, .bbh = 4, .rx_bb_id = 0x27, .tx_bb_id = 0x28,
		.dma_slot = 3, .phy_addr = 1, .is_10g = false,
		.sdma_addr = 0x1a1a, .sdma_cfg = 0x0606,
		.tx_dmacfg = 0x000c0334U, .tx_dfifo = 0x12047c5eU,
		.tx_thresh = 0x00490100U, .dma_wr = 6, .dma_rd = 12,
		.dma_uth = 0x0203,
	},
	{
		.lport = 1, .bbh = 1, .rx_bb_id = 0x21, .tx_bb_id = 0x22,
		.dma_slot = 1, .phy_addr = 2, .is_10g = false,
		.sdma_addr = 0x0e0e, .sdma_cfg = 0x0606,
		.tx_dmacfg = 0x000c031cU, .tx_dfifo = 0x12047c5eU,
		.tx_thresh = 0x00490100U, .dma_wr = 6, .dma_rd = 12,
		.dma_uth = 0x0203,
	},
	{
		.lport = 2, .bbh = 2, .rx_bb_id = 0x23, .tx_bb_id = 0x24,
		.dma_slot = 2, .phy_addr = 3, .is_10g = false,
		.sdma_addr = 0x1414, .sdma_cfg = 0x0606,
		.tx_dmacfg = 0x000c0328U, .tx_dfifo = 0x12047c5eU,
		.tx_thresh = 0x00490100U, .dma_wr = 6, .dma_rd = 12,
		.dma_uth = 0x0203,
	},
	{
		.lport = 4, .bbh = 0, .rx_bb_id = 0x1f, .tx_bb_id = 0x20,
		.dma_slot = 0, .phy_addr = BCM6858_XGPHY_MDIO_ADDR, .is_10g = true,
		.sdma_addr = 0x0000, .sdma_cfg = 0x0e0e,
		.tx_dmacfg = 0x00100700U, .tx_dfifo = 0x1805fcbfU,
		.tx_thresh = 0x009f015fU, .dma_wr = 14, .dma_rd = 28,
		.dma_uth = 0x0608,
	},
};

/*
 * Clean-room BCM68580 B0 GEN4 Runner Core 0 Polled RX/TX Microprogram
 * (136 big-endian 32-bit words, 544 bytes; 100% pure source):
 *
 *   .org 0x000 vec_boot:
 *     jmp boot_init; .nop 2
 *   .org 0x003 vec_trap:
 *     jmp trap_handler; .nop 2
 *   .org 0x006 boot_init:
 *     ld.w r1,[0x64]; ld.d r2,[0x68]; ctx_sleep 0,0; .nop 2
 *   sbpm_free_bn:
 *     ext r13,r19,14,0,0; movi r12,0x3fff; cmp r13,r12; beq.0 sbpm_free_ret
 *     ins r13,r8,6,0,14; movi r12,0; ret.yield; movi r8,48
 *     bb_msg r0,r8,r12,b14=0,b13=1,cmd=0x06
 *   sbpm_free_ret:
 *     ret; .nop 2
 *   .org 0x018 trap_handler:
 *     save/restore r0..r31 @ 0x1c0; rd_sr 0x800082; io_cfg r0,0; trap_ret; .nop 2
 *   .org 0x040 rx_entry (Thr 0, byte PC 0x0100, PD @ 0x0140, RX ring @ 0x0800):
 *     uses thread-local r25=1 (never shared global r4!), read Ingress PD W0..W3
 *     -> drop on W2[31] error -> lookup src_port in RX_FLOW_TABLE -> drop & free
 *     SBPM if RX ring slot is busy -> write W2:W3, W0, W1 last -> advance r17
 *     -> return DSPTCHR credit (cmd=0x09) + reorder done (cmd=0x08) -> sleep
 *   .org 0x070 vec_idle (Thr 2..15, byte PC 0x01c0):
 *     ctx_sleep vec_idle,7; .nop 2 (safely absorbs BBH_TX Thr-15 wakeups)
 *   .org 0x080 tx_entry (Thr 1, byte PC 0x0200, TX PD @ 0x0050, egress @ 0x00dc):
 *     ld.d r14,[r8]; ld.d r12,[r8+8]; ld.w r10,[r9]; nop
 *     bb_msg r12,r10,r14,b14=1,b13=0,cmd=0x01
 *     ctx_sleep tx_entry,7; st.w r0,[r8+4]; nop
 */
static const u32 bcm6858_rnr0_ucode[] = {
	/* 0x000 */ 0x06800006U, 0xfc000000U, 0xfc000000U, 0x06800018U,
	/* 0x004 */ 0xfc000000U, 0xfc000000U, 0x32100642U, 0x32200683U,
	/* 0x008 */ 0x24000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x00c */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x010 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x014 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x018 */ 0x36001c02U, 0x36101c42U, 0x36201c83U, 0x36401d03U,
	/* 0x01c */ 0x36601d83U, 0x36801e03U, 0x36a01e83U, 0x36c01f03U,
	/* 0x020 */ 0x36e01f83U, 0x37002003U, 0x37202083U, 0x37402103U,
	/* 0x024 */ 0x37602183U, 0x37802203U, 0x37a02283U, 0x37c02303U,
	/* 0x028 */ 0x37e02383U, 0xc6800082U, 0xc2000000U, 0x32001c02U,
	/* 0x02c */ 0x32101c42U, 0x32201c83U, 0x32401d03U, 0x32601d83U,
	/* 0x030 */ 0x32801e03U, 0x32a01e83U, 0x32c01f03U, 0x32e01f83U,
	/* 0x034 */ 0x33002003U, 0x33202083U, 0x33402103U, 0x33602183U,
	/* 0x038 */ 0x33802203U, 0x33a02283U, 0x33c02303U, 0x33e02383U,
	/* 0x03c */ 0x22800001U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x040 */ 0xb1900014U, 0x33280047U, 0x30e80003U, 0xac892640U,
	/* 0x044 */ 0x0a897c44U, 0xad87aac0U, 0x97440020U, 0x82ea0081U,
	/* 0x048 */ 0xb1600004U, 0xb1700004U, 0x31470000U, 0xb0800004U,
	/* 0x04c */ 0xb0d00004U, 0xa96c841fU, 0xa96a1479U, 0xa889c80eU,
	/* 0x050 */ 0xa8d7b802U, 0x33588026U, 0xfc000000U, 0x023ae08dU,
	/* 0x054 */ 0x37688047U, 0x36888006U, 0x36d88026U, 0xb0804004U,
	/* 0x058 */ 0x83188200U, 0x89188108U, 0xb0a00124U, 0xa8a4a006U,
	/* 0x05c */ 0xcc050009U, 0xb0e00004U, 0xa8e5a407U, 0xa92c841fU,
	/* 0x060 */ 0xa8fa1c6eU, 0xa8ac2806U, 0x24001007U, 0xcd2541c8U,
	/* 0x064 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x068 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x06c */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x070 */ 0x24001c07U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x074 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x078 */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x07c */ 0xfc000000U, 0xfc000000U, 0xfc000000U, 0xfc000000U,
	/* 0x080 */ 0x30e40003U, 0x32c40047U, 0x30a48002U, 0xfc000000U,
	/* 0x084 */ 0xccc541c1U, 0x24002007U, 0x36040026U, 0xfc000000U,
	/* 0x088 */ 0x82ea0081U, 0xfc000000U, 0xfc000000U, 0x31470000U,
	/* 0x08c */ 0xfc000000U, 0xacd9b800U, 0xb0c3fff4U, 0x8406a180U,
	/* 0x090 */ 0x0600805aU, 0xb0800124U, 0xa8d4180eU, 0xb0c00004U,
	/* 0x094 */ 0xb0800304U, 0xcc042186U, 0x0680005aU, 0xfc000000U,
	/* 0x098 */ 0xfc000000U,
};

static u8 bcm6858_tx_stage[BCM6858_TX_BUF_SIZE] __attribute__((aligned(64)));
static u8 bcm6858_rx_stage[BCM6858_RX_BUF_SIZE] __attribute__((aligned(64)));

static u8 bcm6858_pmc_msg_id = 1;
static u8 bcm6858_tx_seq[BCM6858_MAX_PORTS];
static u8 bcm6858_rx_idx;
static u32 bcm6858_port_link_mask;
static u8 bcm6858_port_link[BCM6858_MAX_PORTS];
static int bcm6858_port_speed[BCM6858_MAX_PORTS];
static int bcm6858_port_duplex[BCM6858_MAX_PORTS];
static ulong bcm6858_link_poll_ts;
static bool bcm6858_xgphy_present;
static bool bcm6858_xgphy_warm;
static u8 bcm6858_saved_mac[6];
static bool bcm6858_saved_mac_valid;
static bool bcm6858_logged_first_rx;
static bool bcm6858_logged_first_tx;

/* =========================================================================
 * Helpers: Pinmux, WDT/LED-safe delay, Port Lookup
 * ========================================================================= */

static void bcm6858_mdelay_poll(unsigned int ms)
{
	while (ms > 0) {
		unsigned int step = ms > 10 ? 10 : ms;

		g3000t_wdt_gpio_kick();
		g3000t_led_poll();
		g3000t_reset_button_poll();
		mdelay(step);
		ms -= step;
	}
	g3000t_wdt_gpio_kick();
	g3000t_led_poll();
	g3000t_reset_button_poll();
}

static void bcm6858_pinmux_set(u32 pin, u32 func)
{
	REG32(BCM6858_PINMUX_TEST) = 0;
	REG32(BCM6858_PINMUX_DATA) = (pin & 0xfffU) | ((func & 0xfU) << 12);
	REG32(BCM6858_PINMUX_CTRL) = 0x21U;
	(void)REG32(BCM6858_PINMUX_CTRL);
}

static const struct bcm6858_port_map *bcm6858_port_find(u32 lport)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		if (bcm6858_ports[i].lport == lport)
			return &bcm6858_ports[i];
	}
	return NULL;
}

static const char *bcm6858_port_label(u32 lport)
{
	switch (lport) {
	case 0:
		return "eth0 1G QEGPHY1";
	case 1:
		return "eth1 1G QEGPHY2";
	case 2:
		return "eth2 1G QEGPHY3";
	case 4:
		return bcm6858_xgphy_warm ? "eth3 10G BCM84891L (warm)" :
					    "eth3 10G BCM84891L";
	default:
		return "unknown";
	}
}

const char *tewa_hw_ext_phy_name(void)
{
	if (bcm6858_xgphy_warm)
		return "BCM84891L (warm)";
	if (bcm6858_xgphy_present)
		return "BCM84891L (cold/no-blob)";
	return "BCM84891L";
}

/* =========================================================================
 * PMC v2 DQM (0x80200000) + PROCMON PMBM (0x802800c0) Fallback
 * ========================================================================= */

static int bcm6858_pmbm_read(u32 dev_addr, u32 reg_off, u32 *val_out)
{
	u32 bus = (dev_addr >> 8) & 0x3U;
	uintptr_t base = BCM6858_PROCMON_PMBM(bus);
	u32 ctrl;
	int i;

	ctrl = BIT(31) | ((dev_addr & 0xffU) << 12) | (reg_off & 0xfffU);
	REG32(base + BCM6858_PMBM_CTRL) = ctrl;
	dsb();
	for (i = 0; i < 10000; i++) {
		ctrl = REG32(base + BCM6858_PMBM_CTRL);
		if (!(ctrl & BIT(31))) {
			if (ctrl & BIT(30))
				return -EIO;
			*val_out = REG32(base + BCM6858_PMBM_RD_DATA);
			return 0;
		}
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int bcm6858_pmbm_write(u32 dev_addr, u32 reg_off, u32 val)
{
	u32 bus = (dev_addr >> 8) & 0x3U;
	uintptr_t base = BCM6858_PROCMON_PMBM(bus);
	u32 ctrl;
	int i;

	REG32(base + BCM6858_PMBM_WR_DATA) = val;
	ctrl = BIT(31) | BIT(20) | ((dev_addr & 0xffU) << 12) |
	       (reg_off & 0xfffU);
	REG32(base + BCM6858_PMBM_CTRL) = ctrl;
	dsb();
	for (i = 0; i < 10000; i++) {
		ctrl = REG32(base + BCM6858_PMBM_CTRL);
		if (!(ctrl & BIT(31)))
			return (ctrl & BIT(30)) ? -EIO : 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int bcm6858_pmc_dqm_transact(u8 cmd, u32 dev_addr, u32 w2, u32 w3,
				    u32 reply[4])
{
	u8 mid = bcm6858_pmc_msg_id++;
	int i;

	if (!mid)
		mid = bcm6858_pmc_msg_id++;

	/* Drain any stale replies from Q1 */
	for (i = 0; i < 16 && (REG32(BCM6858_PMC_DQM_NE_STS) & BIT(1)); i++) {
		(void)REG32(BCM6858_PMC_DQM_Q1_DATA(0));
		(void)REG32(BCM6858_PMC_DQM_Q1_DATA(1));
		(void)REG32(BCM6858_PMC_DQM_Q1_DATA(2));
		(void)REG32(BCM6858_PMC_DQM_Q1_DATA(3));
	}

	REG32(BCM6858_PMC_DQM_Q0_DATA(0)) = (u32)cmd | ((u32)mid << 16);
	REG32(BCM6858_PMC_DQM_Q0_DATA(1)) = (dev_addr & 0x3ffU) << 10;
	REG32(BCM6858_PMC_DQM_Q0_DATA(2)) = w2;
	REG32(BCM6858_PMC_DQM_Q0_DATA(3)) = w3;
	dsb();

	for (i = 0; i < 20000; i++) {
		if (REG32(BCM6858_PMC_DQM_NE_STS) & BIT(1)) {
			reply[0] = REG32(BCM6858_PMC_DQM_Q1_DATA(0));
			reply[1] = REG32(BCM6858_PMC_DQM_Q1_DATA(1));
			reply[2] = REG32(BCM6858_PMC_DQM_Q1_DATA(2));
			reply[3] = REG32(BCM6858_PMC_DQM_Q1_DATA(3));
			if (((reply[0] >> 16) & 0xffU) != mid)
				continue;
			return ((reply[0] >> 8) & 0xffU) ? -EIO : 0;
		}
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int bcm6858_bpcm_read(u32 dev_addr, u32 reg_off, u32 *val_out)
{
	u32 reply[4] = { 0 };
	int ret;

	ret = bcm6858_pmc_dqm_transact(BCM6858_PMC_CMD_READ_BPCM, dev_addr,
				       reg_off, 0, reply);
	if (!ret) {
		*val_out = reply[2];
		return 0;
	}
	return bcm6858_pmbm_read(dev_addr, reg_off, val_out);
}

static int bcm6858_bpcm_write(u32 dev_addr, u32 reg_off, u32 val)
{
	u32 reply[4] = { 0 };
	int ret;

	ret = bcm6858_pmc_dqm_transact(BCM6858_PMC_CMD_WRITE_BPCM, dev_addr,
				       reg_off, val, reply);
	if (!ret)
		return 0;
	return bcm6858_pmbm_write(dev_addr, reg_off, val);
}

static int bcm6858_pmc_power_on(u32 dev_addr)
{
	u32 reply[4] = { 0 };
	u32 caps = 0, z, nzones;
	int ret, wait;

	/* PowerOnDevice (cmd 0x16): byte 3 of word2 = 1 for ON */
	ret = bcm6858_pmc_dqm_transact(BCM6858_PMC_CMD_POWER_ON_DEV, dev_addr,
				       0x01000000U, 0, reply);
	if (!ret)
		return 0;

	/* Direct PMBM fallback: BPCM caps (reg 0x01) -> zones @ 0x10 + z*4 */
	ret = bcm6858_pmbm_read(dev_addr, 0x01U, &caps);
	if (ret)
		return ret;
	nzones = caps & 0xffU;
	if (!nzones)
		nzones = 1U;
	if (nzones > 4U)
		nzones = 4U;

	for (z = 0; z < nzones; z++) {
		u32 word = 0x10U + z * 4U;
		u32 val = 0;

		ret = bcm6858_pmbm_read(dev_addr, word, &val);
		if (ret)
			return ret;
		if (val & BIT(26))
			continue;
		val = (val & ~0x1f00U) | 0x1d00U;
		ret = bcm6858_pmbm_write(dev_addr, word, val);
		if (ret)
			return ret;
		for (wait = 0; wait < 2000; wait++) {
			if (!bcm6858_pmbm_read(dev_addr, word, &val) &&
			    (val & BIT(26)))
				break;
			udelay(50);
		}
		if (wait == 2000)
			return -ETIMEDOUT;
	}
	return 0;
}

static int bcm6858_pll_ch_mdiv_set(u32 pll_dev, u32 ch, u8 mdiv)
{
	u32 reg = 0x0bU + (ch >> 1);
	u32 val = 0;
	int ret;

	if (ch > 5U)
		return -EINVAL;
	ret = bcm6858_bpcm_read(pll_dev, reg, &val);
	if (ret)
		return ret;
	if (ch & 1U)
		val = (val & ~0x70ff0000U) | ((u32)mdiv << 16) | 0x80000000U;
	else
		val = (val & ~0x000070ffU) | (u32)mdiv | 0x00008000U;
	return bcm6858_bpcm_write(pll_dev, reg, val);
}

static void bcm6858_ubus4_set_credit(uintptr_t mbase, u32 dst_port, u32 cred)
{
	REG32(mbase + 0x400UL + (uintptr_t)dst_port * 4UL) = cred;
}

static void bcm6858_ubus4_set_routes_quad(uintptr_t mbase, const u32 r[4])
{
	u32 i;

	for (i = 0; i < 4U; i++)
		REG32(mbase + 0x200UL + (uintptr_t)(0x20U + i) * 4UL) = r[i];
}

static void bcm6858_ubus4_remap_ddr(uintptr_t mbase)
{
	u64 ram_bytes = (gd && gd->ram_size) ? (u64)gd->ram_size : (512ULL << 20);
	u32 size_bits = 27U;

	while (size_bits < 31U && (1ULL << size_bits) < ram_bytes)
		size_bits++;

	REG32(mbase + 0x00cUL) = 0U; /* CONG_THRESH */
	/* Window 0: full coherent DDR @ 0x0 (512 MiB=29, 1 GiB=30, 2 GiB=31) */
	REG32(mbase + 0x610UL) = 0U;
	REG32(mbase + 0x614UL) = 0U;
	REG32(mbase + 0x618UL) = (size_bits << 8) | 0x000a0002U;
	/* Window 1: disabled */
	REG32(mbase + 0x61cUL) = 0U;
	REG32(mbase + 0x620UL) = 0U;
	REG32(mbase + 0x624UL) = 0U;
}

/*
 * Restore XRDP UBUS4 master token credits, Quad routing tables, and coherent
 * 512 MiB DDR decode windows immediately after XRDP BPCM soft-reset pulse
 * (matching stock CFE pmc_xrdp_init @ 0x0101a7fc + 0x0101f484).
 */
static void bcm6858_ubus4_xrdp_configure(void)
{
	static const uintptr_t all_xrdp_m[] = {
		BCM6858_UBUS4_MBASE_0x16, BCM6858_UBUS4_MBASE_0x17,
		BCM6858_UBUS4_MBASE_0x18, BCM6858_UBUS4_MBASE_0x19,
		BCM6858_UBUS4_MBASE_0x1a, BCM6858_UBUS4_MBASE_0x20,
		BCM6858_UBUS4_MBASE_0x21, BCM6858_UBUS4_MBASE_0x22,
		BCM6858_UBUS4_MBASE_0x23,
	};
	static const u32 rte_q01[4]   = { 0x009U, 0x209U, 0x109U, 0x309U };
	static const u32 rte_q23[4]   = { 0x008U, 0x208U, 0x108U, 0x308U };
	static const u32 rte_18_1a[4] = { 0x000U, 0x008U, 0x004U, 0x00cU };
	static const u32 rte_19[4]    = { 0x001U, 0x009U, 0x005U, 0x00dU };
	static const u32 rte_17[4]    = { 0x002U, 0x006U, 0x024U, 0x064U };
	size_t i;

	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x16, 1U, 10U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x17, 1U, 7U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x18, 1U, 9U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x19, 1U, 9U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x1a, 2U, 10U);

	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x20, 1U, 8U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x20, 20U, 1U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x20, 32U, 1U);

	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x21, 1U, 4U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x21, 20U, 1U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x21, 33U, 1U);

	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x22, 1U, 4U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x22, 20U, 1U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x22, 34U, 1U);

	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x23, 1U, 4U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x23, 20U, 1U);
	bcm6858_ubus4_set_credit(BCM6858_UBUS4_MBASE_0x23, 35U, 1U);

	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x20, rte_q01);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x21, rte_q01);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x22, rte_q23);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x23, rte_q23);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x18, rte_18_1a);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x1a, rte_18_1a);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x19, rte_19);
	bcm6858_ubus4_set_routes_quad(BCM6858_UBUS4_MBASE_0x17, rte_17);

	for (i = 0; i < ARRAY_SIZE(all_xrdp_m); i++)
		bcm6858_ubus4_remap_ddr(all_xrdp_m[i]);
	dsb();
}

static int bcm6858_pmc_lport_init(void)
{
	int ret;

	/* UNIPLL (0x0005) + ch2 mdiv=5 (250 MHz LPORT clock), matching CFE 0x0101ad80 */
	ret = bcm6858_pmc_power_on(BCM6858_PMC_DEV_UNIPLL);
	if (ret)
		return ret;
	(void)bcm6858_pll_ch_mdiv_set(BCM6858_PMC_DEV_UNIPLL, 2U, 5U);

	ret = bcm6858_pmc_power_on(BCM6858_PMC_DEV_LPORT);
	if (ret)
		return ret;

	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x20U, 0x0cU);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x27U, 0x7eU);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x28U, 0x7eU);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x23U, 0x06U);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x25U, 0x06U);
	udelay(1000);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x23U, 0x00U);
	(void)bcm6858_bpcm_write(BCM6858_PMC_DEV_LPORT, 0x25U, 0x00U);
	udelay(200);
	return 0;
}

static int bcm6858_pmc_xrdp_init(void)
{
	u32 dev, v;
	int ret;

	for (dev = BCM6858_PMC_DEV_XRDP_FIRST;
	     dev <= BCM6858_PMC_DEV_XRDP_LAST; dev++) {
		ret = bcm6858_pmc_power_on(dev);
		if (ret)
			return ret;
	}

	/* Pulse XRDP soft-reset register 0x0a low -> high across all 6 blocks */
	for (dev = BCM6858_PMC_DEV_XRDP_FIRST;
	     dev <= BCM6858_PMC_DEV_XRDP_LAST; dev++) {
		v = 0;
		if (!bcm6858_bpcm_read(dev, 0x0aU, &v))
			(void)bcm6858_bpcm_write(dev, 0x0aU, v & ~0xffU);
	}
	udelay(200);
	for (dev = BCM6858_PMC_DEV_XRDP_FIRST;
	     dev <= BCM6858_PMC_DEV_XRDP_LAST; dev++) {
		v = 0;
		if (!bcm6858_bpcm_read(dev, 0x0aU, &v))
			(void)bcm6858_bpcm_write(dev, 0x0aU, v | 0xffU);
	}
	udelay(200);

	/* CRITICAL: restore XRDP UBUS4 credits, routing & DDR windows after reset */
	bcm6858_ubus4_xrdp_configure();
	return 0;
}

/* =========================================================================
 * LPORT Shared MDIO Controller (0x8013d400) — Clause 22 & Clause 45
 * ========================================================================= */

static void bcm6858_mdio_init(void)
{
	/* Mask LPORT IRQs (polled operation) */
	REG32(BCM6858_LPORT_INTR0_MASK_SET) = 0xffffffffU;
	REG32(BCM6858_LPORT_INTR1_MASK_SET) = 0xffffffffU;
	/* clk_div = 0x0c, Clause 22 default */
	REG32(BCM6858_LPORT_MDIO_CFG) = (0x0cU << 4) | BIT(0);
	dmb();
}

static int bcm6858_mdio_wait(u32 *cmd_out)
{
	int i;

	for (i = 0; i < 20000; i++) {
		u32 v = REG32(BCM6858_LPORT_MDIO_CMD);

		if (!(v & BIT(29))) {
			if (cmd_out)
				*cmd_out = v;
			return 0;
		}
		udelay(1);
	}
	return -ETIMEDOUT;
}

static int bcm6858_mdio_c22_rd(int phy, int reg, u16 *val_out)
{
	u32 cmd = 0;
	int ret;

	REG32(BCM6858_LPORT_MDIO_CFG) = (0x0cU << 4) | BIT(0);
	dmb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (2U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)reg & 0x1fU) << 16);
	dsb();
	ret = bcm6858_mdio_wait(&cmd);
	if (ret)
		return ret;
	if (cmd & BIT(28))
		return -EIO;
	*val_out = (u16)(cmd & 0xffffU);
	return 0;
}

static int bcm6858_mdio_c22_wr(int phy, int reg, u16 val)
{
	int ret;

	REG32(BCM6858_LPORT_MDIO_CFG) = (0x0cU << 4) | BIT(0);
	dmb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (1U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)reg & 0x1fU) << 16) |
					(u32)val;
	dsb();
	return bcm6858_mdio_wait(NULL);
}

static int bcm6858_mdio_c45_rd(int phy, int devad, int reg, u16 *val_out)
{
	u32 cmd = 0;
	int ret;

	REG32(BCM6858_LPORT_MDIO_CFG) = (0x0cU << 4); /* Clause 45: bit 0 = 0 */
	dmb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	/* Phase 1: Address (op = 0) */
	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (0U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)devad & 0x1fU) << 16) |
					((u32)reg & 0xffffU);
	dsb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	/* Phase 2: Read (op = 3) */
	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (3U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)devad & 0x1fU) << 16);
	dsb();
	ret = bcm6858_mdio_wait(&cmd);
	if (ret)
		return ret;
	if (cmd & BIT(28))
		return -EIO;
	*val_out = (u16)(cmd & 0xffffU);
	return 0;
}

static int bcm6858_mdio_c45_wr(int phy, int devad, int reg, u16 val)
{
	int ret;

	REG32(BCM6858_LPORT_MDIO_CFG) = (0x0cU << 4);
	dmb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	/* Phase 1: Address (op = 0) */
	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (0U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)devad & 0x1fU) << 16) |
					((u32)reg & 0xffffU);
	dsb();
	ret = bcm6858_mdio_wait(NULL);
	if (ret)
		return ret;

	/* Phase 2: Write (op = 1) */
	REG32(BCM6858_LPORT_MDIO_CMD) = BIT(29) | (1U << 26) |
					(((u32)phy & 0x1fU) << 21) |
					(((u32)devad & 0x1fU) << 16) |
					(u32)val;
	dsb();
	return bcm6858_mdio_wait(NULL);
}

/* =========================================================================
 * LPORT QEGPHY (0x8013c040..48), 64-bit XLMAC, MAB & XLIF
 * ========================================================================= */

static int bcm6858_qegphy_init(void)
{
	u32 cntrl, test;
	int i;

	cntrl = REG32(BCM6858_LPORT_QEGPHY_CNTRL);
	test = REG32(BCM6858_LPORT_QEGPHY_TEST);

	/* Step 2: assert PHY_RESET (bit 8) */
	cntrl |= BIT(8);
	REG32(BCM6858_LPORT_QEGPHY_CNTRL) = cntrl;
	udelay(900);

	/* Step 3: set TEST_CNTRL bit 1 */
	test |= BIT(1);
	REG32(BCM6858_LPORT_QEGPHY_TEST) = test;
	udelay(900);

	/* Step 4: power up analog bias & global IDDQ (clear bits 6 & 0) */
	cntrl &= ~(BIT(6) | BIT(0));
	REG32(BCM6858_LPORT_QEGPHY_CNTRL) = cntrl;
	udelay(900);

	/* Step 5: PHY_PHYAD = 1 ([16:12]), EXT_PWR_DOWN = 0x8 ([4:1], port 3 off) */
	cntrl &= ~((0x1fU << 12) | (0xfU << 1));
	cntrl |= (1U << 12) | (0x8U << 1);
	REG32(BCM6858_LPORT_QEGPHY_CNTRL) = cntrl;
	udelay(900);

	/* Step 6: clear TEST_CNTRL bit 1 */
	test &= ~BIT(1);
	REG32(BCM6858_LPORT_QEGPHY_TEST) = test;
	udelay(900);

	/* Step 7: release PHY_RESET */
	cntrl &= ~BIT(8);
	REG32(BCM6858_LPORT_QEGPHY_CNTRL) = cntrl;
	udelay(900);

	/* Step 8: poll QEGPHY_STATUS PLL_LOCK (bit 8) */
	for (i = 0; i < 1000; i++) {
		if (REG32(BCM6858_LPORT_QEGPHY_STATUS) & BIT(8))
			break;
		udelay(100);
	}
	if (i == 1000) {
		printf("BCM6858 LPORT: QEGPHY PLL lock timeout (sts=0x%08x)\n",
		       REG32(BCM6858_LPORT_QEGPHY_STATUS));
		return -ETIMEDOUT;
	}

	/* Bring up internal QEGPHYs on MDIO 1..3 (10/100/1000 auto-negotiation) */
	for (i = 1; i <= 3; i++) {
		u16 id1 = 0, id2 = 0, bmcr = 0;

		if (bcm6858_mdio_c22_rd(i, 2, &id1) ||
		    bcm6858_mdio_c22_rd(i, 3, &id2))
			continue;
		/* Advertise 10/100 FD/HD + pause and 1000BASE-T FD */
		(void)bcm6858_mdio_c22_wr(i, 4, 0x0de1U);
		(void)bcm6858_mdio_c22_wr(i, 9, 0x0200U);
		if (!bcm6858_mdio_c22_rd(i, 0, &bmcr) &&
		    ((bmcr & BIT(11)) || !(bmcr & BIT(12))))
			(void)bcm6858_mdio_c22_wr(i, 0, 0x1340U);
	}
	return 0;
}

static void bcm6858_xgphy_probe_warm(void)
{
	u32 bit = BIT(BCM6858_XGPHY_EN_GPIO - 32U);
	u16 id1 = 0, id2 = 0, bmcr = 0, fw_sts = 0;

	bcm6858_xgphy_present = false;
	bcm6858_xgphy_warm = false;

	/* Drive GPIO 55 HIGH (pinmux func 5) to keep BCM84891L out of reset */
	bcm6858_pinmux_set(BCM6858_XGPHY_EN_GPIO, BCM6858_PINMUX_FUNC_GPIO);
	REG32(BCM6858_GPIO_DATA(1)) |= bit;
	REG32(BCM6858_GPIO_DIR(1)) |= bit;
	dmb();
	udelay(1000);

	if (bcm6858_mdio_c45_rd(BCM6858_XGPHY_MDIO_ADDR, 1, 0x0002, &id1) ||
	    bcm6858_mdio_c45_rd(BCM6858_XGPHY_MDIO_ADDR, 1, 0x0003, &id2))
		return;

	if (id1 == BCM6858_XGPHY_OUI1 && id2 == BCM6858_XGPHY_OUI2) {
		bcm6858_xgphy_present = true;
		(void)bcm6858_mdio_c45_rd(BCM6858_XGPHY_MDIO_ADDR, 1, 0x0000,
					  &bmcr);
		(void)bcm6858_mdio_c45_rd(BCM6858_XGPHY_MDIO_ADDR, 30, 0x400d,
					  &fw_sts);
		/*
		 * bcm6858_pmc_lport_init() resets LPORT Dual SerDes (BPCM 0x23/0x25)
		 * and U-Boot does not re-upload Merlin16 uCode, so never mark 10G
		 * port 4 active even if BCM84891L retained warm FW across reboot;
		 * keep 1G ports eth0..eth2 exclusively active for reliable recovery.
		 */
		bcm6858_xgphy_warm = false;
		printf("BCM6858 10G PHY: BCM84891L B0 detected (id=%04x:%04x bmcr=%04x sts=%04x, U-Boot uses 1G eth0..eth2)\n",
		       id1, id2, bmcr, fw_sts);
	}
}

static uintptr_t bcm6858_xlmac_base(u32 lport)
{
	if (lport < 4U)
		return BCM6858_LPORT_XLMAC_Q0 + 0x400UL * lport;
	return BCM6858_LPORT_XLMAC_Q1 + 0x400UL * (lport - 4U);
}

static uintptr_t bcm6858_xlmac_conf(u32 lport)
{
	return (lport < 4U) ? BCM6858_LPORT_XLMAC_CONF_Q0 :
			      BCM6858_LPORT_XLMAC_CONF_Q1;
}

static u64 bcm6858_xlmac_read64(u32 lport, u32 reg_off)
{
	u32 lo = REG32(bcm6858_xlmac_base(lport) + reg_off);
	u32 hi = REG32(bcm6858_xlmac_conf(lport) + 0x04UL);

	return ((u64)hi << 32) | (u64)lo;
}

static void bcm6858_xlmac_write64(u32 lport, u32 reg_off, u64 val)
{
	REG32(bcm6858_xlmac_conf(lport) + 0x00UL) = (u32)(val >> 32);
	REG32(bcm6858_xlmac_base(lport) + reg_off) = (u32)(val & 0xffffffffU);
	dmb();
}

static void bcm6858_mab_port_enable(u32 lport, bool enable)
{
	uintptr_t mab = (lport < 4U) ? BCM6858_LPORT_MAB_Q0 :
				       BCM6858_LPORT_MAB_Q1;
	u32 lane = (lport < 4U) ? lport : (lport - 4U);
	u32 mask;
	u32 v = REG32(mab);

	if (lport == BCM6858_PORT_10G)
		mask = BIT(12) | BIT(4); /* XGMII TX/RX reset */
	else
		mask = BIT(8 + lane) | BIT(lane); /* GMII TX/RX reset */

	if (enable)
		v &= ~mask;
	else
		v |= mask;
	REG32(mab) = v;
	dmb();
}

static void bcm6858_lport_port_disable(u32 lport)
{
	u64 ctrl;

	/* Mandatory sequence: MAB rst -> XLMAC SOFT_RESET=1 -> XLIF+0x48 BIT(12) */
	bcm6858_mab_port_enable(lport, false);

	ctrl = bcm6858_xlmac_read64(lport, BCM6858_XLMAC_CTRL);
	ctrl &= ~(BIT_ULL(0) | BIT_ULL(1) | BIT_ULL(12));
	ctrl |= BIT_ULL(6); /* SOFT_RESET */
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_CTRL, ctrl);
	udelay(1000);

	REG32(BCM6858_XLIF(lport) + 0x48UL) |= BIT(12);
	dmb();
	udelay(1000);
}

static void bcm6858_lport_port_enable_link(u32 lport, int speed, int duplex)
{
	u64 ctrl, mode, tx_ctrl, rx_ctrl;
	u32 sp_code;

	/* First disable cleanly so MAB/XLMAC/XLIF stay synchronized */
	bcm6858_lport_port_disable(lport);

	switch (speed) {
	case 10000:
	case 5000:
		sp_code = 4U;
		break;
	case 2500:
		sp_code = 3U;
		break;
	case 1000:
		sp_code = 2U;
		break;
	case 100:
		sp_code = 1U;
		break;
	default:
		sp_code = 0U;
		break;
	}

	/* Configure XLMAC_MODE: SPEED_MODE [6:4], IEEE Ethernet HDR_MODE=0 */
	mode = ((u64)sp_code << 4);
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_MODE, mode);

	/*
	 * Configure XLMAC_TX_CTRL (verified vs stock lport_init_driver):
	 *   [1:0]   CRC_MODE = 0 (APPEND)
	 *   [2]     DISCARD = 0 (MUST be 0; BIT 2=1 silently drops 100% TX!)
	 *   [4]     PAD_EN = 1
	 *   [11:5]  PAD_THRESHOLD = 64 (0x40)
	 *   [18:12] AVERAGE_IPG = 12 (0x0c)
	 *   [36:33] TX_PREAMBLE_LENGTH = 8
	 *   [41:38] TX_THRESHOLD = 4
	 *   For 5G rate adaptation, throttle 63/63 in [24:19] & [32:25].
	 */
	tx_ctrl = bcm6858_xlmac_read64(lport, BCM6858_XLMAC_TX_CTRL);
	tx_ctrl &= ~(0x7ULL | (0x7fULL << 5) | (0x7fULL << 12) |
		     (0x3fULL << 19) | (0xffULL << 25) |
		     (0xfULL << 33) | (0xfULL << 38));
	tx_ctrl |= BIT_ULL(4) | (64ULL << 5) | (12ULL << 12) |
		   (8ULL << 33) | (4ULL << 38);
	if (speed == 5000)
		tx_ctrl |= (0x3fULL << 19) | (0x3fULL << 25);
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_TX_CTRL, tx_ctrl);

	/*
	 * Configure XLMAC_RX_CTRL (RMW, verified vs stock lport_init_driver):
	 *   STRIP_CRC [2] = 0 (BBH_RX strips FCS with CRCOMITDIS=0 & MINPKT0=64!)
	 *   RUNT_THRESHOLD [10:4] = 64
	 */
	rx_ctrl = bcm6858_xlmac_read64(lport, BCM6858_XLMAC_RX_CTRL);
	rx_ctrl &= ~(BIT_ULL(2) | (0x7fULL << 4));
	rx_ctrl |= (64ULL << 4);
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_RX_CTRL, rx_ctrl);

	/* Max frame size 1536 (handles 1500 MTU + VLAN/QinQ) */
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_RX_MAX_SIZE, 0x0600ULL);

	/* Enable TX_EN[0], RX_EN[1], SW_LINK_STATUS[12], LINK_STATUS_SELECT[13] (keep SOFT_RESET[6]=1) */
	ctrl = BIT_ULL(0) | BIT_ULL(1) | BIT_ULL(6) | BIT_ULL(12) | BIT_ULL(13);
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_CTRL, ctrl);

	/* Mandatory enable sequence: XLIF+0x48&=~BIT(12) -> SOFT_RESET=0 -> MAB unrst */
	REG32(BCM6858_XLIF(lport) + 0x48UL) &= ~BIT(12);
	dmb();
	udelay(1000);

	ctrl &= ~BIT_ULL(6);
	bcm6858_xlmac_write64(lport, BCM6858_XLMAC_CTRL, ctrl);
	udelay(1000);

	bcm6858_mab_port_enable(lport, true);
	udelay(1000);

	(void)duplex;
}

static void bcm6858_lport_init_macs(void)
{
	size_t i;

	/* P4_MODE=1 (XGMII/10G for eth3), GPORT_SEL_4=1 (SerDes), P0..2=QEGPHY */
	REG32(BCM6858_LPORT_CTRL) = 0x00000210U;
	dmb();

	/*
	 * Program LPORT_MAB TX WRR arbiter weights (+0x04, verified from stock
	 * lport_init_driver) and hold all MAB channels in reset until link-up:
	 *   Q0 (1G GMII ports 0..2): arb_mode=0, p0=1, p1=1, p2=1 -> 0x00000111
	 *   Q1 (10G XGMII port 4):   arb_mode=0, p0=3             -> 0x00000003
	 */
	REG32(BCM6858_LPORT_MAB_Q0 + 0x04UL) = 0x00000111U;
	REG32(BCM6858_LPORT_MAB_Q1 + 0x04UL) = 0x00000003U;
	REG32(BCM6858_LPORT_MAB_Q0) = 0x00011f1fU;
	REG32(BCM6858_LPORT_MAB_Q1) = 0x00011f1fU;
	dmb();

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		u32 p = bcm6858_ports[i].lport;

		/* Enable XLIF RX/TX interface paths with threshold 0x0c */
		REG32(BCM6858_XLIF(p) + 0x00UL) = 0U;
		REG32(BCM6858_XLIF(p) + 0x40UL) = 0U;
		REG32(BCM6858_XLIF(p) + 0x50UL) = 0U;
		REG32(BCM6858_XLIF(p) + 0x54UL) = 0x0cU;
		dmb();

		bcm6858_lport_port_disable(p);
	}
}

/* =========================================================================
 * SBPM (0x82d2c000) & 512 KiB PSRAM (0x82600000) Packet Memory
 * ========================================================================= */

static int bcm6858_sbpm_init(void)
{
	int i;

	/* Initialize 4092 usable 128 B BNs (0..4091) in 512 KiB PSRAM */
	REG32(BCM6858_SBPM_INIT_FREE_LIST) =
		((u32)BCM6858_SBPM_INIT_SIZE << 14) | 0U;
	dsb();
	for (i = 0; i < 20000; i++) {
		u32 v = REG32(BCM6858_SBPM_INIT_FREE_LIST);

		if ((v & BIT(31)) && !(v & BIT(30)))
			break;
		udelay(1);
	}
	if (i == 20000) {
		printf("BCM6858 SBPM: free-list init timeout (0x%08x)\n",
		       REG32(BCM6858_SBPM_INIT_FREE_LIST));
		return -ETIMEDOUT;
	}

	/* Configure generous buffer thresholds for 4092 BNs (hi > lo + hyst) */
	REG32(BCM6858_SBPM_GL_TRSH) = 0x00400fc0U;
	REG32(BCM6858_SBPM_UG0_TRSH) = 0x00200fa0U;
	REG32(BCM6858_SBPM_UG1_TRSH) = 0x00200fa0U;
	REG32(BCM6858_SBPM_UG0_EXCL_HIGH_TRSH) = 0x00200f80U;
	REG32(BCM6858_SBPM_UG1_EXCL_HIGH_TRSH) = 0x00200f80U;
	REG32(BCM6858_SBPM_UG0_EXCL_LOW_TRSH) = 0x00200f00U;
	REG32(BCM6858_SBPM_UG1_EXCL_LOW_TRSH) = 0x00200f00U;
	/*
	 * Unify all 64 SBPM source addresses (BBH_RX, BBH_TX, RNR, DSPTCHR,
	 * CPU SA=0x3f) into User Group 0. BCM68580 hardware defaults map
	 * BBH_RX -> UG0 and CPU SA=0x3f / BBH_TX -> UG1, causing CPU frees
	 * of RX-allocated BNs (SA=0x3f) to stall (FREE_STAT=0x40000000) and
	 * leak 100% of RX BNs until UG0 exhausts at 4000 BNs.
	 */
	REG32(BCM6858_SBPM_UG_MAP_LOW) = 0U;
	REG32(BCM6858_SBPM_UG_MAP_HIGH) = 0U;
	REG32(BCM6858_SBPM_ISR) = 0xffffffffU;
	dmb();
	return 0;
}

static int bcm6858_sbpm_free(u16 bn);

static int bcm6858_sbpm_alloc_single(u32 len, u32 offset, const u8 *src,
				     u16 *bn_out)
{
	u32 v = 0, n;
	int i;

	dmb();
	REG32(BCM6858_SBPM_ALLOC) = 0x000fc000U;
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(BCM6858_SBPM_ALLOC_STAT);
		if ((v & 0x80000001U) == 0x80000001U)
			break;
		if (i >= 200)
			udelay(1);
	}
	if (i == 2000) {
		printf("BCM6858 SBPM alloc timeout stat=%08x bac=%08x isr=%08x\n",
		       v, REG32(BCM6858_SBPM_GL_BAC), REG32(BCM6858_SBPM_ISR));
		*bn_out = BCM6858_SBPM_NULL;
		return -EFAULT;
	}
	*bn_out = (v >> 1) & BCM6858_SBPM_BN_MASK;
	n = len;
	if (n > BCM6858_SBPM_BLK_SIZE - offset)
		n = BCM6858_SBPM_BLK_SIZE - offset;
	memcpy((void *)(uintptr_t)(BCM6858_PSRAM_BASE +
				   ((u32)*bn_out << 7) + offset),
	       src, n);
	dmb();
	return 0;
}

static int bcm6858_sbpm_alloc_chain(u32 len, u32 offset, const u8 *src,
				    u16 *first_out, u16 *last_out,
				    u8 *nblk_out)
{
	u16 first, prev, nb;
	u8 nblk = 1;
	u32 rem, chunk;
	int ret;

	chunk = BCM6858_SBPM_BLK_SIZE - offset;
	ret = bcm6858_sbpm_alloc_single(len, offset, src, &first);
	if (ret)
		return ret;
	prev = first;
	if (len <= chunk) {
		*first_out = first;
		*last_out = first;
		*nblk_out = 1;
		return 0;
	}

	rem = len - chunk;
	src += chunk;
	while (rem > 0) {
		u32 v = 0;
		int i;

		ret = bcm6858_sbpm_alloc_single(rem, 0, src, &nb);
		if (ret) {
			bcm6858_sbpm_free(first);
			return ret;
		}
		dmb();
		REG32(BCM6858_SBPM_LINK) = ((u32)prev & BCM6858_SBPM_BN_MASK) |
					   0x4000U | ((u32)nb << 16);
		dsb();
		for (i = 0; i < 2000; i++) {
			v = REG32(BCM6858_SBPM_LINK_STAT);
			if ((v & 0x80000001U) == 0x80000001U)
				break;
			if (i >= 200)
				udelay(1);
		}
		if (i == 2000) {
			printf("BCM6858 SBPM link timeout prev=%u nb=%u stat=%08x\n",
			       prev, nb, v);
			bcm6858_sbpm_free(nb);
			bcm6858_sbpm_free(first);
			return -EFAULT;
		}
		prev = nb;
		nblk++;
		if (rem > BCM6858_SBPM_BLK_SIZE)
			rem -= BCM6858_SBPM_BLK_SIZE;
		else
			rem = 0;
		src += BCM6858_SBPM_BLK_SIZE;
	}
	*first_out = first;
	*last_out = prev;
	*nblk_out = nblk;
	return 0;
}

static int bcm6858_sbpm_free(u16 bn)
{
	u32 v = 0;
	int i;

	dmb();
	REG32(BCM6858_SBPM_FREE) = 0x800fc000U | (bn & BCM6858_SBPM_BN_MASK);
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(BCM6858_SBPM_FREE_STAT);
		if (v & BIT(31))
			return (v & 1U) ? 0 : -EFAULT;
		if (i >= 200)
			udelay(1);
	}
	return -ETIMEDOUT;
}

static u16 bcm6858_sbpm_next_bn(u16 bn)
{
	u32 v = 0;
	int i;

	dmb();
	REG32(BCM6858_SBPM_NEXT) = bn & BCM6858_SBPM_BN_MASK;
	dsb();
	for (i = 0; i < 2000; i++) {
		v = REG32(BCM6858_SBPM_NEXT_STAT);
		if ((v & BIT(31)) && !(v & BIT(30)))
			break;
		if (i >= 200)
			udelay(1);
	}
	if (i == 2000 || !(v & 1U) || (v & BIT(15)))
		return BCM6858_SBPM_NULL;
	return (v >> 1) & BCM6858_SBPM_BN_MASK;
}

static int bcm6858_sbpm_copy_chain(u16 first_bn, u8 *dst, u32 pkt_len)
{
	u16 bn = first_bn;
	u32 off, take;
	int blocks;

	if (pkt_len > BCM6858_RX_BUF_SIZE)
		return -EMSGSIZE;

	take = pkt_len < BCM6858_RX_FIRST_BYTES ? pkt_len :
						  BCM6858_RX_FIRST_BYTES;
	memcpy(dst,
	       (void *)(uintptr_t)(BCM6858_PSRAM_BASE + ((u32)bn << 7) +
				   BCM6858_RX_SOP_OFFSET),
	       take);
	off = take;
	if (off >= pkt_len)
		return 0;

	for (blocks = 0; blocks < 32; blocks++) {
		bn = bcm6858_sbpm_next_bn(bn);
		if (bn == BCM6858_SBPM_NULL)
			return 0;
		take = pkt_len - off;
		if (take > BCM6858_SBPM_BLK_SIZE)
			take = BCM6858_SBPM_BLK_SIZE;
		memcpy(dst + off,
		       (void *)(uintptr_t)(BCM6858_PSRAM_BASE + ((u32)bn << 7)),
		       take);
		off += take;
		if (off >= pkt_len)
			return 0;
	}
	return -EMSGSIZE;
}

/* =========================================================================
 * Pure-Source XRDP Fabric Cold-Start Init (UBUS, DMA1/SDMA1, BBH, DSPTCHR, Core 0)
 * ========================================================================= */

static void bcm6858_ubus_init(void)
{
	/* Enable UBUS_MSTR 0 & 1 */
	REG32(BCM6858_UBUS_MSTR(0) + 0x08UL) = 0x00020002U;
	REG32(BCM6858_UBUS_MSTR(0) + 0x00UL) = 0x00000001U;
	REG32(BCM6858_UBUS_MSTR(1) + 0x08UL) = 0x00020002U;
	REG32(BCM6858_UBUS_MSTR(1) + 0x00UL) = 0x00000001U;

	/* Program UBUS_SLV VPB / APB / DQM decode windows and mask all IRQs */
	REG32(BCM6858_UBUS_SLV + 0x04UL) = 0x82d00000U;
	REG32(BCM6858_UBUS_SLV + 0x08UL) = 0xffe00000U;
	REG32(BCM6858_UBUS_SLV + 0x0cUL) = 0x82e00000U;
	REG32(BCM6858_UBUS_SLV + 0x10UL) = 0xffe00000U;
	REG32(BCM6858_UBUS_SLV + 0x14UL) = 0x82100000U;
	REG32(BCM6858_UBUS_SLV + 0x18UL) = 0xfff00000U;
	REG32(BCM6858_UBUS_SLV + 0x88UL) = 0x00000000U; /* IER */
	REG32(BCM6858_UBUS_SLV + 0x80UL) = 0xffffffffU; /* ISR clear */
	dmb();
}

static void bcm6858_dma_sdma_init(void)
{
	size_t i;

	/* Soft-reset DMA1 & SDMA1 internal pointers */
	REG32(BCM6858_DMA1 + 0xd0UL) = 0x0000ffffU;
	REG32(BCM6858_SDMA1 + 0xd0UL) = 0x0000ffffU;
	dmb();
	udelay(10);
	REG32(BCM6858_DMA1 + 0xd0UL) = 0U;
	REG32(BCM6858_SDMA1 + 0xd0UL) = 0U;

	REG32(BCM6858_DMA1 + 0xd4UL) = 0x10U;	/* MAX_OTF */
	REG32(BCM6858_SDMA1 + 0xd4UL) = 0x08U;	/* MAX_OTF */

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		const struct bcm6858_port_map *pm = &bcm6858_ports[i];
		u32 s = pm->dma_slot;
		u32 periph = ((u32)pm->tx_bb_id << 8) | (u32)pm->rx_bb_id;

		/* DMA1 (DDR path) */
		REG32(BCM6858_DMA1 + 0x04UL + 4UL * s) = 0U;
		REG32(BCM6858_DMA1 + 0x24UL + 4UL * s) = pm->dma_rd;
		REG32(BCM6858_DMA1 + 0x44UL + 4UL * s) = pm->dma_uth;
		REG32(BCM6858_DMA1 + 0x64UL + 4UL * s) = 0x84U;
		REG32(BCM6858_DMA1 + 0x84UL + 4UL * s) = periph;
		REG32(BCM6858_DMA1 + 0xa4UL + 4UL * s) = 0U;

		/* SDMA1 (PSRAM path used by polled U-Boot SBPM RX/TX) */
		REG32(BCM6858_SDMA1 + 0x04UL + 4UL * s) = pm->dma_wr;
		REG32(BCM6858_SDMA1 + 0x24UL + 4UL * s) = pm->dma_rd;
		REG32(BCM6858_SDMA1 + 0x44UL + 4UL * s) = pm->dma_uth;
		REG32(BCM6858_SDMA1 + 0x64UL + 4UL * s) = 0x84U;
		REG32(BCM6858_SDMA1 + 0x84UL + 4UL * s) = periph;
		REG32(BCM6858_SDMA1 + 0xa4UL + 4UL * s) = 0U;
	}
	dmb();
}

static void bcm6858_bbh_init(void)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		const struct bcm6858_port_map *pm = &bcm6858_ports[i];
		uintptr_t tx = BCM6858_BBH_TX(pm->bbh);
		uintptr_t rx = BCM6858_BBH_RX(pm->bbh);

		/* Disable & soft-reset BBH_RX and BBH_TX */
		REG32(rx + 0x3cUL) = 0U;
		REG32(rx + 0x68UL) = 0x000000ffU;
		REG32(tx + 0xb0UL) = 0x00007fffU;
		dmb();
		udelay(10);
		REG32(rx + 0x68UL) = 0U;
		REG32(tx + 0xb0UL) = 0U;
		dmb();

		/* BBH_TX[bbh]: LAN Ethernet, DMA1/SDMA1/SBPM/FPM, Core 0 seq counter */
		REG32(tx + 0x00UL) = 0U; /* MACTYPE = Ethernet LAN */
		REG32(tx + 0x04UL) = ((u32)BCM6858_BB_ID_FPM << 24) |
				     ((u32)BCM6858_BB_ID_SBPM << 16) |
				     ((u32)BCM6858_BB_ID_SDMA1 << 8) |
				     (u32)BCM6858_BB_ID_DMA1;
		REG32(tx + 0x08UL) = 0U; /* rnr_src_id = Core 0 */
		REG32(tx + 0x0cUL) = 0x20200001U; /* DDR_CFG */
		/* RNRCFG_1: dedicated scratch 8B word offsets 0x368/0x369 (0x1b40/0x1b48) */
		REG32(tx + 0x10UL) = 0x03690368U;
		REG32(tx + 0x14UL) = 0U;
		/* RNRCFG_2: write completion byte to RNR0_MEM + 0x1b00 + lport*8 */
		REG32(tx + 0x18UL) = (0x0fU << 16) | (0x0360U + pm->lport);
		REG32(tx + 0x1cUL) = 0U;
		REG32(tx + 0x20UL) = pm->tx_dmacfg;
		REG32(tx + 0x24UL) = pm->tx_dmacfg;
		/*
		 * Preserve BBH_TX_SBPMCFG hardware default (0x00000c02):
		 * bits [12:8] = 0x0c (max OTF SBPM GET_NEXT requests = 12).
		 * Writing 0 zeroes max_otf_get_next and deadlocks every
		 * multi-BN TX frame with nblk >= 3 (> 256 B) on silicon!
		 */
		REG32(tx + 0x28UL) = 0x00000c02U;
		REG32(tx + 0x2cUL) = 0U;
		REG32(tx + 0x30UL) = 0U;
		REG32(tx + 0x34UL) = 0U;
		REG32(tx + 0x38UL) = 0U;
		REG32(tx + 0x3cUL) = pm->tx_dfifo;
		REG32(tx + 0x40UL) = 0U;
		REG32(tx + 0x44UL) = 0U;
		REG32(tx + 0x48UL) = 0U; /* Q2RNR -> Core 0 */
		REG32(tx + 0x4cUL) = 0U;
		REG32(tx + 0xb8UL) = 0U; /* CLK_GATE */

		/* LAN PD FIFO sizing (9 PDs @ base 0) */
		REG32(tx + 0x400UL) = 0x00090000U;
		REG32(tx + 0x450UL) = 0x00080008U;
		REG32(tx + 0x500UL) = 0U;
		REG32(tx + 0x550UL) = 0U;
		REG32(tx + 0x600UL) = 0U;
		REG32(tx + 0x604UL) = 1U;
		REG32(tx + 0x608UL) = pm->tx_thresh;
		REG32(tx + 0x60cUL) = 1U;
		REG32(tx + 0x610UL) = 1U;

		/* BBH_RX[bbh]: route into DSPTCHR normal VIQ = lport, excl VIQ = bbh */
		REG32(rx + 0x00UL) = ((u32)BCM6858_BB_ID_SBPM << 16) |
				     ((u32)BCM6858_BB_ID_DISPATCHER << 8) |
				     (u32)BCM6858_BB_ID_SDMA1;
		REG32(rx + 0x04UL) = ((u32)pm->bbh << 8) | (u32)pm->lport;
		REG32(rx + 0x08UL) = 0U;
		REG32(rx + 0x0cUL) = 0U;
		REG32(rx + 0x10UL) = 0U;
		REG32(rx + 0x14UL) = 0U;
		REG32(rx + 0x18UL) = 0U;
		REG32(rx + 0x1cUL) = pm->sdma_addr;
		REG32(rx + 0x20UL) = pm->sdma_cfg;
		REG32(rx + 0x24UL) = 0x40404040U;	/* MINPKT0 = 64 B */
		REG32(rx + 0x28UL) = 0x06000600U;	/* MAXPKT0 = 1536 B */
		REG32(rx + 0x2cUL) = 0x06000600U;	/* MAXPKT1 = 1536 B */
		REG32(rx + 0x30UL) = BCM6858_RX_SOP_OFFSET; /* 0x12 */
		REG32(rx + 0x34UL) = 0U;
		REG32(rx + 0x38UL) = 0U;
		REG32(rx + 0x40UL) = 0U;
		REG32(rx + 0x44UL) = 0xffU;
		REG32(rx + 0x48UL) = 0U;
		REG32(rx + 0x50UL) = 0U;
		REG32(rx + 0x54UL) = 0U;
		REG32(rx + 0x58UL) = 0U;
		REG32(rx + 0x5cUL) = 0U;
		REG32(rx + 0x60UL) = 0U; /* MACMODE = Ethernet */
		REG32(rx + 0x64UL) = 0x0fU;
		REG32(rx + 0x74UL) = 0U;
		REG32(rx + 0x78UL) = 0U;
	}
	dmb();
}

static void bcm6858_dsptchr_init(void)
{
	u32 q, i;
	size_t p;

	/* Disable DSPTCHR & all VIQs before programming */
	REG32(BCM6858_DSPTCHR + 0x0000UL) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0004UL) = 0U;
	dmb();

	/* Set non-congested thresholds across all 32 VIQs & global pools */
	for (q = 0; q < 32U; q++) {
		REG32(BCM6858_DSPTCHR + 0x0080UL + 4UL * q) = 0xff3ff3ffU;
		REG32(BCM6858_DSPTCHR + 0x0100UL + 4UL * q) = 0xff3ff3ffU;
		REG32(BCM6858_DSPTCHR + 0x0300UL + 4UL * q) = 0U;
		REG32(BCM6858_DSPTCHR + 0x0380UL + 4UL * q) = 0U;
		REG32(BCM6858_DSPTCHR + 0x2000UL + 0x20UL * q) = 0U;
		REG32(BCM6858_DSPTCHR + 0x200cUL + 0x20UL * q) = 0U;
	}
	REG32(BCM6858_DSPTCHR + 0x0180UL) = 0xff3ff3ffU;
	REG32(BCM6858_DSPTCHR + 0x0184UL) = 0x0a1c2162U;
	REG32(BCM6858_DSPTCHR + 0x04d0UL) = 0x0338U;
	REG32(BCM6858_DSPTCHR + 0x04d4UL) = 0x0338U;
	REG32(BCM6858_DSPTCHR + 0x04d8UL) = 0x00c8U;
	REG32(BCM6858_DSPTCHR + 0x04dcUL) = 0x00c8U;

	/* Initialize 1024-entry singly-linked BDRAM free list */
	for (i = 0; i < 1023U; i++)
		REG32(BCM6858_DSPTCHR + 0x3000UL + 4UL * i) = (i + 1U) << 2;
	REG32(BCM6858_DSPTCHR + 0x3000UL + 4UL * 1023U) = 0U;

	/* Carve 1 head/tail BDRAM node for VIQs 0..4; free list starts at 5 */
	for (q = 0; q < 5U; q++) {
		REG32(BCM6858_DSPTCHR + 0x2000UL + 0x20UL * q) = q;
		REG32(BCM6858_DSPTCHR + 0x200cUL + 0x20UL * q) = q;
	}
	REG32(BCM6858_DSPTCHR + 0x2700UL) = 5U;		/* FLLDES_HEAD */
	REG32(BCM6858_DSPTCHR + 0x2704UL) = 5U;		/* FLLDES_BFOUT */
	REG32(BCM6858_DSPTCHR + 0x2708UL) = 0x400U;	/* FLLDES_BFIN */
	REG32(BCM6858_DSPTCHR + 0x270cUL) = 0x3ffU;	/* FLLDES_TAIL */
	REG32(BCM6858_DSPTCHR + 0x2714UL) = 0x400U;	/* FLLDES_MIN */

	/* Configure active LAN VIQs (0, 1, 2, 4) -> BB_ID_RX_BBH_{4,1,2,0} */
	for (p = 0; p < ARRAY_SIZE(bcm6858_ports); p++) {
		const struct bcm6858_port_map *pm = &bcm6858_ports[p];
		u32 viq = pm->lport;

		REG32(BCM6858_DSPTCHR + 0x0300UL + 4UL * viq) = 0x0000435bU;
		REG32(BCM6858_DSPTCHR + 0x0380UL + 4UL * viq) = 0x00000400U;
		REG32(BCM6858_DSPTCHR + 0x0400UL + 4UL * viq) =
			0x00020000U | (u32)pm->rx_bb_id;
	}

	/* Route all VIQs to Runner (not QM), dispatch Core 0 PD @ 0x0140/8 = 0x28 */
	REG32(BCM6858_DSPTCHR + 0x04c0UL) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0480UL) = BCM6858_MEM_PD_TABLE >> 3;

	/* Assign Runner Group 0 to Core 0 Thread 0 (global task bit 0) */
	for (i = 0; i < 64U; i++)
		REG32(BCM6858_DSPTCHR + 0x0500UL + 4UL * i) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0500UL) = BIT(0);
	for (i = 0; i < 8U; i++)
		REG32(BCM6858_DSPTCHR + 0x0600UL + 4UL * i) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0600UL) = 0x00000017U; /* VIQs 0, 1, 2, 4 */
	REG32(BCM6858_DSPTCHR + 0x0620UL) = 0x00000017U; /* DLY_Q */
	REG32(BCM6858_DSPTCHR + 0x0624UL) = 0U;		 /* NON_DLY_Q */
	/*
	 * Seed DSPTCHR egress QM credits (0x0630/0x0634) so the reorder
	 * egress pop FSM drains completed drop PDs (W2[31]=1) back to FLL
	 * and restores CMN/GRNTED pools without requiring QM to be powered
	 * on. Drop PDs do not decrement QM credit (live-silicon verified).
	 */
	REG32(BCM6858_DSPTCHR + 0x0630UL) = 0x00000010U; /* EGRS_DLY_QM_CRDT */
	REG32(BCM6858_DSPTCHR + 0x0634UL) = 0x00000010U; /* EGRS_NON_DLY_QM_CRDT */

	for (i = 0; i < 32U; i++)
		REG32(BCM6858_DSPTCHR + 0x0900UL + 4UL * i) = 0U; /* all -> RG 0 */
	REG32(BCM6858_DSPTCHR + 0x0980UL) = 0x00000001U; /* RG 0: 1 avail task */
	REG32(BCM6858_DSPTCHR + 0x0984UL) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0850UL) = 0x00000201U; /* LB_CFG */
	REG32(BCM6858_DSPTCHR + 0x0990UL) = 0x0000001fU; /* clear ISR */
	dmb();

	/* Enable VIQs 0, 1, 2, 4 and start Dispatcher/Reorder */
	REG32(BCM6858_DSPTCHR + 0x0004UL) = 0x00000017U;
	REG32(BCM6858_DSPTCHR + 0x0000UL) = 0x00050101U;
	dmb();
}

static void bcm6858_rnr0_init_and_start(void)
{
	u32 i;
	size_t p;

	/* Halt Core 0 cleanly before loading IMEM / DMEM / CNTXT */
	REG32(BCM6858_RNR0_REGS + 0x0000UL) = 0x01ffe700U;
	dmb();
	udelay(50);

	/* Configure Quad 0 parser & UBUS decode defaults */
	REG32(BCM6858_RNR0_QUAD + 0x0404UL) = 0x20073c8fU;
	REG32(BCM6858_RNR0_QUAD + 0x0440UL) = 0x00570021U;
	REG32(BCM6858_RNR0_QUAD + 0x0400UL) = 0x00018008U;
	REG32(BCM6858_RNR0_QUAD + 0x0570UL) = 0x00000f20U;
	REG32(BCM6858_RNR0_QUAD + 0x0500UL) = 0x00000020U;
	REG32(BCM6858_RNR0_QUAD + 0x0850UL) = 0x00000001U;
	REG32(BCM6858_RNR0_QUAD + 0x0840UL) = 0x00000008U;
	REG32(BCM6858_RNR0_QUAD + 0x0844UL) = 0x00000008U;
	REG32(BCM6858_RNR0_QUAD + 0x0848UL) = 0x00000008U;
	REG32(BCM6858_RNR0_QUAD + 0x084cUL) = 0x00000008U;

	/* Configure Core 0 DMA windows (PSRAM Quad 0 = 0x826) */
	REG32(BCM6858_RNR0_REGS + 0x004cUL) = 0x00000001U;
	REG32(BCM6858_RNR0_REGS + 0x0040UL) = 0x002000f0U;
	REG32(BCM6858_RNR0_REGS + 0x0044UL) = 0x00000826U;

	/* Zero Core 0 DMEM (16 KiB) */
	for (i = 0; i < 0x4000U; i += 4U)
		REG32(BCM6858_RNR0_MEM + i) = 0U;

	/*
	 * Populate RX_FLOW_TABLE @ 0x0400 (512 x 2 B) mapping every possible
	 * LAN rx_flow_id encoding (0x100 + rx_bb_id, rx_bb_id, 0x100 + lport,
	 * and lport — all mutually disjoint) to LPORT src_port in byte[7:3].
	 */
	for (p = 0; p < ARRAY_SIZE(bcm6858_ports); p++) {
		const struct bcm6858_port_map *pm = &bcm6858_ports[p];
		u8 val = (u8)(pm->lport << 3);

		REG8(BCM6858_MEM_RX_FLOW_TABLE + ((0x100U + pm->rx_bb_id) << 1)) = val;
		REG8(BCM6858_MEM_RX_FLOW_TABLE + ((u32)pm->rx_bb_id << 1)) = val;
		REG8(BCM6858_MEM_RX_FLOW_TABLE + ((0x100U + pm->lport) << 1)) = val;
		REG8(BCM6858_MEM_RX_FLOW_TABLE + ((u32)pm->lport << 1)) = val;
	}

	/* Load clean-room GEN4 microcode into RNR_INST[0] (BE32); NOP-pad rest */
	for (i = 0; i < ARRAY_SIZE(bcm6858_rnr0_ucode); i++)
		REG32(BCM6858_RNR0_INST + 4UL * i) =
			bcm6858_b32(bcm6858_rnr0_ucode[i]);
	for (; i < BCM6858_RNR_INST_WORDS; i++)
		REG32(BCM6858_RNR0_INST + 4UL * i) =
			bcm6858_b32(BCM6858_RNR_NOP);

	/*
	 * Populate all 512 words of RNR_PRED (0x8221c000..0x8221c7fc):
	 * Hardware IMEM odd-parity for all non-branch opcodes ((insn >> 28) >= 2,
	 * i.e. (insn & 0xe0000000U) != 0), 0 for branch opcodes (verified 100%
	 * across all 40,960 stock rdpa.ko instructions and CFE Core 0).
	 */
	for (i = 0; i < BCM6858_RNR_PRED_WORDS; i++) {
		u16 pred16 = 0;
		u32 b;

		for (b = 0; b < 16U; b++) {
			u32 pc = i * 16U + b;
			u32 insn = (pc < ARRAY_SIZE(bcm6858_rnr0_ucode)) ?
				   bcm6858_rnr0_ucode[pc] : BCM6858_RNR_NOP;

			if ((insn & 0xe0000000U) &&
			    (__builtin_popcount(insn) & 1))
				pred16 |= (u16)(1U << b);
		}
		REG32(BCM6858_RNR0_PRED + 4UL * i) = bcm6858_b32((u32)pred16);
	}

	/* Zero all 16 thread contexts and seed Thread 0 (RX) & Thread 1 (TX) */
	for (i = 0; i < BCM6858_RNR_CNTXT_THREADS * BCM6858_RNR_CNTXT_STRIDE;
	     i += 4U)
		REG32(BCM6858_RNR0_CNTXT + i) = 0U;

	/* Park Threads 2..15 at vec_idle (0x01c0) so BBH_TX Thr-15 wakeups sleep safely */
	for (i = 2U; i < BCM6858_RNR_CNTXT_THREADS; i++)
		REG32(BCM6858_RNR_CNTXT_REG(i, 16)) = bcm6858_b32(0x01c0U << 16);

	/* Thread 0 (RX): PC = 0x0100 (word 0x40), PD = 0x0140, ring = 0x0800 */
	REG32(BCM6858_RNR_CNTXT_REG(0, 9)) = bcm6858_b32(0x04000000U);
	REG32(BCM6858_RNR_CNTXT_REG(0, 10)) = bcm6858_b32(BCM6858_BB_ID_DISPATCHER);
	REG32(BCM6858_RNR_CNTXT_REG(0, 11)) = bcm6858_b32(0U);
	REG32(BCM6858_RNR_CNTXT_REG(0, 16)) =
		bcm6858_b32((0x0100U << 16) | BCM6858_MEM_PD_TABLE);
	REG32(BCM6858_RNR_CNTXT_REG(0, 17)) = bcm6858_b32(0x0800U);

	/* Thread 1 (TX): PC = 0x0200 (word 0x80), TX PD = 0x0050, egress = 0x00dc */
	REG32(BCM6858_RNR_CNTXT_REG(1, 8)) = bcm6858_b32(0x0050U);
	REG32(BCM6858_RNR_CNTXT_REG(1, 9)) = bcm6858_b32(0x00dcU);
	REG32(BCM6858_RNR_CNTXT_REG(1, 16)) = bcm6858_b32(0x0200U << 16);

	/* Boot globals[1] = 1 and enable Runner Core 0 */
	REG32(BCM6858_MEM_GLOBALS_R1) = bcm6858_b32(1U);
	dsb();
	REG32(BCM6858_RNR0_REGS + 0x0000UL) = 0x01ffe701U;
	dsb();
	udelay(50);

	/* Enable BBH_RX on all 4 active LAN ports now that DSPTCHR & Core 0 are live */
	for (p = 0; p < ARRAY_SIZE(bcm6858_ports); p++)
		REG32(BCM6858_BBH_RX(bcm6858_ports[p].bbh) + 0x3cUL) = 0x3U;
	dmb();
}

static void bcm6858_rx_ring_flush(void)
{
	int tries;

	for (tries = 0; tries < BCM6858_RX_RING_SIZE; tries++) {
		uintptr_t e = BCM6858_MEM_RX_RING + ((u32)tries << 4);
		u32 w0, w1, first_bn;

		w1 = bcm6858_b32(REG32(e + 4));
		if (w1 == 0)
			continue;
		w0 = bcm6858_b32(REG32(e));
		REG32(e + 0x0c) = 0;
		REG32(e + 0x08) = 0;
		REG32(e + 0x00) = 0;
		REG32(e + 0x04) = 0;
		dmb();
		first_bn = (w0 >> 14) & BCM6858_SBPM_BN_MASK;
		if (first_bn < BCM6858_SBPM_BN_MASK)
			bcm6858_sbpm_free((u16)first_bn);
	}
	bcm6858_rx_idx = 0;
}

/* =========================================================================
 * Link Polling & Automatic Multi-Port Hot-Plug Switching
 * ========================================================================= */

static int bcm6858_qegphy_read_link(u32 phy, int *speed_out, int *duplex_out)
{
	u16 bmsr = 0, aux = 0;

	/* Double-read BMSR to clear latched link-down */
	if (bcm6858_mdio_c22_rd(phy, 1, &bmsr))
		return 0;
	if (bcm6858_mdio_c22_rd(phy, 1, &bmsr))
		return 0;
	if (!(bmsr & BIT(2)))
		return 0;

	if (bcm6858_mdio_c22_rd(phy, 0x19, &aux)) {
		*speed_out = 1000;
		*duplex_out = DUPLEX_FULL;
		return 1;
	}

	switch ((aux >> 8) & 0x7U) {
	case 1:
		*speed_out = 10;
		*duplex_out = DUPLEX_HALF;
		break;
	case 2:
		*speed_out = 10;
		*duplex_out = DUPLEX_FULL;
		break;
	case 3:
		*speed_out = 100;
		*duplex_out = DUPLEX_HALF;
		break;
	case 5:
		*speed_out = 100;
		*duplex_out = DUPLEX_FULL;
		break;
	case 6:
		*speed_out = 1000;
		*duplex_out = DUPLEX_HALF;
		break;
	case 7:
	default:
		*speed_out = 1000;
		*duplex_out = DUPLEX_FULL;
		break;
	}
	return 1;
}

static int bcm6858_xgphy_read_link(int *speed_out, int *duplex_out)
{
	u16 sts = 0;

	if (!bcm6858_xgphy_warm)
		return 0;
	if (bcm6858_mdio_c45_rd(BCM6858_XGPHY_MDIO_ADDR, 30, 0x400d, &sts))
		return 0;
	if ((sts & 0xc000U) != 0x4000U)
		return 0;
	/* Bit 5 = copper link up in BCM84891L firmware status register 30.0x400d */
	if (!(sts & BIT(5)))
		return 0;

	*duplex_out = DUPLEX_FULL;
	switch ((sts >> 2) & 0x7U) {
	case 0:
		*speed_out = 10;
		break;
	case 1:
		*speed_out = 2500;
		break;
	case 2:
		*speed_out = 100;
		break;
	case 3:
		*speed_out = 5000;
		break;
	case 4:
		*speed_out = 1000;
		break;
	case 6:
		*speed_out = 10000;
		break;
	default:
		return 0;
	}
	return 1;
}

static void bcm6858_hw_poll_links(struct tewa_hw *hw, bool force)
{
	size_t i;

	if (!force && get_timer(bcm6858_link_poll_ts) < 250)
		return;
	bcm6858_link_poll_ts = get_timer(0);
	g3000t_wdt_gpio_kick();

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		const struct bcm6858_port_map *pm = &bcm6858_ports[i];
		u32 port = pm->lport;
		int speed = 0, duplex = DUPLEX_FULL;
		int up;

		if (pm->is_10g)
			up = bcm6858_xgphy_read_link(&speed, &duplex);
		else
			up = bcm6858_qegphy_read_link(pm->phy_addr, &speed,
						      &duplex);

		if (up) {
			bool changed = !bcm6858_port_link[port] ||
				       bcm6858_port_speed[port] != speed ||
				       bcm6858_port_duplex[port] != duplex;

			bcm6858_port_link_mask |= BIT(port);
			if (changed) {
				bcm6858_lport_port_enable_link(port, speed,
							       duplex);
				bcm6858_port_link[port] = 1;
				bcm6858_port_speed[port] = speed;
				bcm6858_port_duplex[port] = duplex;
				printf("BCM6858 XRDP: port %u (%s) link up, %d Mbps %s duplex\n",
				       port, bcm6858_port_label(port), speed,
				       duplex == DUPLEX_FULL ? "full" : "half");
			}
		} else if (bcm6858_port_link[port]) {
			bcm6858_port_link[port] = 0;
			bcm6858_port_speed[port] = 0;
			bcm6858_port_link_mask &= ~BIT(port);
			bcm6858_lport_port_disable(port);
			printf("BCM6858 XRDP: port %u (%s) link down\n",
			       port, bcm6858_port_label(port));
		}
	}

	if (!(bcm6858_port_link_mask & BIT(hw->port)) &&
	    bcm6858_port_link_mask) {
		for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
			const struct bcm6858_port_map *pm = &bcm6858_ports[i];

			if (bcm6858_port_link_mask & BIT(pm->lport)) {
				hw->port = pm->lport;
				hw->phy_addr = pm->phy_addr;
				break;
			}
		}
	}
}

/* =========================================================================
 * HAL Contract (tewa_hw_*)
 * ========================================================================= */

int tewa_hw_init(struct tewa_hw *hw)
{
	int ret;

	memset(bcm6858_tx_seq, 0, sizeof(bcm6858_tx_seq));
	memset(bcm6858_port_link, 0, sizeof(bcm6858_port_link));
	memset(bcm6858_port_speed, 0, sizeof(bcm6858_port_speed));
	memset(bcm6858_port_duplex, 0, sizeof(bcm6858_port_duplex));
	bcm6858_port_link_mask = 0;
	bcm6858_rx_idx = 0;

	g3000t_wdt_gpio_kick();
	g3000t_reset_button_poll();

	printf("BCM6858 XRDP init: PMC LPORT/XRDP power-on\n");
	ret = bcm6858_pmc_lport_init();
	if (ret) {
		printf("BCM6858: PMC LPORT power-on failed (%d)\n", ret);
		return ret;
	}
	ret = bcm6858_pmc_xrdp_init();
	if (ret) {
		printf("BCM6858: PMC XRDP power-on failed (%d)\n", ret);
		return ret;
	}

	bcm6858_mdio_init();
	ret = bcm6858_qegphy_init();
	if (ret)
		return ret;

	bcm6858_xgphy_probe_warm();
	bcm6858_ubus_init();

	ret = bcm6858_sbpm_init();
	if (ret)
		return ret;

	bcm6858_lport_init_macs();
	bcm6858_dma_sdma_init();
	bcm6858_bbh_init();
	bcm6858_dsptchr_init();
	bcm6858_rnr0_init_and_start();

	g3000t_wdt_gpio_kick();
	g3000t_reset_button_poll();

	hw->qm_doorbell = (void *)(uintptr_t)BCM6858_RNR0_WAKEUP;
	hw->tx_ring = (void *)(uintptr_t)BCM6858_MEM_TX_HDR;
	hw->tx_egress = (void *)(uintptr_t)BCM6858_MEM_TX_EGRESS;
	hw->rx_ring = (void *)(uintptr_t)BCM6858_MEM_RX_RING;
	return 0;
}

int tewa_hw_start(struct tewa_hw *hw)
{
	size_t i;
	int tries;

	/* Synchronize software TX sequence counters with BBH_TX HW counters */
	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++) {
		u32 p = bcm6858_ports[i].lport;

		bcm6858_tx_seq[p] = REG8(BCM6858_MEM_TX_SEQ_BASE + p * 8UL);
	}
	bcm6858_rx_ring_flush();

	memset(bcm6858_port_link, 0, sizeof(bcm6858_port_link));
	memset(bcm6858_port_speed, 0, sizeof(bcm6858_port_speed));
	memset(bcm6858_port_duplex, 0, sizeof(bcm6858_port_duplex));
	bcm6858_port_link_mask = 0;

	/*
	 * Wait briefly (up to 2.5 s) for any linked port while servicing GPIO 2
	 * watchdog and LED marquee; never fail if unplugged (hot-plug active).
	 */
	for (tries = 0; tries < 50; tries++) {
		bcm6858_hw_poll_links(hw, true);
		if (bcm6858_port_link_mask)
			break;
		bcm6858_mdelay_poll(50);
	}

	if (!bcm6858_port_link_mask)
		puts("BCM6858 XRDP: no link yet on 1G eth0..eth2 (hot-plug active)\n");

	dmb();
	return 0;
}

void tewa_hw_stop(struct tewa_hw *hw)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++)
		bcm6858_lport_port_disable(bcm6858_ports[i].lport);

	bcm6858_rx_ring_flush();
	memset(bcm6858_port_link, 0, sizeof(bcm6858_port_link));
	bcm6858_port_link_mask = 0;
	dmb();
}

int tewa_hw_send(struct tewa_hw *hw, void *packet, int length)
{
	const struct bcm6858_port_map *pm;
	u32 len = length;
	u16 first_bn = 0, last_bn = 0;
	u8 nblk = 0;
	u32 egress_port = hw->port;
	u16 hdr16 = 0;
	int i, ret;
	u8 *src = packet;
	const char *ov;

	if (!src || length <= 0 || length > BCM6858_MAX_FRAME)
		return -EMSGSIZE;

	ov = env_get("g3000t_egress_port");
	if (ov)
		egress_port = simple_strtoul(ov, NULL, 0);
	pm = bcm6858_port_find(egress_port);
	if (!pm) {
		pm = &bcm6858_ports[0];
		egress_port = pm->lport;
	}

	/* Follow any linked port when selected port is down; drop cleanly if all down */
	if (!ov && !(bcm6858_port_link_mask & BIT(egress_port))) {
		size_t k;

		if (!bcm6858_port_link_mask)
			return 0;
		for (k = 0; k < ARRAY_SIZE(bcm6858_ports); k++) {
			if (bcm6858_port_link_mask & BIT(bcm6858_ports[k].lport)) {
				pm = &bcm6858_ports[k];
				egress_port = pm->lport;
				hw->port = egress_port;
				hw->phy_addr = pm->phy_addr;
				break;
			}
		}
	}

	if (len < 60) {
		memset(bcm6858_tx_stage, 0, 60);
		memcpy(bcm6858_tx_stage, src, len);
		src = bcm6858_tx_stage;
		len = 60;
	}

	for (i = 0; i < 50; i++) {
		u8 outstanding;

		hdr16 = bcm6858_b16(REG16(BCM6858_MEM_TX_HDR + 6)) & 0x3fffU;
		outstanding = (u8)(bcm6858_tx_seq[egress_port] -
				   REG8(BCM6858_MEM_TX_SEQ_BASE +
					egress_port * 8UL));
		if (hdr16 == 0 && outstanding <= 7)
			break;
		udelay(100);
	}
	if (i == 50) {
		printf("BCM6858 TX busy (port %u): len=%u out=%u\n",
		       egress_port, hdr16,
		       (u8)(bcm6858_tx_seq[egress_port] -
			    REG8(BCM6858_MEM_TX_SEQ_BASE +
				 egress_port * 8UL)));
		return -EBUSY;
	}

	ret = bcm6858_sbpm_alloc_chain(len, 0, src, &first_bn, &last_bn, &nblk);
	if (ret) {
		printf("BCM6858 SBPM alloc failed: %d\n", ret);
		return ret;
	}

	for (i = 0; i < 32; i += 4)
		REG32(BCM6858_MEM_TX_HDR + i) = 0;
	dmb();
	REG32(BCM6858_MEM_TX_HDR + 0x0c) = bcm6858_b32(0x40000000U | first_bn);
	REG32(BCM6858_MEM_TX_HDR + 0x08) = bcm6858_b32(0x40000000U | last_bn);
	/* Each LAN port has its own BBH_TX BB_ID (queue 0) */
	REG32(BCM6858_MEM_TX_EGRESS) = bcm6858_b32((u32)pm->tx_bb_id);
	dmb();
	REG32(BCM6858_MEM_TX_HDR + 0x04) =
		bcm6858_b32(0x80000000U | ((u32)nblk << 14) | (len & 0x3fffU));

	bcm6858_tx_seq[egress_port]++;
	dsb();
	REG32(BCM6858_RNR0_WAKEUP) = 1U; /* Wake Core 0 Thread 1 */
	dsb();
	if (!bcm6858_logged_first_tx) {
		bcm6858_logged_first_tx = true;
		printf("BCM6858 XRDP: first TX frame (%u B) queued on port %u\n",
		       len, egress_port);
	}
	return 0;
}

int tewa_hw_recv(struct tewa_hw *hw, uchar **packetp)
{
	u32 start = bcm6858_rx_idx & 0xffU;
	int tries;

	bcm6858_hw_poll_links(hw, false);

	for (tries = 0; tries < BCM6858_RX_RING_SIZE; tries++) {
		u32 idx = (start + tries * 4U) & 0xffU;
		uintptr_t e = BCM6858_MEM_RX_RING + (idx << 2);
		u32 w0, w1, w2, len, first_bn, src_port;
		const struct bcm6858_port_map *pm;
		int ret;

		w1 = bcm6858_b32(REG32(e + 4));
		if (w1 == 0)
			continue;
		w0 = bcm6858_b32(REG32(e));
		w2 = bcm6858_b32(REG32(e + 8));
		REG32(e + 0x0c) = 0;
		REG32(e + 0x08) = 0;
		REG32(e + 0x00) = 0;
		REG32(e + 0x04) = 0;
		dmb();
		bcm6858_rx_idx = (idx + 4U) & 0xffU;

		first_bn = (w0 >> 14) & BCM6858_SBPM_BN_MASK;
		len = (w1 >> 2) & 0x3fffU;
		src_port = (w2 >> 25) & 0x1fU;
		if (!len || first_bn >= BCM6858_SBPM_BN_MASK) {
			if (first_bn < BCM6858_SBPM_BN_MASK)
				bcm6858_sbpm_free((u16)first_bn);
			continue;
		}
		ret = bcm6858_sbpm_copy_chain((u16)first_bn, bcm6858_rx_stage,
					      len);
		bcm6858_sbpm_free((u16)first_bn);
		if (ret)
			continue;

		/* Track ingress port so replies always exit the peer's active port */
		pm = bcm6858_port_find(src_port);
		if (pm && (bcm6858_port_link_mask & BIT(src_port))) {
			hw->port = src_port;
			hw->phy_addr = pm->phy_addr;
		}

		if (!bcm6858_logged_first_rx) {
			bcm6858_logged_first_rx = true;
			printf("BCM6858 XRDP: first RX frame (%u B) on port %u\n",
			       len, src_port);
		}

		*packetp = bcm6858_rx_stage;
		return (int)len;
	}
	return -EAGAIN;
}

int tewa_hw_free_pkt(struct tewa_hw *hw, uchar *packet, int length)
{
	return 0;
}

int tewa_hw_set_mac(struct tewa_hw *hw, const u8 *enetaddr)
{
	memcpy(bcm6858_saved_mac, enetaddr, sizeof(bcm6858_saved_mac));
	bcm6858_saved_mac_valid = true;
	return 0;
}

int tewa_hw_get_mac(struct tewa_hw *hw, u8 *enetaddr)
{
	return -ENOSYS;
}

int tewa_hw_adjust_link(struct tewa_hw *hw, int speed, int duplex)
{
	if (!bcm6858_port_find(hw->port))
		return -EINVAL;
	bcm6858_lport_port_enable_link(hw->port, speed, duplex);
	return 0;
}

int tewa_hw_mdio_read(struct tewa_hw *hw, int phy, int reg)
{
	u16 val = 0xffff;
	int ret;

	ret = bcm6858_mdio_c22_rd(phy, reg, &val);
	return ret ? ret : (int)val;
}

int tewa_hw_mdio_write(struct tewa_hw *hw, int phy, int reg, u16 value)
{
	return bcm6858_mdio_c22_wr(phy, reg, value);
}

int tewa_hw_mdio_c45_read(struct tewa_hw *hw, int phy, int devad, int reg)
{
	u16 val = 0xffff;
	int ret;

	ret = bcm6858_mdio_c45_rd(phy, devad, reg, &val);
	return ret ? ret : (int)val;
}

int tewa_hw_mdio_c45_write(struct tewa_hw *hw, int phy, int devad, int reg,
			   u16 value)
{
	return bcm6858_mdio_c45_wr(phy, devad, reg, value);
}

int tewa_hw_set_promisc(struct tewa_hw *hw, bool enable)
{
	/* XLMAC receives all Ethernet frames to BBH/Runner without L2 filter */
	return 0;
}

void tewa_hw_remove(struct tewa_hw *hw)
{
	size_t i;

	/* Quiesce LPORT, BBH_RX, DSPTCHR, and Core 0 for clean Linux 6.18 handoff */
	tewa_hw_stop(hw);

	for (i = 0; i < ARRAY_SIZE(bcm6858_ports); i++)
		REG32(BCM6858_BBH_RX(bcm6858_ports[i].bbh) + 0x3cUL) = 0U;

	REG32(BCM6858_DSPTCHR + 0x0004UL) = 0U;
	REG32(BCM6858_DSPTCHR + 0x0000UL) = 0U;
	REG32(BCM6858_RNR0_REGS + 0x0000UL) = 0x01ffe700U;
	dmb();
	udelay(50);

	bcm6858_rx_ring_flush();
	dmb();
}
