/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Early low-level entry hooks for Broadcom BCM685xx boards:
 *   - Sony NSD-G3000T (BCM68580): capture prior-stage CFE FDT pointer (x0)
 *     in save_boot_params before start.S clobbers x0.
 *   - BCM68560 FLD boards (TEWA-1108V / FiberHome HG5382A3): cleanly flush
 *     D-cache and disable the vendor U-Boot's stale MMU/D-cache (left active
 *     by `go <addr>`) before C code runs, so dram_init() can safely read
 *     physical MEMC (0x80180010, unmapped in stock U-Boot's page tables) and
 *     relocate beyond 1 GiB if upgraded to 2 GiB RAM.
 */

#include <config.h>
#include <linux/linkage.h>
#include <asm/macro.h>
#include <asm/system.h>

#ifdef CONFIG_BCM685XX_BOARD_SONY_G3000T
.section .data
.align 3
.globl g3000t_cfe_fdt_addr
g3000t_cfe_fdt_addr:
	.quad	0

.section .text
.globl save_boot_params
save_boot_params:
	adrp	x8, g3000t_cfe_fdt_addr
	add	x8, x8, :lo12:g3000t_cfe_fdt_addr
	str	x0, [x8]
	b	save_boot_params_ret
#endif

#ifdef CONFIG_BCM685XX_BOARD_BCM6856_FLD
.section .text
ENTRY(lowlevel_init)
	mov	x29, lr
	mov	x21, #(CR_M | CR_C)

	switch_el x0, 3f, 2f, 1f

3:	mrs	x20, sctlr_el3
	tst	x20, x21
	b.eq	9f
	bl	__asm_flush_dcache_all
	bic	x20, x20, x21
	msr	sctlr_el3, x20
	isb
	bl	__asm_flush_dcache_all
	tlbi	alle3
	b	8f

2:	mrs	x20, sctlr_el2
	tst	x20, x21
	b.eq	9f
	bl	__asm_flush_dcache_all
	bic	x20, x20, x21
	msr	sctlr_el2, x20
	isb
	bl	__asm_flush_dcache_all
	tlbi	alle2
	b	8f

1:	mrs	x20, sctlr_el1
	tst	x20, x21
	b.eq	9f
	bl	__asm_flush_dcache_all
	bic	x20, x20, x21
	msr	sctlr_el1, x20
	isb
	bl	__asm_flush_dcache_all
	tlbi	vmalle1

8:	ic	iallu
	dsb	sy
	isb

9:	mov	lr, x29
	ret
ENDPROC(lowlevel_init)
#endif
