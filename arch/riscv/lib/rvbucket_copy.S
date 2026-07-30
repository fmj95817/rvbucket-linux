/* SPDX-License-Identifier: GPL-2.0-only */

#include <linux/linkage.h>
#include <asm/asm-extable.h>
#include <asm/csr.h>

	.macro rvb_user_fixup op reg addr target
100:
	\op	\reg, \addr
	_asm_extable	100b, \target
	.endm

	.macro rvb_user_cpy64 dst src target
100:
	.insn	r 0x0b, 0, 0, x0, \dst, \src
	_asm_extable	100b, \target
	.endm

/*
 * Large-copy implementation selected by fallback_scalar_usercopy.
 * a0: destination, a1: source, a2: bytes remaining.
 */
SYM_FUNC_START(__rvb_copy_user)
	li	t6, SR_SUM
	csrs	CSR_STATUS, t6

	/* Reach a word-aligned destination without unaligned stores. */
.Luser_align_word:
	andi	a3, a0, 3
	beqz	a3, .Luser_align_cacheline
	rvb_user_fixup lb, a4, 0(a1), .Luser_fault
	rvb_user_fixup sb, a4, 0(a0), .Luser_fault
	addi	a0, a0, 1
	addi	a1, a1, 1
	addi	a2, a2, -1
	j	.Luser_align_word

	/* The 128-byte dispatch threshold guarantees one complete block. */
.Luser_align_cacheline:
	addi	a3, a0, 63
	andi	a3, a3, -64
	beq	a0, a3, .Luser_cpy64_loop
.Luser_align_cacheline_loop:
	rvb_user_fixup lw, a4, 0(a1), .Luser_fault
	rvb_user_fixup sw, a4, 0(a0), .Luser_fault
	addi	a0, a0, 4
	addi	a1, a1, 4
	addi	a2, a2, -4
	bltu	a0, a3, .Luser_align_cacheline_loop

.Luser_cpy64_loop:
	li	a3, 64
	bltu	a2, a3, .Luser_tail
	rvb_user_cpy64 a0, a1, .Luser_fault
	addi	a0, a0, 64
	addi	a1, a1, 64
	addi	a2, a2, -64
	j	.Luser_cpy64_loop

.Luser_tail:
	csrc	CSR_STATUS, t6
	beqz	a2, .Luser_done
	tail	fallback_scalar_usercopy

.Luser_done:
	li	a0, 0
	ret

.Luser_fault:
	csrc	CSR_STATUS, t6
	mv	a0, a2
	ret
SYM_FUNC_END(__rvb_copy_user)

/*
 * Large kernel-memory copy implementation selected by __memcpy.
 * a0 is kept intact as the return value; t6 tracks the destination.
 */
SYM_FUNC_START(__rvb_memcpy)
	mv	t6, a0

.Lmemcpy_align_word:
	andi	a3, t6, 3
	beqz	a3, .Lmemcpy_align_cacheline
	lb	a4, 0(a1)
	sb	a4, 0(t6)
	addi	a1, a1, 1
	addi	t6, t6, 1
	addi	a2, a2, -1
	j	.Lmemcpy_align_word

.Lmemcpy_align_cacheline:
	addi	a3, t6, 63
	andi	a3, a3, -64
	beq	t6, a3, .Lmemcpy_cpy64_loop
.Lmemcpy_align_cacheline_loop:
	lw	a4, 0(a1)
	sw	a4, 0(t6)
	addi	a1, a1, 4
	addi	t6, t6, 4
	addi	a2, a2, -4
	bltu	t6, a3, .Lmemcpy_align_cacheline_loop

.Lmemcpy_cpy64_loop:
	li	a3, 64
	bltu	a2, a3, .Lmemcpy_tail
	.insn	r 0x0b, 0, 0, x0, t6, a1
	addi	t6, t6, 64
	addi	a1, a1, 64
	addi	a2, a2, -64
	j	.Lmemcpy_cpy64_loop

.Lmemcpy_tail:
	beqz	a2, .Lmemcpy_done
	add	a3, a1, a2
.Lmemcpy_tail_loop:
	lb	a4, 0(a1)
	sb	a4, 0(t6)
	addi	a1, a1, 1
	addi	t6, t6, 1
	bltu	a1, a3, .Lmemcpy_tail_loop

.Lmemcpy_done:
	ret
SYM_FUNC_END(__rvb_memcpy)
