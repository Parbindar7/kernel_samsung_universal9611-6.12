/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/asm-offsets.h>

#define FIMC_SLOT_TASK		0x00
#define FIMC_SLOT_ACTIVE	0x08
#define FIMC_SLOT_IN_IRQ	0x10
#define FIMC_SLOT_KSCS		0x18
#define FIMC_SLOT_ELR		0x20
#define FIMC_SLOT_SPSR		0x28
#define FIMC_SLOT_X15		0x30
#define FIMC_SLOT_X16		0x38
#define FIMC_SLOT_X17		0x40
#define FIMC_SLOT_X18		0x48
#define FIMC_SLOT_X14		0x50
#define FIMC_SLOT_X13		0x58
#define FIMC_SLOT_REFCNT	0x60
#define FIMC_SLOT_SIZE		0x68
#define FIMC_NR_SLOTS		32

#define FIMC_IN_INTERRUPT_MASK	0x00ffff00

#define FIMC_SPSR_TRAMP		0x3c5

	.text

.macro FIMC_VBAR_WRAP off
	.balign 0x80
	stp	x13, x14, [sp, #-48]!
	stp	x15, x16, [sp, #16]
	stp	x17, x18, [sp, #32]
	mov	x14, #\off
	b	fimc_vbar_el1h_common
.endm

.macro FIMC_VBAR_UNUSED off
	.balign 0x80
	adr_l	x16, fimc_orig_vbar
	ldr	x16, [x16]
	add	x16, x16, #\off
	br	x16
.endm

	.balign 2048
SYM_CODE_START(fimc_custom_vbar)
	FIMC_VBAR_UNUSED 0x000
	FIMC_VBAR_UNUSED 0x080
	FIMC_VBAR_UNUSED 0x100
	FIMC_VBAR_UNUSED 0x180

	FIMC_VBAR_WRAP 0x200
	FIMC_VBAR_WRAP 0x280
	FIMC_VBAR_WRAP 0x300
	FIMC_VBAR_WRAP 0x380

	FIMC_VBAR_UNUSED 0x400
	FIMC_VBAR_UNUSED 0x480
	FIMC_VBAR_UNUSED 0x500
	FIMC_VBAR_UNUSED 0x580

	FIMC_VBAR_UNUSED 0x600
	FIMC_VBAR_UNUSED 0x680
	FIMC_VBAR_UNUSED 0x700
	FIMC_VBAR_UNUSED 0x780
SYM_CODE_END(fimc_custom_vbar)

SYM_CODE_START_LOCAL(fimc_vbar_el1h_common)
	mrs	x15, sp_el0
	adr_l	x16, fimc_vbar_slots
	mov	x17, #FIMC_NR_SLOTS
1:
	ldr	x13, [x16, #FIMC_SLOT_TASK]
	cmp	x13, x15
	b.eq	2f
	add	x16, x16, #FIMC_SLOT_SIZE
	subs	x17, x17, #1
	b.ne	1b
	b	9f

2:
	ldr	x13, [x16, #FIMC_SLOT_ACTIVE]
	cbz	x13, 9f
	ldr	x13, [x16, #FIMC_SLOT_IN_IRQ]
	cbnz	x13, 9f

	ldp	x13, x15, [sp, #0x00]
	str	x13, [x16, #FIMC_SLOT_X13]
	str	x15, [x16, #FIMC_SLOT_X14]
	ldp	x13, x15, [sp, #0x10]
	str	x13, [x16, #FIMC_SLOT_X15]
	str	x15, [x16, #FIMC_SLOT_X16]
	ldp	x13, x15, [sp, #0x20]
	str	x13, [x16, #FIMC_SLOT_X17]
	str	x15, [x16, #FIMC_SLOT_X18]
	mrs	x13, elr_el1
	mrs	x15, spsr_el1
	str	x13, [x16, #FIMC_SLOT_ELR]
	str	x15, [x16, #FIMC_SLOT_SPSR]

	mov	x13, #1
	str	x13, [x16, #FIMC_SLOT_IN_IRQ]
	ldr	x18, [x16, #FIMC_SLOT_KSCS]

	adr_l	x13, fimc_vbar_restore_trampoline
	msr	elr_el1, x13
	mov	x13, #FIMC_SPSR_TRAMP
	msr	spsr_el1, x13

	adr_l	x13, fimc_orig_vbar
	ldr	x13, [x13]
	msr	vbar_el1, x13
	isb

	add	x16, x13, x14
	add	sp, sp, #48
	br	x16

9:

	adr_l	x13, fimc_orig_vbar
	ldr	x13, [x13]
	msr	vbar_el1, x13
	isb
	add	x16, x13, x14
	ldp	x13, x14, [sp, #0x00]
	ldr	x15, [sp, #0x10]
	ldp	x17, x18, [sp, #0x20]
	add	sp, sp, #48
	br	x16
SYM_CODE_END(fimc_vbar_el1h_common)

SYM_CODE_START_LOCAL(fimc_vbar_restore_trampoline)
	mrs	x15, sp_el0
	adr_l	x16, fimc_vbar_slots
	mov	x17, #FIMC_NR_SLOTS
1:
	ldr	x13, [x16, #FIMC_SLOT_TASK]
	cmp	x13, x15
	b.eq	2f
	add	x16, x16, #FIMC_SLOT_SIZE
	subs	x17, x17, #1
	b.ne	1b

	b	.

2:
	str	xzr, [x16, #FIMC_SLOT_IN_IRQ]
	ldr	x13, [x16, #FIMC_SLOT_ELR]
	msr	elr_el1, x13
	ldr	x13, [x16, #FIMC_SLOT_SPSR]
	msr	spsr_el1, x13
	ldr	x13, [x16, #FIMC_SLOT_ACTIVE]
	cbz	x13, 3f
	adr_l	x13, fimc_custom_vbar
	msr	vbar_el1, x13
	isb
3:
	ldr	x13, [x16, #FIMC_SLOT_X13]
	ldr	x14, [x16, #FIMC_SLOT_X14]
	ldr	x15, [x16, #FIMC_SLOT_X15]
	ldr	x17, [x16, #FIMC_SLOT_X17]
	ldr	x18, [x16, #FIMC_SLOT_X18]
	ldr	x16, [x16, #FIMC_SLOT_X16]
	eret
SYM_CODE_END(fimc_vbar_restore_trampoline)

SYM_CODE_START(fimc_scs_blob_call)
	mrs	x9, daif
	msr	daifset, #2

	sub	sp, sp, #64
	stp	x29, x30, [sp, #48]
	add	x29, sp, #48
	str	x9, [sp, #0]
	str	x18, [sp, #8]

	mrs	x11, sp_el0
	ldr	w10, [x11, #TSK_TI_PREEMPT]
	tst	w10, #FIMC_IN_INTERRUPT_MASK
	b.eq	1f

	mrs	x12, mpidr_el1
	lsr	x13, x12, #6
	and	x13, x13, #4
	and	x12, x12, #3
	orr	x13, x13, x12
	adr_l	x12, fimc_irq_depth
	ldr	x14, [x12, x13, lsl #3]
	adr_l	x15, fimc_irq_scs_sp
	ldr	x17, [x15, x13, lsl #3]
	str	x18, [x15, x13, lsl #3]
	add	x10, x14, #1
	str	x10, [x12, x13, lsl #3]
	mov	x10, #1
	str	x10, [sp, #16]
	str	x14, [sp, #24]
	str	x17, [sp, #8]
	b	2f

1:

	adr_l	x12, fimc_vbar_slots
	mov	x13, #FIMC_NR_SLOTS
10:
	ldr	x14, [x12, #FIMC_SLOT_TASK]
	cmp	x14, x11
	b.eq	12f
	add	x12, x12, #FIMC_SLOT_SIZE
	subs	x13, x13, #1
	b.ne	10b

	adr_l	x12, fimc_vbar_slots
	mov	x13, #FIMC_NR_SLOTS
11:
	ldxr	x14, [x12, #FIMC_SLOT_TASK]
	cbnz	x14, 110f
	stxr	w15, x11, [x12, #FIMC_SLOT_TASK]
	cbz	w15, 13f
	b	11b
110:
	clrex
	add	x12, x12, #FIMC_SLOT_SIZE
	subs	x13, x13, #1
	b.ne	11b

	str	xzr, [sp, #16]
	mov	x10, #2
	str	x10, [sp, #16]
	b	2f

12:

	ldr	x14, [x12, #FIMC_SLOT_ACTIVE]
	str	x14, [sp, #24]
	ldr	x14, [x12, #FIMC_SLOT_KSCS]
	str	x14, [sp, #32]
	ldr	x14, [x12, #FIMC_SLOT_REFCNT]
	add	x14, x14, #1
	str	x14, [x12, #FIMC_SLOT_REFCNT]
	b	14f
13:
	str	xzr, [sp, #24]
	str	xzr, [sp, #32]
	mov	x14, #1
	str	x14, [x12, #FIMC_SLOT_REFCNT]
14:
	str	x18, [x12, #FIMC_SLOT_KSCS]
	str	xzr, [x12, #FIMC_SLOT_IN_IRQ]
	mov	x14, #1
	str	x14, [x12, #FIMC_SLOT_ACTIVE]
	str	xzr, [sp, #16]

	adr_l	x13, fimc_custom_vbar
	msr	vbar_el1, x13
	isb

2:
	msr	daif, x9
	blr	x16
	msr	daifset, #2

	ldr	x10, [sp, #16]
	cmp	x10, #2
	b.eq	5f
	cbz	x10, 3f

	mrs	x12, mpidr_el1
	lsr	x13, x12, #6
	and	x13, x13, #4
	and	x12, x12, #3
	orr	x13, x13, x12
	adr_l	x12, fimc_irq_depth
	ldr	x14, [sp, #24]
	str	x14, [x12, x13, lsl #3]
	adr_l	x15, fimc_irq_scs_sp
	cbz	x14, 4f
	ldr	x17, [sp, #8]
	str	x17, [x15, x13, lsl #3]
	mov	x18, x17
	b	5f
4:
	ldr	x18, [x15, x13, lsl #3]
	b	5f

3:

	mrs	x11, sp_el0
	adr_l	x12, fimc_vbar_slots
	mov	x13, #FIMC_NR_SLOTS
30:
	ldr	x14, [x12, #FIMC_SLOT_TASK]
	cmp	x14, x11
	b.eq	31f
	add	x12, x12, #FIMC_SLOT_SIZE
	subs	x13, x13, #1
	b.ne	30b
	b	32f
31:
	ldr	x14, [sp, #24]
	str	x14, [x12, #FIMC_SLOT_ACTIVE]
	ldr	x15, [sp, #32]
	str	x15, [x12, #FIMC_SLOT_KSCS]
	cbnz	x14, 310f
	adr_l	x13, fimc_orig_vbar
	ldr	x13, [x13]
	msr	vbar_el1, x13
	isb
310:
	ldr	x14, [x12, #FIMC_SLOT_REFCNT]
	subs	x14, x14, #1
	str	x14, [x12, #FIMC_SLOT_REFCNT]
	b.ne	32f
	str	xzr, [x12, #FIMC_SLOT_TASK]
32:
	ldr	x18, [sp, #8]

5:
	ldr	x9, [sp, #0]
	ldp	x29, x30, [sp, #48]
	add	sp, sp, #64
	msr	daif, x9
	ret
SYM_CODE_END(fimc_scs_blob_call)

SYM_CODE_START(fimc_scs_cb_trampoline)
	mrs	x9, daif
	msr	daifset, #2

	sub	sp, sp, #48
	stp	x29, x30, [sp, #32]
	add	x29, sp, #32
	str	x9, [sp, #0]
	str	x18, [sp, #8]

	mrs	x12, mpidr_el1
	lsr	x13, x12, #6
	and	x13, x13, #4
	and	x12, x12, #3
	orr	x13, x13, x12
	adr_l	x12, fimc_irq_depth
	ldr	x14, [x12, x13, lsl #3]
	cbz	x14, 1f

	str	xzr, [x12, x13, lsl #3]
	adr_l	x15, fimc_irq_scs_sp
	ldr	x18, [x15, x13, lsl #3]
	mov	x10, #1
	str	x10, [sp, #16]
	str	x14, [sp, #24]
	b	2f

1:

	mrs	x11, sp_el0
	adr_l	x12, fimc_vbar_slots
	mov	x13, #FIMC_NR_SLOTS
10:
	ldr	x14, [x12, #FIMC_SLOT_TASK]
	cmp	x14, x11
	b.eq	11f
	add	x12, x12, #FIMC_SLOT_SIZE
	subs	x13, x13, #1
	b.ne	10b
	mov	x10, #2
	str	x10, [sp, #16]
	b	2f
11:
	str	xzr, [x12, #FIMC_SLOT_ACTIVE]
	adr_l	x13, fimc_orig_vbar
	ldr	x13, [x13]
	msr	vbar_el1, x13
	isb
	ldr	x18, [x12, #FIMC_SLOT_KSCS]
	str	xzr, [sp, #16]

2:
	msr	daif, x9
	blr	x16
	msr	daifset, #2

	ldr	x10, [sp, #16]
	cmp	x10, #2
	b.eq	4f
	cbz	x10, 3f

	mrs	x12, mpidr_el1
	lsr	x13, x12, #6
	and	x13, x13, #4
	and	x12, x12, #3
	orr	x13, x13, x12
	adr_l	x12, fimc_irq_depth
	ldr	x14, [sp, #24]
	str	x14, [x12, x13, lsl #3]
	adr_l	x15, fimc_irq_scs_sp
	str	x18, [x15, x13, lsl #3]
	b	4f

3:

	mrs	x11, sp_el0
	adr_l	x12, fimc_vbar_slots
	mov	x13, #FIMC_NR_SLOTS
30:
	ldr	x14, [x12, #FIMC_SLOT_TASK]
	cmp	x14, x11
	b.eq	31f
	add	x12, x12, #FIMC_SLOT_SIZE
	subs	x13, x13, #1
	b.ne	30b
	b	4f
31:
	str	x18, [x12, #FIMC_SLOT_KSCS]
	str	xzr, [x12, #FIMC_SLOT_IN_IRQ]
	mov	x14, #1
	str	x14, [x12, #FIMC_SLOT_ACTIVE]
	adr_l	x13, fimc_custom_vbar
	msr	vbar_el1, x13
	isb

4:
	ldr	x9, [sp, #0]
	ldr	x18, [sp, #8]
	ldp	x29, x30, [sp, #32]
	add	sp, sp, #48
	msr	daif, x9
	ret
SYM_CODE_END(fimc_scs_cb_trampoline)
