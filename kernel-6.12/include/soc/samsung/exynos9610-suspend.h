/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _SOC_SAMSUNG_EXYNOS9610_SUSPEND_H_
#define _SOC_SAMSUNG_EXYNOS9610_SUSPEND_H_

#include <linux/arm-smccc.h>
#include <linux/cache.h>
#include <linux/context_tracking.h>
#include <linux/cpuidle.h>
#include <linux/mm.h>
#include <linux/smp.h>
#include <linux/string.h>
#include <linux/types.h>
#include <asm/barrier.h>
#include <asm/memory.h>
#include <asm/pgtable-hwdef.h>
#include <asm/sysreg.h>

#define EXYNOS9610_MAX_CPUS		8

#define EX9610_CTX_X18			0x00
#define EX9610_CTX_X19			0x08
#define EX9610_CTX_X20			0x10
#define EX9610_CTX_X21			0x18
#define EX9610_CTX_X22			0x20
#define EX9610_CTX_X23			0x28
#define EX9610_CTX_X24			0x30
#define EX9610_CTX_X25			0x38
#define EX9610_CTX_X26			0x40
#define EX9610_CTX_X27			0x48
#define EX9610_CTX_X28			0x50
#define EX9610_CTX_X29			0x58
#define EX9610_CTX_X30			0x60
#define EX9610_CTX_SP			0x68
#define EX9610_CTX_SP_EL0		0x70
#define EX9610_CTX_TPIDR_EL0		0x78
#define EX9610_CTX_TPIDRRO_EL0		0x80
#define EX9610_CTX_TPIDR_EL1		0x88
#define EX9610_CTX_CONTEXTIDR_EL1	0x90
#define EX9610_CTX_CPACR_EL1		0x98
#define EX9610_CTX_VBAR_EL1		0xa0
#define EX9610_CTX_MDSCR_EL1		0xa8
#define EX9610_CTX_MAIR_EL1		0xb0
#define EX9610_CTX_TCR_EL1		0xb8
#define EX9610_CTX_TTBR0_EL1		0xc0
#define EX9610_CTX_TTBR1_EL1		0xc8
#define EX9610_CTX_SCTLR_EL1		0xd0
#define EX9610_CTX_IDMAP_PGD_PA		0xd8
#define EX9610_CTX_RESUME_VA		0xe0
#define EX9610_CTX_SELF_VA		0xe8

struct exynos9610_cpu_ctx {
	u64 x18;
	u64 x19, x20, x21, x22, x23, x24, x25, x26, x27, x28, x29, x30;
	u64 sp;
	u64 sp_el0;
	u64 tpidr_el0;
	u64 tpidrro_el0;
	u64 tpidr_el1;
	u64 contextidr_el1;
	u64 cpacr_el1;
	u64 vbar_el1;
	u64 mdscr_el1;
	u64 mair_el1;
	u64 tcr_el1;
	u64 ttbr0_el1;
	u64 ttbr1_el1;
	u64 sctlr_el1;
	u64 idmap_pgd_pa;
	u64 resume_va;
	u64 self_va;
} __aligned(64);

#define EX9610_STUB_DATA_OFF		0x200

struct exynos9610_suspend_state {
	void *stub_page;
	u64 stub_pa;
	u64 *idmap_pgd;
	u64 idmap_pgd_pa;
	struct exynos9610_cpu_ctx *ctx;
	u64 ctx_pa;
	bool ready;
};

static inline void exynos9610_dc_civac_range(const void *addr, size_t len)
{
	u64 ctr, line_size, cur, end;

	asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
	line_size = 4UL << ((ctr >> 16) & 0xf);
	cur = (u64)addr & ~(line_size - 1);
	end = (u64)addr + len;

	while (cur < end) {
		asm volatile("dc civac, %0" : : "r"(cur) : "memory");
		cur += line_size;
	}
	dsb(sy);
}

extern int __exynos9610_suspend_enter(struct exynos9610_cpu_ctx *ctx,
				      u32 fn_id, u32 state, u64 stub_pa);
extern void __exynos9610_resume_va(void);
extern char __exynos9610_resume_idmap_start[];
extern char __exynos9610_resume_idmap_end[];

#if defined(MODULE) || defined(EXYNOS9610_SUSPEND_OWNER)
asm(
".text\n"
".balign 8\n"
".globl __exynos9610_resume_idmap_start\n"
"__exynos9610_resume_idmap_start:\n"

"	mrs	x0, mpidr_el1\n"
"	lsr	x1, x0, #6\n"
"	and	x1, x1, #4\n"
"	and	x0, x0, #3\n"
"	orr	x0, x0, x1\n"
"	adr	x2, __exynos9610_resume_idmap_start\n"
"	add	x2, x2, #0x200\n"
"	ldr	x1, [x2, x0, lsl #3]\n"
"	cbz	x1, 9f\n"

"	ldr	x0, [x1, #0xe8]\n"
"	ldr	x3, [x1, #0xe0]\n"
"	ldr	x4, [x1, #0xb0]\n"
"	ldr	x5, [x1, #0xb8]\n"
"	bic	x5, x5, #(1 << 7)\n"
"	ldr	x6, [x1, #0xd8]\n"
"	ldr	x7, [x1, #0xc8]\n"
"	ldr	x8, [x1, #0xd0]\n"
"	msr	mair_el1, x4\n"
"	msr	tcr_el1, x5\n"
"	msr	ttbr0_el1, x6\n"
"	msr	ttbr1_el1, x7\n"
"	isb\n"
"	tlbi	vmalle1\n"
"	dsb	nsh\n"
"	ic	iallu\n"
"	dsb	nsh\n"
"	isb\n"
"	msr	sctlr_el1, x8\n"
"	isb\n"
"	br	x3\n"
"9:	wfe\n"
"	b	9b\n"
".globl __exynos9610_resume_idmap_end\n"
"__exynos9610_resume_idmap_end:\n"

".balign 8\n"
".globl __exynos9610_suspend_enter\n"
"__exynos9610_suspend_enter:\n"

"	str	x18, [x0, #0x00]\n"
"	stp	x19, x20, [x0, #0x08]\n"
"	stp	x21, x22, [x0, #0x18]\n"
"	stp	x23, x24, [x0, #0x28]\n"
"	stp	x25, x26, [x0, #0x38]\n"
"	stp	x27, x28, [x0, #0x48]\n"
"	stp	x29, x30, [x0, #0x58]\n"
"	mov	x9, sp\n"
"	mrs	x10, sp_el0\n"
"	stp	x9, x10, [x0, #0x68]\n"
"	mrs	x9, tpidr_el0\n"
"	mrs	x10, tpidrro_el0\n"
"	stp	x9, x10, [x0, #0x78]\n"
"	mrs	x9, tpidr_el1\n"
"	mrs	x10, contextidr_el1\n"
"	stp	x9, x10, [x0, #0x88]\n"
"	mrs	x9, cpacr_el1\n"
"	mrs	x10, vbar_el1\n"
"	stp	x9, x10, [x0, #0x98]\n"
"	mrs	x9, mdscr_el1\n"
"	mrs	x10, mair_el1\n"
"	stp	x9, x10, [x0, #0xa8]\n"
"	mrs	x9, tcr_el1\n"
"	mrs	x10, ttbr0_el1\n"
"	stp	x9, x10, [x0, #0xb8]\n"
"	mrs	x9, ttbr1_el1\n"
"	mrs	x10, sctlr_el1\n"
"	stp	x9, x10, [x0, #0xc8]\n"

"	mrs	x9, ctr_el0\n"
"	lsr	x9, x9, #16\n"
"	and	x9, x9, #0xf\n"
"	mov	x10, #4\n"
"	lsl	x10, x10, x9\n"
"	sub	x11, x10, #1\n"
"	bic	x12, x0, x11\n"
"	add	x13, x0, #0x100\n"
"1:	dc	civac, x12\n"
"	add	x12, x12, x10\n"
"	cmp	x12, x13\n"
"	b.lo	1b\n"
"	dsb	sy\n"

"	mov	x0, x1\n"
"	mov	x1, x2\n"
"	mov	x2, x3\n"
"	mov	x3, xzr\n"
"	mov	x4, xzr\n"
"	mov	x5, xzr\n"
"	mov	x6, xzr\n"
"	mov	x7, xzr\n"
"	smc	#0\n"

"	cbnz	x0, 2f\n"
"	mov	x0, #-95\n"
"2:	ret\n"

".balign 8\n"
".globl __exynos9610_resume_va\n"
"__exynos9610_resume_va:\n"

"	ldr	x9, [x0, #0xc0]\n"
"	ldr	x10, [x0, #0xb8]\n"
"	msr	ttbr0_el1, x9\n"
"	msr	tcr_el1, x10\n"
"	isb\n"
"	tlbi	vmalle1\n"
"	dsb	nsh\n"
"	isb\n"
"	ldp	x9, x10, [x0, #0x78]\n"
"	msr	tpidr_el0, x9\n"
"	msr	tpidrro_el0, x10\n"
"	ldp	x9, x10, [x0, #0x88]\n"
"	msr	tpidr_el1, x9\n"
"	msr	contextidr_el1, x10\n"
"	ldp	x9, x10, [x0, #0x98]\n"
"	msr	cpacr_el1, x9\n"
"	msr	vbar_el1, x10\n"
"	ldr	x9, [x0, #0xa8]\n"
"	msr	mdscr_el1, x9\n"
"	ldp	x9, x10, [x0, #0x68]\n"
"	mov	sp, x9\n"
"	msr	sp_el0, x10\n"
"	isb\n"
"	ldr	x18, [x0, #0x00]\n"
"	ldp	x19, x20, [x0, #0x08]\n"
"	ldp	x21, x22, [x0, #0x18]\n"
"	ldp	x23, x24, [x0, #0x28]\n"
"	ldp	x25, x26, [x0, #0x38]\n"
"	ldp	x27, x28, [x0, #0x48]\n"
"	ldp	x29, x30, [x0, #0x58]\n"
"	mov	x0, xzr\n"
"	ret\n"
".previous\n"
);
#endif

static inline int exynos9610_suspend_init(struct exynos9610_suspend_state *s)
{
	size_t stub_len = (size_t)(__exynos9610_resume_idmap_end -
				   __exynos9610_resume_idmap_start);
	u64 *ctx_table, mair, attr_idx, desc, l1_idx;
	int cpu;

	if (stub_len > EX9610_STUB_DATA_OFF)
		return -EINVAL;

	s->stub_page = (void *)get_zeroed_page(GFP_KERNEL | GFP_DMA32);
	s->idmap_pgd = (u64 *)get_zeroed_page(GFP_KERNEL | GFP_DMA32);
	s->ctx = (struct exynos9610_cpu_ctx *)get_zeroed_page(GFP_KERNEL | GFP_DMA32);
	if (!s->stub_page || !s->idmap_pgd || !s->ctx) {
		free_page((unsigned long)s->stub_page);
		free_page((unsigned long)s->idmap_pgd);
		free_page((unsigned long)s->ctx);
		memset(s, 0, sizeof(*s));
		return -ENOMEM;
	}

	s->stub_pa = virt_to_phys(s->stub_page);
	s->idmap_pgd_pa = virt_to_phys(s->idmap_pgd);
	s->ctx_pa = virt_to_phys(s->ctx);

	asm volatile("mrs %0, mair_el1" : "=r"(mair));
	attr_idx = 0;
	for (int i = 0; i < 8; i++) {
		if (((mair >> (i * 8)) & 0xff) == 0xff) {
			attr_idx = i;
			break;
		}
	}
	l1_idx = (s->stub_pa >> 30) & 0x1ffUL;
	desc = (s->stub_pa & ~((1UL << 30) - 1)) |
	       PMD_TYPE_SECT |
	       (attr_idx << 2) |
	       PMD_SECT_AF |
	       (3UL << 8) |
	       PMD_SECT_RDONLY |
	       PMD_SECT_UXN;
	s->idmap_pgd[l1_idx] = desc;

	memcpy(s->stub_page, __exynos9610_resume_idmap_start, stub_len);
	ctx_table = (u64 *)((u8 *)s->stub_page + EX9610_STUB_DATA_OFF);
	for (cpu = 0; cpu < EXYNOS9610_MAX_CPUS; cpu++) {
		struct exynos9610_cpu_ctx *c = &s->ctx[cpu];

		c->idmap_pgd_pa = s->idmap_pgd_pa;
		c->resume_va = (u64)__exynos9610_resume_va;
		c->self_va = (u64)c;
		ctx_table[cpu] = s->ctx_pa + cpu * sizeof(*c);
	}

	exynos9610_dc_civac_range(s->idmap_pgd, PAGE_SIZE);
	exynos9610_dc_civac_range(s->stub_page, PAGE_SIZE);
	exynos9610_dc_civac_range(s->ctx, PAGE_SIZE);
	asm volatile("ic iallu" : : : "memory");
	dsb(sy);
	isb();

	s->ready = true;
	return 0;
}

static inline void exynos9610_suspend_exit(struct exynos9610_suspend_state *s)
{
	if (!s->ready)
		return;
	free_page((unsigned long)s->stub_page);
	free_page((unsigned long)s->idmap_pgd);
	free_page((unsigned long)s->ctx);
	memset(s, 0, sizeof(*s));
}

static inline int exynos9610_do_cpu_suspend(struct exynos9610_suspend_state *s,
					    u32 fn_id, u32 state)
{
	unsigned int cpu = smp_processor_id();
	unsigned long daif;
	int ret;

	if (!s->ready || cpu >= EXYNOS9610_MAX_CPUS)
		return -ENODEV;

	asm volatile("mrs %0, daif\n\tmsr daifset, #0xf" : "=r"(daif) : : "memory");
	ct_cpuidle_enter();
	ret = __exynos9610_suspend_enter(&s->ctx[cpu], fn_id, state, s->stub_pa);
	ct_cpuidle_exit();
	asm volatile("msr daif, %0" : : "r"(daif) : "memory");

	return ret;
}

#endif
