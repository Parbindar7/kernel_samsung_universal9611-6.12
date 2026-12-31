// SPDX-License-Identifier: GPL-2.0

#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/tracepoint.h>
#include <trace/events/sched.h>
#include <asm/barrier.h>
#include <asm/sysreg.h>

#define FIMC_VBAR_NR_SLOTS	32

struct fimc_vbar_slot {
	u64 task;
	u64 active;
	u64 in_irq;
	u64 kernel_scs_sp;
	u64 orig_elr;
	u64 orig_spsr;
	u64 saved_x15;
	u64 saved_x16;
	u64 saved_x17;
	u64 saved_x18;
	u64 saved_x14;
	u64 saved_x13;
	u64 refcnt;
} __aligned(8);

struct fimc_vbar_slot fimc_vbar_slots[FIMC_VBAR_NR_SLOTS];
u64 fimc_orig_vbar;
u64 fimc_irq_scs_sp[8];
u64 fimc_irq_depth[8];

extern char fimc_custom_vbar[];

static inline struct fimc_vbar_slot *fimc_vbar_find(struct task_struct *t)
{
	int i;

	for (i = 0; i < FIMC_VBAR_NR_SLOTS; i++) {
		if (READ_ONCE(fimc_vbar_slots[i].task) == (u64)t)
			return &fimc_vbar_slots[i];
	}
	return NULL;
}

static void fimc_vbar_sched_switch(void *data, bool preempt,
				   struct task_struct *prev,
				   struct task_struct *next,
				   unsigned int prev_state)
{
	struct fimc_vbar_slot *s;

	if (!fimc_orig_vbar)
		return;

	s = fimc_vbar_find(next);
	if (s && READ_ONCE(s->active) && !READ_ONCE(s->in_irq)) {
		write_sysreg((u64)fimc_custom_vbar, vbar_el1);
		isb();
	} else if (read_sysreg(vbar_el1) != fimc_orig_vbar) {
		write_sysreg(fimc_orig_vbar, vbar_el1);
		isb();
	}
}

int fimc_vbar_scs_init(void)
{
	int ret;

	fimc_orig_vbar = read_sysreg(vbar_el1);
	ret = register_trace_sched_switch(fimc_vbar_sched_switch, NULL);
	if (ret) {
		pr_err("fimc-is: failed to register sched_switch tracepoint (%d)\n", ret);
		fimc_orig_vbar = 0;
		return ret;
	}
	pr_info("fimc-is: VBAR SCS trampoline ready (orig_vbar=0x%llx)\n",
		fimc_orig_vbar);
	return 0;
}

void fimc_vbar_scs_exit(void)
{
	if (!fimc_orig_vbar)
		return;
	unregister_trace_sched_switch(fimc_vbar_sched_switch, NULL);
	tracepoint_synchronize_unregister();
	fimc_orig_vbar = 0;
}
