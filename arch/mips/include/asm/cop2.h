/*
 * This file is subject to the terms and conditions of the GNU General Public
 * License.  See the file "COPYING" in the main directory of this archive
 * for more details.
 *
 * Copyright (C) 2009 Wind River Systems,
 *   written by Ralf Baechle <ralf@linux-mips.org>
 */
#ifndef __ASM_COP2_H
#define __ASM_COP2_H

#include <linux/notifier.h>

#if defined(CONFIG_CPU_CAVIUM_OCTEON)

extern void octeon_cop2_save(struct octeon_cop2_state *);
extern void octeon_cop2_restore(struct octeon_cop2_state *);

#define cop2_save(r)		octeon_cop2_save(&(r)->thread.cp2)
#define cop2_restore(r)		octeon_cop2_restore(&(r)->thread.cp2)

#define cop2_present		1
#define cop2_lazy_restore	1

#elif defined(CONFIG_INGENIC_XBURST_MXU2) || defined(CONFIG_INGENIC_XBURST_MXU3)

#ifdef CONFIG_INGENIC_XBURST_MXU2
struct xburst_cop2_state;

extern void xburst_cop2_save(struct xburst_cop2_state *st);
extern void xburst_cop2_restore(struct xburst_cop2_state *st);

/* SIMD sections in kernel code; the user task's registers survive them */
void kernel_mxu_begin_partial(unsigned int mask);
void kernel_mxu_end(void);
#endif

#ifdef CONFIG_INGENIC_XBURST_MXU3
struct xburst_mxu3_state;

extern bool xburst_mxu3_present;
extern void xburst_mxu3_save(struct xburst_mxu3_state *st);
extern void xburst_mxu3_restore(struct xburst_mxu3_state *st);

/* SIMD sections in kernel code; the user task's registers survive them */
int kernel_mxuv3_begin_partial(unsigned int num_regs);
void kernel_mxuv3_end(void);
#define kernel_mxuv3_begin()	kernel_mxuv3_begin_partial(32)

/* extended signal context: size to reserve, save at delivery, put back */
size_t xburst_mxu3_sigctx_size(void);
int xburst_mxu3_save_sigctx(void __user *buf);
int xburst_mxu3_restore_sigctx(void __user *buf, unsigned int size);

/* CPUs an MXU3 user may run on; see asm/mmu_context.h */
const struct cpumask *xburst_mxu3_task_cpus(struct task_struct *p,
					    const struct cpumask *all);
void xburst_mxu3_exec(void);
#endif

#if defined(CONFIG_INGENIC_XBURST_MXU2) && defined(CONFIG_INGENIC_XBURST_MXU3)
/* A kernel built for both generations tells them apart at run time */
#define cop2_save(r)							\
do {									\
	struct task_struct *__t = (r);					\
									\
	if (xburst_mxu3_present)					\
		xburst_mxu3_save(&__t->thread.mxu3);			\
	else								\
		xburst_cop2_save(&__t->thread.cp2);			\
} while (0)
#define cop2_restore(r)							\
do {									\
	struct task_struct *__t = (r);					\
									\
	if (xburst_mxu3_present)					\
		xburst_mxu3_restore(&__t->thread.mxu3);			\
	else								\
		xburst_cop2_restore(&__t->thread.cp2);			\
} while (0)
#elif defined(CONFIG_INGENIC_XBURST_MXU3)
#define cop2_save(r)		xburst_mxu3_save(&(r)->thread.mxu3)
#define cop2_restore(r)		xburst_mxu3_restore(&(r)->thread.mxu3)
#else
#define cop2_save(r)		xburst_cop2_save(&(r)->thread.cp2)
#define cop2_restore(r)		xburst_cop2_restore(&(r)->thread.cp2)
#endif

#define cop2_present		1
#define cop2_lazy_restore	1

#elif defined(CONFIG_CPU_LOONGSON64)

#define cop2_present		1
#define cop2_lazy_restore	1
#define cop2_save(r)		do { (void)(r); } while (0)
#define cop2_restore(r)		do { (void)(r); } while (0)

#else

#define cop2_present		0
#define cop2_lazy_restore	0
#define cop2_save(r)		do { (void)(r); } while (0)
#define cop2_restore(r)		do { (void)(r); } while (0)
#endif

enum cu2_ops {
	CU2_EXCEPTION,
	CU2_LWC2_OP,
	CU2_LDC2_OP,
	CU2_SWC2_OP,
	CU2_SDC2_OP,
};

extern int register_cu2_notifier(struct notifier_block *nb);
extern int cu2_notifier_call_chain(unsigned long val, void *v);

#define cu2_notifier(fn, pri)						\
({									\
	static struct notifier_block fn##_nb = {			\
		.notifier_call = fn,					\
		.priority = pri						\
	};								\
									\
	register_cu2_notifier(&fn##_nb);				\
})

#endif /* __ASM_COP2_H */
