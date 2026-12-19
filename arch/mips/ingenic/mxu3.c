// SPDX-License-Identifier: GPL-2.0
/*
 * XBurst2 MXU3 SIMD unit (coprocessor 2) support
 *
 * MXU3 has 32 512-bit vector registers, 4 vector sum registers and a
 * control/status register (MCSR). User tasks get Status.CU2 on their first
 * MXU3 instruction; the context is saved when such a task is switched out
 * and restored lazily on its next MXU3 instruction, as for the XBurst1 MXU2.
 * Nothing stays in the registers across a switch, so a task may move
 * between the cores freely, as long as each of them has the unit: the T40 has
 * it on CPU0 only (Config1.C2 clear on CPU1, where every coprocessor 2
 * instruction raises a CpU exception even with Status.CU2 set). A task that
 * traps on such a CPU is restricted to the CPUs that have it, for good: the
 * restriction is part of task_cpu_possible_mask(). CU2 is cleared
 * whenever a task is switched out, so a task never reaches a CPU without the
 * unit with CU2 set and the kernel never saves or restores there.
 */

#include <linux/bug.h>
#include <linux/cpumask.h>
#include <linux/cpuhotplug.h>
#include <linux/errno.h>
#include <linux/context_tracking.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/irqflags.h>
#include <linux/notifier.h>
#include <linux/percpu.h>
#include <linux/preempt.h>
#include <linux/ptrace.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/sched/task_stack.h>
#include <linux/stddef.h>
#include <linux/uaccess.h>

#include <asm/cop2.h>
#include <asm/cpu.h>
#include <asm/cpu-info.h>
#include <asm/cpu-type.h>
#include <asm/hazards.h>
#include <asm/mipsregs.h>
#include <asm/processor.h>
#include <asm/setup.h>
#include <asm/traps.h>
#include <asm/ucontext.h>

#define MCSR_CAUSE_E	BIT(17)	/* unimplemented operation, always enabled */
#define MCSR_CAUSE_V	BIT(16)
#define MCSR_CAUSE_Z	BIT(15)
#define MCSR_CAUSE_O	BIT(14)
#define MCSR_CAUSE_U	BIT(13)
#define MCSR_CAUSE_I	BIT(12)
#define MCSR_CAUSE	GENMASK(17, 12)
#define MCSR_ENABLES	GENMASK(11, 7)

extern asmlinkage void handle_mxu3_fpe(void);

bool xburst_mxu3_present;

/* CPUs with Config1.C2 set, filled in as they come online */
static struct cpumask xburst_mxu3_cpus;

/* some CPU lacks the unit; set once, before user space can run */
static bool xburst_mxu3_asymmetric;

static bool mxu3_cpu_has_unit(void)
{
	return read_c0_config1() & MIPS_CONF1_C2;
}

/* cfcmxu $1, mcsr and ctcmxu mcsr, $1: the assembler has no MXU3 */
static u32 mcsr_read(void)
{
	u32 v;

	__asm__ __volatile__(".set push\n\t.set noat\n\t"
			     ".word 0x7010f843\n\t"
			     "move %0, $1\n\t"
			     ".set pop"
			     : "=r" (v));

	return v;
}

static void mcsr_write(u32 v)
{
	__asm__ __volatile__(".set push\n\t.set noat\n\t"
			     "move $1, %0\n\t"
			     ".word 0x7031f803\n\t"
			     ".set pop"
			     : : "r" (v));
}

static unsigned int mxu3_enable(void)
{
	unsigned int status = read_c0_status();

	write_c0_status(status | ST0_CU2);
	_ehb();

	return status;
}

asmlinkage void do_mxu3_fpe(struct pt_regs *regs)
{
	enum ctx_state prev_state = exception_enter();
	unsigned int status;
	int code = FPE_FLTUNK;
	u32 mcsr, cause;

	/*
	 * Cause must be cleared before anything can switch the task out:
	 * writing MCSR back with a Cause bit whose Enable is set raises the
	 * exception again, in the kernel.
	 */
	status = mxu3_enable();
	mcsr = mcsr_read();
	mcsr_write(mcsr & ~MCSR_CAUSE);
	write_c0_status(status);
	local_irq_enable();

	die_if_kernel("MXU3 FP exception in kernel code", regs);

	cause = mcsr & MCSR_CAUSE & (((mcsr & MCSR_ENABLES) << 5) | MCSR_CAUSE_E);
	if (cause & MCSR_CAUSE_V)
		code = FPE_FLTINV;
	else if (cause & MCSR_CAUSE_Z)
		code = FPE_FLTDIV;
	else if (cause & MCSR_CAUSE_O)
		code = FPE_FLTOVF;
	else if (cause & MCSR_CAUSE_U)
		code = FPE_FLTUND;
	else if (cause & MCSR_CAUSE_I)
		code = FPE_FLTRES;
	force_sig_fault(SIGFPE, code, (void __user *)regs->cp0_epc);

	exception_exit(prev_state);
}

/*
 * Kernel use of the unit by a closed-source module's SIMD routines. The task
 * that called into the kernel may own live MXU3 registers (the CU2 notifier
 * below loads them lazily and nothing saves them on kernel entry), so the
 * section keeps them in a per-CPU buffer and puts them back at the end.
 * Preemption stays off in between: the buffer belongs to the CPU.
 */
static DEFINE_PER_CPU(struct xburst_mxu3_state, kernel_mxu3_ctx);
static DEFINE_PER_CPU(unsigned int, kernel_mxu3_status);

/*
 * Returns -ENODEV, with preemption still on and no section open, when the CPU
 * has no MXU3 (T40 CPU1): the caller must use its scalar fallback and not call
 * kernel_mxuv3_end().
 */
int kernel_mxuv3_begin_partial(unsigned int num_regs)
{
	unsigned int status;

	/* One buffer per CPU: a section must not nest in interrupt context */
	WARN_ON_ONCE(!in_task());
	preempt_disable();
	if (!mxu3_cpu_has_unit()) {
		preempt_enable();
		return -ENODEV;
	}
	status = mxu3_enable();
	__this_cpu_write(kernel_mxu3_status, status);
	xburst_mxu3_save(this_cpu_ptr(&kernel_mxu3_ctx));

	return 0;
}
EXPORT_SYMBOL_GPL(kernel_mxuv3_begin_partial);

void kernel_mxuv3_end(void)
{
	xburst_mxu3_restore(this_cpu_ptr(&kernel_mxu3_ctx));
	write_c0_status(__this_cpu_read(kernel_mxu3_status));
	preempt_enable();
}
EXPORT_SYMBOL_GPL(kernel_mxuv3_end);

/*
 * A task that has used the unit may only run on the CPUs that have it. This
 * is reported through task_cpu_possible_mask(), so the scheduler, cpusets and
 * sched_setaffinity() all honour it: a request is cut down to those CPUs and
 * fails with EINVAL when nothing is left, as for 32-bit tasks on arm64 CPUs
 * without AArch32. The mask is per CPU capability, not per online state;
 * CPU0 cannot be taken offline (xb2_cpu_disable()), so on the T40 a CPU with
 * the unit is always there.
 */
const struct cpumask *xburst_mxu3_task_cpus(struct task_struct *p,
					    const struct cpumask *all)
{
	if (!READ_ONCE(xburst_mxu3_asymmetric) ||
	    !READ_ONCE(p->thread.mxu3.used))
		return all;

	return &xburst_mxu3_cpus;
}

/*
 * Mark the task as an MXU3 user and move it to a CPU that has the unit. The
 * affinity it asked for is kept in user_cpus_ptr and comes back at exec.
 */
static int xburst_mxu3_restrict_task(void)
{
	if (!cpumask_intersects(&xburst_mxu3_cpus, cpu_active_mask))
		return -ENODEV;

	WRITE_ONCE(current->thread.mxu3.used, true);
	force_compatible_cpus_allowed_ptr(current);

	return 0;
}

/* A new image starts without MXU3 and gets its requested affinity back */
void xburst_mxu3_exec(void)
{
	if (!READ_ONCE(current->thread.mxu3.used))
		return;

	WRITE_ONCE(current->thread.mxu3.used, false);
	if (xburst_mxu3_asymmetric)
		relax_compatible_cpus_allowed_ptr(current);
}

static int xburst_mxu3_cu2_call(struct notifier_block *nfb,
				unsigned long action, void *data)
{
	struct pt_regs *regs = data;
	unsigned long flags;
	unsigned int status;

	if (action != CU2_EXCEPTION || !user_mode(regs))
		return NOTIFY_OK;

	/*
	 * Before the unit is given out: the affinity must already exclude the
	 * CPUs without it, as the load balancer only looks at that.
	 */
	if (READ_ONCE(xburst_mxu3_asymmetric) &&
	    !READ_ONCE(current->thread.mxu3.used) &&
	    xburst_mxu3_restrict_task()) {
		force_sig_fault(SIGILL, ILL_COPROC,
				(void __user *)regs->cp0_epc);

		return NOTIFY_STOP;
	}

	local_irq_save(flags);
	if (!mxu3_cpu_has_unit()) {
		local_irq_restore(flags);

		/*
		 * CU2 stays clear: the instruction runs again once the task
		 * is on a CPU with the unit.
		 */
		if (xburst_mxu3_restrict_task())
			force_sig_fault(SIGILL, ILL_COPROC,
					(void __user *)regs->cp0_epc);

		return NOTIFY_STOP;
	}

	regs->cp0_status |= ST0_CU2;
	WRITE_ONCE(current->thread.mxu3.used, true);
	status = mxu3_enable();
	xburst_mxu3_restore(&current->thread.mxu3);
	write_c0_status(status);
	local_irq_restore(flags);

	return NOTIFY_STOP;
}

/*
 * A signal handler may use the unit too, so a frame carries the context of
 * the interrupted code and sigreturn puts it back. Like a context switch,
 * delivery saves the live registers and drops CU2: the handler loads the
 * saved state on its first instruction, and no switch saves the registers
 * over the copy while it is made.
 */
size_t xburst_mxu3_sigctx_size(void)
{
	if (!xburst_mxu3_present || !current->thread.mxu3.used)
		return 0;

	return sizeof(struct mxu3_extcontext);
}

int xburst_mxu3_save_sigctx(void __user *buf)
{
	struct mxu3_extcontext __user *ctx = buf;
	struct xburst_mxu3_state *st = &current->thread.mxu3;
	struct pt_regs *regs = task_pt_regs(current);
	int err;

	if (!xburst_mxu3_present || !st->used)
		return 0;

	preempt_disable();
	if (regs->cp0_status & ST0_CU2) {
		unsigned int status = mxu3_enable();

		xburst_mxu3_save(st);
		write_c0_status(status);
		regs->cp0_status &= ~ST0_CU2;
	}
	preempt_enable();

	err = __put_user(MXU3_EXTCONTEXT_MAGIC, &ctx->ext.magic);
	err |= __put_user(sizeof(*ctx), &ctx->ext.size);
	err |= copy_to_user(ctx->vpr, st->vpr, sizeof(ctx->vpr));
	err |= copy_to_user(ctx->vsr, st->vsr, sizeof(ctx->vsr));
	err |= __put_user(st->mcsr, &ctx->mcsr);

	return err ? -EFAULT : sizeof(*ctx);
}

int xburst_mxu3_restore_sigctx(void __user *buf, unsigned int size)
{
	struct mxu3_extcontext __user *ctx = buf;
	struct xburst_mxu3_state *st = &current->thread.mxu3;
	int err;

	if (!xburst_mxu3_present || size != sizeof(*ctx))
		return -EINVAL;

	/* without CU2 no switch saves the registers over what is copied */
	task_pt_regs(current)->cp0_status &= ~ST0_CU2;

	err = copy_from_user(st->vpr, ctx->vpr, sizeof(st->vpr));
	err |= copy_from_user(st->vsr, ctx->vsr, sizeof(st->vsr));
	err |= __get_user(st->mcsr, &ctx->mcsr);
	st->used = true;

	return err ? -EFAULT : 0;
}

static int xburst_mxu3_cpu_online(unsigned int cpu)
{
	if (mxu3_cpu_has_unit()) {
		cpumask_set_cpu(cpu, &xburst_mxu3_cpus);
		pr_info("XBurst MXU3 on CPU%u (Config1 %08x)\n", cpu,
			read_c0_config1());
	} else {
		cpumask_clear_cpu(cpu, &xburst_mxu3_cpus);
		WRITE_ONCE(xburst_mxu3_asymmetric, true);
		pr_info("XBurst MXU3 absent on CPU%u (Config1 %08x): tasks using it are kept off it\n",
			cpu, read_c0_config1());
	}

	return 0;
}

static int __init xburst_mxu3_init(void)
{
	unsigned int config1;

	/* the save and restore address one 256-bit half at a time */
	BUILD_BUG_ON(sizeof(((struct xburst_mxu3_state *)0)->vpr[0]) != 64);

	if (boot_cpu_type() != CPU_XBURST ||
	    (current_cpu_data.processor_id & PRID_IMP_MASK) !=
	    PRID_IMP_XBURST2_MXU3)
		return 0;

	config1 = read_c0_config1();
	if (!(config1 & MIPS_CONF1_C2)) {
		pr_info("XBurst MXU3 absent (Config1 %08x)\n", config1);
		return 0;
	}

	/* the boot CPU; the others are added as they come online */
	cpumask_set_cpu(smp_processor_id(), &xburst_mxu3_cpus);
	set_except_vector(XBURST_EXCCODE_MFPE, handle_mxu3_fpe);
	cu2_notifier(xburst_mxu3_cu2_call, 0);
	xburst_mxu3_present = true;
	pr_info("XBurst MXU3 enabled (Config1 %08x)\n", config1);

	return 0;
}
early_initcall(xburst_mxu3_init);

static int __init xburst_mxu3_hotplug_init(void)
{
	if (!xburst_mxu3_present)
		return 0;

	return cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "mips/ingenic-mxu3:online",
				 xburst_mxu3_cpu_online, NULL);
}
late_initcall(xburst_mxu3_hotplug_init);
