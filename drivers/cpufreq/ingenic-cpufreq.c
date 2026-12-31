// SPDX-License-Identifier: GPL-2.0
/*
 * CPU frequency driver for Ingenic SoCs whose CPU may change its PLL
 *
 * Speed grades of a SoC differ in the CPU rate the boot loader runs them at.
 * Operating points above it, and those the clock cannot give exactly, are
 * disabled.
 *
 * cpufreq-dt does not do here. The clock framework ignores a PLL that does not
 * lock, so the rate has to be read back. While another clock holds the CPU PLL,
 * only the divider works and another operating point has to be picked:
 * cpufreq-dt would record the requested rate while the clock rounds down to a
 * divider step.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/math.h>
#include <linux/of.h>
#include <linux/pm_opp.h>

static struct clk *cpu_clk;
static struct cpufreq_frequency_table *freq_table;
static unsigned int transition_latency;

/* a divider rarely gives a whole number of kHz */
static unsigned int ingenic_cpufreq_khz(unsigned long rate)
{
	return DIV_ROUND_CLOSEST(rate, 1000);
}

static unsigned int ingenic_cpufreq_get(unsigned int cpu)
{
	return ingenic_cpufreq_khz(clk_get_rate(cpu_clk));
}

/*
 * The transition is announced here, not by the core, so that it can end at the
 * rate the clock really has. loops_per_jiffy is raised before the clock is and
 * lowered after it, so it is never too short.
 */
static int ingenic_cpufreq_set(struct cpufreq_policy *policy, unsigned int freq)
{
	struct cpufreq_freqs freqs = { .old = policy->cur, .new = freq };
	unsigned int real;
	int ret;

	cpufreq_freq_transition_begin(policy, &freqs);
	ret = clk_set_rate(cpu_clk, freq * 1000UL);
	real = ingenic_cpufreq_get(policy->cpu);

	if (real != freq && freq > freqs.old) {
		/*
		 * loops_per_jiffy was raised for @freq: the core's failure
		 * path goes back to the old rate and lowers it.
		 */
		cpufreq_freq_transition_end(policy, &freqs, 1);

		if (real != policy->cur) {
			freqs.old = policy->cur;
			freqs.new = real;
			cpufreq_freq_transition_begin(policy, &freqs);
			cpufreq_freq_transition_end(policy, &freqs, 0);
		}
	} else {
		/*
		 * Not the failure path for a step down: it would lower
		 * loops_per_jiffy while the CPU keeps the higher rate.
		 */
		freqs.new = real;
		cpufreq_freq_transition_end(policy, &freqs, 0);
	}

	if (!ret && real != freq)
		ret = -EIO;

	return ret;
}

static int ingenic_cpufreq_target_index(struct cpufreq_policy *policy,
					unsigned int index)
{
	struct cpufreq_frequency_table *pos = &policy->freq_table[index];
	int ret = 0;

	/*
	 * While another clock holds the CPU PLL only the divider works: take
	 * the next point up that the clock can give now.
	 */
	for (; pos->frequency != CPUFREQ_TABLE_END; pos++) {
		long rate = clk_round_rate(cpu_clk, pos->frequency * 1000UL);

		if (rate < 0 || ingenic_cpufreq_khz(rate) != pos->frequency)
			continue;

		if (pos->frequency == policy->cur)
			return 0;

		ret = ingenic_cpufreq_set(policy, pos->frequency);
		if (ret != -EBUSY)
			break;
	}

	return ret;
}

static int ingenic_cpufreq_policy_init(struct cpufreq_policy *policy)
{
	cpufreq_generic_init(policy, freq_table, transition_latency);
	policy->clk = cpu_clk;
	policy->dvfs_possible_from_any_cpu = true;

	return 0;
}

static struct cpufreq_driver ingenic_cpufreq_driver = {
	.name = "ingenic",
	.flags = CPUFREQ_ASYNC_NOTIFICATION | CPUFREQ_NEED_INITIAL_FREQ_CHECK |
		 CPUFREQ_IS_COOLING_DEV,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = ingenic_cpufreq_target_index,
	.get = ingenic_cpufreq_get,
	.init = ingenic_cpufreq_policy_init,
	.register_em = cpufreq_register_em_with_opp,
};

/* each of these also needs an entry in the cpufreq-dt-platdev blocklist */
static const struct of_device_id ingenic_cpufreq_machines[] __initconst = {
	{ .compatible = "ingenic,a1" },
	{ .compatible = "ingenic,t10" },
	{ .compatible = "ingenic,t20" },
	{ .compatible = "ingenic,t21" },
	{ .compatible = "ingenic,t23" },
	{ .compatible = "ingenic,t30" },
	{ .compatible = "ingenic,t31" },
	{ .compatible = "ingenic,t32" },
	{ .compatible = "ingenic,t33" },
	{ .compatible = "ingenic,t40" },
	{ .compatible = "ingenic,t41" },
	{ }
};

static int __init ingenic_cpufreq_init(void)
{
	unsigned long boot_rate, freq = 0;
	struct dev_pm_opp *opp;
	struct device *cpu_dev;
	int ret;

	if (!of_machine_device_match(ingenic_cpufreq_machines))
		return -ENODEV;

	cpu_dev = get_cpu_device(0);
	if (!cpu_dev)
		return -ENODEV;

	cpu_clk = clk_get(cpu_dev, NULL);
	if (IS_ERR(cpu_clk))
		return PTR_ERR(cpu_clk);

	/* nothing has changed the rate yet */
	boot_rate = clk_get_rate(cpu_clk);

	ret = dev_pm_opp_of_add_table(cpu_dev);
	if (ret)
		goto put_clk;

	for (;; freq++) {
		opp = dev_pm_opp_find_freq_ceil(cpu_dev, &freq);
		if (IS_ERR(opp))
			break;
		dev_pm_opp_put(opp);

		if (freq > boot_rate ||
		    ingenic_cpufreq_khz(clk_round_rate(cpu_clk, freq)) !=
		    ingenic_cpufreq_khz(freq))
			dev_pm_opp_disable(cpu_dev, freq);
	}

	transition_latency = dev_pm_opp_get_max_transition_latency(cpu_dev);

	ret = dev_pm_opp_init_cpufreq_table(cpu_dev, &freq_table);
	if (ret)
		goto remove_opps;

	ret = cpufreq_register_driver(&ingenic_cpufreq_driver);
	if (!ret)
		return 0;

	dev_pm_opp_free_cpufreq_table(cpu_dev, &freq_table);
remove_opps:
	dev_pm_opp_of_remove_table(cpu_dev);
put_clk:
	clk_put(cpu_clk);

	return ret;
}
device_initcall(ingenic_cpufreq_init);
