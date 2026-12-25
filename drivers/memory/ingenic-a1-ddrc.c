// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 DDR controller: port priorities
 *
 * The controller arbitrates the memory accesses of the SoC's blocks over eight
 * ports. The boot loader leaves them at the priority of reset, which lets a
 * heavy writer starve the display engine's frame reads; this driver sets the
 * priorities that the device tree gives.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define A1_DDRC_PORTS			8
#define A1_DDRC_PORT_WORD(n)		(0x20 + (n) * 4)
#define A1_DDRC_PORT_PRIORITY		GENMASK(3, 0)
/* the words take effect when this goes from 0 to 1 */
#define A1_DDRC_APPLY			0x6c

static int a1_ddrc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 prio[A1_DDRC_PORTS];
	void __iomem *base;
	unsigned int i;
	int ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	if (!of_property_present(dev->of_node, "ingenic,port-priority"))
		return 0;

	ret = of_property_read_u32_array(dev->of_node, "ingenic,port-priority",
					 prio, A1_DDRC_PORTS);
	if (ret)
		return dev_err_probe(dev, ret, "bad port priorities\n");

	writel(0, base + A1_DDRC_APPLY);
	for (i = 0; i < A1_DDRC_PORTS; i++) {
		u32 val;

		if (prio[i] > FIELD_MAX(A1_DDRC_PORT_PRIORITY))
			return dev_err_probe(dev, -EINVAL,
					     "port %u: priority %u too high\n", i, prio[i]);

		val = readl(base + A1_DDRC_PORT_WORD(i));
		val &= ~A1_DDRC_PORT_PRIORITY;
		val |= FIELD_PREP(A1_DDRC_PORT_PRIORITY, prio[i]);
		writel(val, base + A1_DDRC_PORT_WORD(i));
	}
	writel(1, base + A1_DDRC_APPLY);

	return 0;
}

static const struct of_device_id a1_ddrc_of_match[] = {
	{ .compatible = "ingenic,a1-ddrc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a1_ddrc_of_match);

static struct platform_driver a1_ddrc_driver = {
	.probe	= a1_ddrc_probe,
	.driver	= {
		.name		= "ingenic-a1-ddrc",
		.of_match_table	= a1_ddrc_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(a1_ddrc_driver);

MODULE_DESCRIPTION("Ingenic A1 DDR controller port priorities");
MODULE_LICENSE("GPL");
