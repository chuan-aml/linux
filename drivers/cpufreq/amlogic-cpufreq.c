// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic CPUFreq speed-bin driver
 *
 * Amlogic SoCs are binned at manufacturing time and every bin has its own
 * voltage curve for one and the same set of frequencies. The bin is only
 * readable through the secure monitor. This driver asks the firmware which
 * bin the chip is, points the OPP core at the matching
 * "opp-microvolt-speed<bin>" property, and then hands over to cpufreq-dt.
 *
 * Copyright (c) 2026 Christian Stefan Kövér-Draxl <ckoever@outlook.de>
 */

#include <linux/cpu.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>

/* The firmware reports one of four bins, 0 being the one needing most volts */
#define AMLOGIC_CPUFREQ_MAX_BIN		3

static struct platform_device *amlogic_cpufreq_pdev;

struct amlogic_cpufreq {
	struct platform_device *cpufreq_dt;
	unsigned int nr_configured;
	int opp_tokens[];
};

static int amlogic_cpufreq_get_speed_bin(struct device *dev)
{
	struct meson_sm_firmware *fw;
	s32 bin;
	int ret;

	struct device_node *sm_np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "amlogic,meson-gxbb-sm");
	if (!sm_np)
		return dev_err_probe(dev, -ENODEV, "no secure monitor\n");

	fw = meson_sm_get(sm_np);
	if (!fw)
		return -EPROBE_DEFER;

	/* The only argument is the cluster, these SoCs have a single one */
	ret = meson_sm_call(fw, SM_GET_CPU_SPEED_BIN, &bin, 0, 0, 0, 0, 0);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read the speed bin\n");

	/*
	 * Treat anything outside the known range as bin 0, whose voltages are
	 * the highest and therefore safe on any chip.
	 */
	if (bin < 0 || bin > AMLOGIC_CPUFREQ_MAX_BIN) {
		dev_warn(dev, "unknown speed bin %d, assuming 0\n", bin);
		bin = 0;
	}

	return bin;
}

static void amlogic_cpufreq_clear_config(struct amlogic_cpufreq *priv)
{
	unsigned int cpu;

	for (cpu = 0; cpu < priv->nr_configured; cpu++)
		dev_pm_opp_clear_config(priv->opp_tokens[cpu]);
}

static int amlogic_cpufreq_probe(struct platform_device *pdev)
{
	struct dev_pm_opp_config config = {};
	struct device *dev = &pdev->dev;
	struct amlogic_cpufreq *priv;
	char name[16];
	unsigned int cpu;
	int bin, ret;

	bin = amlogic_cpufreq_get_speed_bin(dev);
	if (bin < 0)
		return bin;

	priv = devm_kzalloc(dev, struct_size(priv, opp_tokens, nr_cpu_ids),
			    GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	snprintf(name, sizeof(name), "speed%d", bin);
	config.prop_name = name;

	for_each_present_cpu(cpu) {
		struct device *cpu_dev = get_cpu_device(cpu);

		if (!cpu_dev) {
			ret = -ENODEV;
			goto clear_config;
		}

		ret = dev_pm_opp_set_config(cpu_dev, &config);
		if (ret < 0)
			goto clear_config;

		priv->opp_tokens[cpu] = ret;
		priv->nr_configured = cpu + 1;
	}

	priv->cpufreq_dt = platform_device_register_simple("cpufreq-dt", -1,
							   NULL, 0);
	if (IS_ERR(priv->cpufreq_dt)) {
		ret = PTR_ERR(priv->cpufreq_dt);
		goto clear_config;
	}

	platform_set_drvdata(pdev, priv);
	dev_info(dev, "using the voltages of speed bin %d\n", bin);

	return 0;

clear_config:
	amlogic_cpufreq_clear_config(priv);

	return ret;
}

static void amlogic_cpufreq_remove(struct platform_device *pdev)
{
	struct amlogic_cpufreq *priv = platform_get_drvdata(pdev);

	platform_device_unregister(priv->cpufreq_dt);
	amlogic_cpufreq_clear_config(priv);
}

static struct platform_driver amlogic_cpufreq_driver = {
	.probe = amlogic_cpufreq_probe,
	.remove = amlogic_cpufreq_remove,
	.driver = {
		.name = "amlogic-cpufreq",
	},
};

static const struct of_device_id amlogic_cpufreq_match_list[] = {
	{ .compatible = "amlogic,s4" },
	{}
};
MODULE_DEVICE_TABLE(of, amlogic_cpufreq_match_list);

/*
 * The secure monitor may not have probed yet, so all the real work happens
 * in probe, which can be deferred. Init only registers the driver and its
 * device, on the SoCs the driver knows about.
 */
static int __init amlogic_cpufreq_init(void)
{
	int ret;

	if (!of_machine_device_match(amlogic_cpufreq_match_list))
		return -ENODEV;

	ret = platform_driver_register(&amlogic_cpufreq_driver);
	if (ret)
		return ret;

	amlogic_cpufreq_pdev = platform_device_register_simple("amlogic-cpufreq",
							       -1, NULL, 0);
	ret = PTR_ERR_OR_ZERO(amlogic_cpufreq_pdev);
	if (ret)
		platform_driver_unregister(&amlogic_cpufreq_driver);

	return ret;
}
module_init(amlogic_cpufreq_init);

static void __exit amlogic_cpufreq_exit(void)
{
	platform_device_unregister(amlogic_cpufreq_pdev);
	platform_driver_unregister(&amlogic_cpufreq_driver);
}
module_exit(amlogic_cpufreq_exit);

MODULE_DESCRIPTION("Amlogic CPUFreq speed-bin driver");
MODULE_LICENSE("GPL");
