// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Amlogic CPUFreq driver for Amlogic SoCs.
 *
 * This driver provides SoC-specific CPUFreq support for Amlogic platforms.
 * It identifies CPU clusters, configures their OPP tables using speed-bin
 * information from the secure monitor.
 *
 * The generic CPUFreq policy and frequency scaling are handled by
 * cpufreq-dt.
 *
 * Copyright (C) 2026 Martin Blumenstingl <martin.blumenstingl@googlemail.com>
 * Copyright (C) 2026 Christian Stefan Kövér-Draxl <ckoever@outlook.de>
 * Copyright (C) 2026 Amlogic, Inc. All rights reserved.
 */

#include <linux/cpu.h>
#include <linux/err.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/string.h>

#include "cpufreq-dt.h"

#define AMLOGIC_CPUFREQ_MAX_BIN		3
#define AMLOGIC_CPUFREQ_MAX_CLUSTERS	2

static struct platform_device *amlogic_cpufreq_pdev;

struct amlogic_cpufreq_soc_data {
	u8 num_clusters;
	/* Cluster ID indexed by Linux logical CPU ID. */
	u8 cluster_ids[NR_CPUS];
};

struct amlogic_cpufreq {
	struct platform_device *cpufreq_dt;
	const struct amlogic_cpufreq_soc_data *soc_data;
	cpumask_t configured_cpus;
	int opp_tokens[NR_CPUS];
};

static int
amlogic_cpufreq_get_cluster_id(const struct amlogic_cpufreq_soc_data *soc,
			       unsigned int cpu)
{
	unsigned int cluster_id;

	if (cpu >= NR_CPUS || !cpu_possible(cpu))
		return -EINVAL;

	cluster_id = soc->cluster_ids[cpu];
	if (cluster_id >= soc->num_clusters)
		return -EINVAL;

	return cluster_id;
}

static int amlogic_cpufreq_get_speed_bin(struct device *dev,
					 unsigned int cluster)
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

	ret = meson_sm_call(fw, SM_GET_CPU_SPEED_BIN, &bin, cluster, 0, 0, 0, 0);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to read cluster%u speed bin\n",
				     cluster);

	/*
	 * Treat anything outside the known range as bin 0, whose voltages are
	 * the highest and therefore safe on any chip.
	 */
	if (bin < 0 || bin > AMLOGIC_CPUFREQ_MAX_BIN) {
		dev_warn(dev, "invalid cluster%u speed bin %d, using bin 1\n",
			 cluster, bin);
		bin = 0;
	}

	return bin;
}

static void amlogic_cpufreq_clear_config(struct amlogic_cpufreq *priv)
{
	unsigned int cpu;

	for_each_cpu(cpu, &priv->configured_cpus)
		dev_pm_opp_clear_config(priv->opp_tokens[cpu]);

	cpumask_clear(&priv->configured_cpus);
}

static int amlogic_cpufreq_probe(struct platform_device *pdev)
{
	int speed_bins[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = { -1, -1 };
	struct dev_pm_opp_config config = {};
	struct device *dev = &pdev->dev;
	struct amlogic_cpufreq *priv;
	int cluster_id, ret;
	unsigned int cpu;
	char name[16];

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->soc_data = dev_get_platdata(dev);
	if (!priv->soc_data)
		return -EINVAL;

	cpumask_clear(&priv->configured_cpus);

	for_each_present_cpu(cpu) {
		struct device *cpu_dev = get_cpu_device(cpu);

		if (!cpu_dev) {
			ret = -ENODEV;
			goto clear_config;
		}

		cluster_id = amlogic_cpufreq_get_cluster_id(priv->soc_data, cpu);
		if (cluster_id < 0 ||
		    cluster_id >= priv->soc_data->num_clusters) {
			dev_err(dev, "invalid cluster %d for CPU%u\n",
				cluster_id, cpu);
			ret = -EINVAL;
			goto clear_config;
		}

		if (speed_bins[cluster_id] < 0) {
			ret = amlogic_cpufreq_get_speed_bin(dev, cluster_id);
			if (ret < 0)
				goto clear_config;

			/*
			 * Map firmware speed speed_bins (0-3) to OPP voltage
			 * properties (speed0-2). Firmware bin 0 and bin 1 both
			 * use the SS voltage property.
			 */
			speed_bins[cluster_id] = ret ? (ret - 1) : 0;
		}

		snprintf(name, sizeof(name), "speed%d", speed_bins[cluster_id]);
		config.prop_name = name;

		ret = dev_pm_opp_set_config(cpu_dev, &config);
		if (ret < 0)
			goto clear_config;

		priv->opp_tokens[cpu] = ret;
		cpumask_set_cpu(cpu, &priv->configured_cpus);
	}

	priv->cpufreq_dt = cpufreq_dt_pdev_register(dev);
	if (IS_ERR(priv->cpufreq_dt)) {
		ret = PTR_ERR(priv->cpufreq_dt);
		priv->cpufreq_dt = NULL;
		goto clear_config;
	}

	platform_set_drvdata(pdev, priv);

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

/* A4: 4x Cortex-A53, single cluster, one CPU clock and regulator. */
static const struct amlogic_cpufreq_soc_data amlogic_a4_data = {
	.num_clusters = 1,
	.cluster_ids = { 0, 0, 0, 0 },
};

/* C3: 2x Cortex-A35, single cluster, one CPU clock and regulator. */
static const struct amlogic_cpufreq_soc_data amlogic_c3_data = {
	.num_clusters = 1,
	.cluster_ids = { 0, 0 },
};

/* S4: 4x Cortex-A35, single cluster, one CPU clock and regulator. */
static const struct amlogic_cpufreq_soc_data amlogic_s4_data = {
	.num_clusters = 1,
	.cluster_ids = { 0, 0, 0, 0 },
};

/*
 * T7: 4x Cortex-A53 + 4x Cortex-A73.
 * Two independent clusters, each with its own CPU clock and regulator.
 */
static const struct amlogic_cpufreq_soc_data amlogic_t7_data = {
	.num_clusters = 2,
	.cluster_ids = {
		0, 0, 0, 0,	/* cluster0 */
		1, 1, 1, 1	/* cluster1 */
	},
};

static const struct of_device_id amlogic_cpufreq_match_list[] = {
	{ .compatible = "amlogic,a4", .data = &amlogic_a4_data },
	{ .compatible = "amlogic,c3", .data = &amlogic_c3_data },
	{ .compatible = "amlogic,s4", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,t7", .data = &amlogic_t7_data },
	{}
};
MODULE_DEVICE_TABLE(of, amlogic_cpufreq_match_list);

/*
 * The secure monitor may not be ready when the driver is registered. Perform
 * the SoC-specific setup in probe, where initialization can be deferred until
 * the secure monitor becomes available. Only register the device on supported
 * SoCs.
 */
static int __init amlogic_cpufreq_init(void)
{
	const struct of_device_id *match;
	const struct amlogic_cpufreq_soc_data *soc_data;
	int ret;

	match = of_match_node(amlogic_cpufreq_match_list, of_root);
	if (!match)
		return -ENODEV;

	soc_data = match->data;

	ret = platform_driver_register(&amlogic_cpufreq_driver);
	if (ret)
		return ret;

	amlogic_cpufreq_pdev = platform_device_register_data(NULL,
			"amlogic-cpufreq", -1, soc_data, sizeof(*soc_data));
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

MODULE_DESCRIPTION("Amlogic CPUFreq driver");
MODULE_LICENSE("GPL");
