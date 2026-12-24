// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Amlogic CPUFreq driver for Amlogic SoCs.
 *
 * This driver provides SoC-specific CPUFreq support for Amlogic platforms.
 * It identifies CPU clusters, configures their OPP tables using speed-bin
 * information from the secure monitor, and handles CPU/DSU clocks and
 * regulators, including resources shared between clusters.
 *
 * The generic CPUFreq policy and frequency scaling are handled by
 * cpufreq-dt.
 *
 * Copyright (C) 2026 Martin Blumenstingl <martin.blumenstingl@googlemail.com>
 * Copyright (C) 2026 Christian Stefan Kövér-Draxl <ckoever@outlook.de>
 * Copyright (C) 2026 Amlogic, Inc. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/err.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include "cpufreq-dt.h"

#define AMLOGIC_CPUFREQ_MAX_BIN		3
#define AMLOGIC_CPUFREQ_MAX_CLUSTERS	2
#define AMLOGIC_CPUFREQ_MAX_SUPPLIES	4

#define AMLOGIC_CPUFREQ_CPU_CLK		0
#define AMLOGIC_CPUFREQ_DSU_CLK		1

static struct platform_device *amlogic_cpufreq_pdev;

struct amlogic_cpufreq_soc_data {
	u8 num_clusters;
	/* Cluster ID indexed by Linux logical CPU ID. */
	u8 cluster_ids[NR_CPUS];
	bool has_dsu;
	bool supported_hw;
	bool shared_dsu;
	const char * const *clk_names;
	const char * const *regulator_names[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
	const char * const (*shared_regulators)[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
	unsigned int num_shared_regulators;
};

/*
 * The OPP clock callback receives the CPU device, but the public OPP API
 * doesn't provide a platform-specific callback data pointer. Keep the clock
 * handles and SoC data in a per-cluster context and temporarily associate that
 * context with each CPU device.
 */
struct amlogic_cpufreq_cluster {
	const struct amlogic_cpufreq_soc_data *soc_data;
	struct clk *cpu_clk;
	struct clk *dsu_clk;
};

struct amlogic_cpufreq {
	struct platform_device *cpufreq_dt;
	const struct amlogic_cpufreq_soc_data *soc_data;
	struct amlogic_cpufreq_cluster clusters[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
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

/*
 * Set the voltage of each supply according to the target OPP.
 *
 * CPU and SRAM may have different voltage requirements at the same operating
 * frequency. Keep the per-supply requests instead of relying solely on the
 * regulator coupling mechanism to determine their targets.
 */
static int amlogic_cpufreq_config_regulators(struct device *dev,
					     struct dev_pm_opp *old_opp,
					     struct dev_pm_opp *new_opp,
					     struct regulator **regulators,
					     unsigned int count)
{
	struct dev_pm_opp_supply supplies[AMLOGIC_CPUFREQ_MAX_SUPPLIES];
	int i, ret;

	if (count > ARRAY_SIZE(supplies))
		return -E2BIG;

	ret = dev_pm_opp_get_supplies(new_opp, supplies);
	if (ret)
		return ret;

	for (i = 0; i < count; i++) {
		ret = regulator_set_voltage(regulators[i], supplies[i].u_volt,
					    INT_MAX);
		if (ret) {
			dev_err(dev,
				"failed to set regulator %u voltage to %lu uV: %d\n",
				i, supplies[i].u_volt, ret);
			return ret;
		}
	}

	return 0;
}

static int amlogic_cpufreq_config_clks(struct device *dev,
				       struct opp_table *opp_table,
				       struct dev_pm_opp *opp, void *data,
				       bool scaling_down)
{
	struct amlogic_cpufreq_cluster *cluster = dev_get_drvdata(dev);
	unsigned long cpu_rate, dsu_rate;
	int ret;

	if (!cluster || !cluster->cpu_clk)
		return -EINVAL;

	cpu_rate = dev_pm_opp_get_freq_indexed(opp, AMLOGIC_CPUFREQ_CPU_CLK);
	if (!cpu_rate)
		return -EINVAL;

	if (!cluster->soc_data->has_dsu)
		return clk_set_rate(cluster->cpu_clk, cpu_rate);

	if (!cluster->dsu_clk)
		return -EINVAL;

	dsu_rate = dev_pm_opp_get_freq_indexed(opp, AMLOGIC_CPUFREQ_DSU_CLK);
	if (!dsu_rate)
		return -EINVAL;

	if (cluster->soc_data->shared_dsu) {
		/*
		 * Increase the DSU clock before the CPU clock when scaling up,
		 * and decrease the CPU clock before the DSU clock when scaling
		 * down.
		 *
		 * Each cluster's OPP table maintains a minimum-rate constraint
		 * on the shared DSU clock. The clock framework keeps the DSU
		 * clock at or above the maximum requirement of all active
		 * clusters.
		 */
		if (!scaling_down) {
			ret = clk_set_min_rate(cluster->dsu_clk, dsu_rate);
			if (ret)
				return ret;

			ret = clk_set_rate(cluster->dsu_clk, dsu_rate);
			if (ret)
				return ret;

			return clk_set_rate(cluster->cpu_clk, cpu_rate);
		}

		ret = clk_set_rate(cluster->cpu_clk, cpu_rate);
		if (ret)
			return ret;

		ret = clk_set_min_rate(cluster->dsu_clk, dsu_rate);
		if (ret)
			return ret;

		return clk_set_rate(cluster->dsu_clk, dsu_rate);
	}

	if (!scaling_down) {
		ret = clk_set_rate(cluster->dsu_clk, dsu_rate);
		if (ret)
			return ret;

		return clk_set_rate(cluster->cpu_clk, cpu_rate);
	}

	ret = clk_set_rate(cluster->cpu_clk, cpu_rate);
	if (ret)
		return ret;

	return clk_set_rate(cluster->dsu_clk, dsu_rate);
}

/*
 * Establish temporary voltage constraints for shared regulators.
 *
 * This function must not access OPP tables. It reads the current voltage
 * from each active cluster's regulator handle and applies the maximum
 * current voltage to all handles belonging to the same shared rail.
 *
 * The handles are kept until the initial OPP requests have been established.
 */
static int amlogic_cpufreq_init_shared_regulators(
		struct amlogic_cpufreq *priv,
		struct device **cpu_devs,
		struct regulator *shared_regs[AMLOGIC_CPUFREQ_MAX_SUPPLIES]
					     [AMLOGIC_CPUFREQ_MAX_CLUSTERS])
{
	const struct amlogic_cpufreq_soc_data *soc = priv->soc_data;
	unsigned int i, cluster, members;
	unsigned int max_uv;
	int uv, ret;

	for (i = 0; i < soc->num_shared_regulators; i++) {
		members = 0;
		max_uv = 0;

		for (cluster = 0; cluster < soc->num_clusters; cluster++) {
			const char *name = soc->shared_regulators[i][cluster];
			struct device *cpu_dev = cpu_devs[cluster];
			struct regulator *reg;

			if (!name || !cpu_dev)
				continue;

			reg = regulator_get(cpu_dev, name);
			if (IS_ERR(reg)) {
				ret = PTR_ERR(reg);
				goto err;
			}

			shared_regs[i][cluster] = reg;

			uv = regulator_get_voltage(reg);
			if (uv <= 0) {
				ret = uv ? uv : -EINVAL;
				goto err;
			}

			max_uv = max(max_uv, (unsigned int)uv);
			members++;
		}

		/* No cross-cluster constraint is needed for one consumer. */
		if (members < 2)
			continue;

		for (cluster = 0; cluster < soc->num_clusters; cluster++) {
			struct regulator *reg = shared_regs[i][cluster];

			if (!reg)
				continue;

			ret = regulator_set_voltage(reg, max_uv, INT_MAX);
			if (ret)
				goto err;
		}
	}

	return 0;

err:
	for (i = 0; i < soc->num_shared_regulators; i++) {
		for (cluster = 0; cluster < soc->num_clusters; cluster++) {
			if (shared_regs[i][cluster]) {
				regulator_put(shared_regs[i][cluster]);
				shared_regs[i][cluster] = NULL;
			}
		}
	}

	return ret;
}

static void amlogic_cpufreq_put_shared_regulators(
		struct amlogic_cpufreq *priv,
		struct regulator *shared_regs[AMLOGIC_CPUFREQ_MAX_SUPPLIES]
					     [AMLOGIC_CPUFREQ_MAX_CLUSTERS])
{
	unsigned int i, cluster;

	for (i = 0; i < priv->soc_data->num_shared_regulators; i++) {
		for (cluster = 0; cluster < priv->soc_data->num_clusters;
		     cluster++) {
			if (shared_regs[i][cluster]) {
				regulator_put(shared_regs[i][cluster]);
				shared_regs[i][cluster] = NULL;
			}
		}
	}
}

/*
 * Hold the shared DSU clock at its current hardware rate before cpufreq-dt
 * initializes the OPP tables.
 *
 * This prevents the first cluster's initial OPP setup from lowering the
 * shared DSU clock before the other cluster has established its constraint.
 */
static int amlogic_cpufreq_init_shared_dsu(struct amlogic_cpufreq *priv,
					   struct device **cpu_devs)
{
	unsigned long dsu_rate = 0;
	unsigned int i;
	int ret;

	if (!priv->soc_data->shared_dsu)
		return 0;

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		struct amlogic_cpufreq_cluster *cluster = &priv->clusters[i];

		if (!cpu_devs[i])
			continue;

		if (!cluster->dsu_clk)
			return -EINVAL;

		dsu_rate = clk_get_rate(cluster->dsu_clk);
		if (dsu_rate)
			break;
	}

	if (!dsu_rate)
		return -EINVAL;

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		struct amlogic_cpufreq_cluster *cluster = &priv->clusters[i];

		if (!cpu_devs[i])
			continue;

		ret = clk_set_min_rate(cluster->dsu_clk, dsu_rate);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Initialize shared-resource protection before cpufreq-dt registration.
 *
 * No OPP API may be used here because the OPP tables have not yet been
 * initialized by cpufreq-dt.
 */
static int amlogic_cpufreq_hold_shared_resources(
		struct amlogic_cpufreq *priv,
		struct device **cpu_devs,
		struct regulator *shared_regs[AMLOGIC_CPUFREQ_MAX_SUPPLIES]
					     [AMLOGIC_CPUFREQ_MAX_CLUSTERS])
{
	int ret;

	ret = amlogic_cpufreq_init_shared_dsu(priv, cpu_devs);
	if (ret)
		return ret;

	return amlogic_cpufreq_init_shared_regulators(priv, cpu_devs,
						      shared_regs);
}

/*
 * Synchronize each active cluster to its current boot OPP.
 *
 * This function is called only after cpufreq_dt_pdev_register(), when the
 * OPP tables are available.
 *
 * All boot OPPs are looked up before applying any of them. This ensures
 * that a lookup failure does not leave only part of the clusters initialized.
 */
static int amlogic_cpufreq_init_boot_opps(struct amlogic_cpufreq *priv,
					  struct device **cpu_devs)
{
	struct dev_pm_opp *boot_opps[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {};
	unsigned int i;
	int ret = 0;

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		struct amlogic_cpufreq_cluster *cluster = &priv->clusters[i];
		struct device *cpu_dev = cpu_devs[i];
		unsigned long cpu_rate;

		if (!cpu_dev)
			continue;

		if (!cluster->cpu_clk) {
			ret = -EINVAL;
			goto out;
		}

		cpu_rate = clk_get_rate(cluster->cpu_clk);
		if (!cpu_rate) {
			ret = dev_err_probe(cpu_dev, -EINVAL,
					    "CPU clock has zero rate\n");
			goto out;
		}

		boot_opps[i] = dev_pm_opp_find_freq_ceil_indexed(
						cpu_dev, &cpu_rate,
						AMLOGIC_CPUFREQ_CPU_CLK);
		if (IS_ERR(boot_opps[i])) {
			ret = dev_err_probe(cpu_dev, PTR_ERR(boot_opps[i]),
					    "failed to find boot OPP\n");
			boot_opps[i] = NULL;
			goto out;
		}
	}

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		if (!cpu_devs[i])
			continue;

		ret = dev_pm_opp_set_opp(cpu_devs[i], boot_opps[i]);
		if (ret) {
			dev_err_probe(cpu_devs[i], ret,
				      "failed to initialize cluster%u OPP\n", i);
			goto out;
		}
	}

out:
	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		if (boot_opps[i])
			dev_pm_opp_put(boot_opps[i]);
	}

	return ret;
}

static int amlogic_cpufreq_init_cluster_clks(struct amlogic_cpufreq *priv,
					     unsigned int cluster_id,
					     struct device *cpu_dev)
{
	struct amlogic_cpufreq_cluster *cluster =
		&priv->clusters[cluster_id];
	const char * const *clk_names = priv->soc_data->clk_names;
	int ret;

	cluster->soc_data = priv->soc_data;

	if (!clk_names)
		return 0;

	cluster->cpu_clk = clk_get(cpu_dev, clk_names[AMLOGIC_CPUFREQ_CPU_CLK]);
	if (IS_ERR(cluster->cpu_clk)) {
		ret = PTR_ERR(cluster->cpu_clk);
		cluster->cpu_clk = NULL;
		return ret;
	}

	if (priv->soc_data->has_dsu) {
		cluster->dsu_clk = clk_get(cpu_dev,
					   clk_names[AMLOGIC_CPUFREQ_DSU_CLK]);
		if (IS_ERR(cluster->dsu_clk)) {
			ret = PTR_ERR(cluster->dsu_clk);
			cluster->dsu_clk = NULL;
			clk_put(cluster->cpu_clk);
			cluster->cpu_clk = NULL;
			return ret;
		}
	}

	return 0;
}

static void amlogic_cpufreq_put_clks(struct amlogic_cpufreq *priv)
{
	unsigned int i;

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		if (priv->clusters[i].dsu_clk) {
			clk_put(priv->clusters[i].dsu_clk);
			priv->clusters[i].dsu_clk = NULL;
		}

		if (priv->clusters[i].cpu_clk) {
			clk_put(priv->clusters[i].cpu_clk);
			priv->clusters[i].cpu_clk = NULL;
		}
	}
}

static void amlogic_cpufreq_clear_config(struct amlogic_cpufreq *priv)
{
	unsigned int cpu;

	for_each_cpu(cpu, &priv->configured_cpus) {
		struct device *cpu_dev = get_cpu_device(cpu);

		dev_pm_opp_clear_config(priv->opp_tokens[cpu]);
		if (cpu_dev)
			dev_set_drvdata(cpu_dev, NULL);
	}

	cpumask_clear(&priv->configured_cpus);
	amlogic_cpufreq_put_clks(priv);
}

static int amlogic_cpufreq_probe(struct platform_device *pdev)
{
	struct regulator *shared_regs[AMLOGIC_CPUFREQ_MAX_SUPPLIES]
				     [AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {};
	struct device *cpu_devs[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {};
	int speed_bins[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = { -1, -1 };
	struct dev_pm_opp_config config = {};
	struct device *dev = &pdev->dev;
	struct amlogic_cpufreq *priv;
	unsigned int supported_hw;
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

	if (priv->soc_data->clk_names) {
		config.clk_names = priv->soc_data->clk_names;
		config.config_clks = amlogic_cpufreq_config_clks;
	}

	if (priv->soc_data->regulator_names[0])
		config.config_regulators = amlogic_cpufreq_config_regulators;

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

		/*
		 * Initialize the cluster context and clock handles only once,
		 * using the first present CPU device in this cluster.
		 */
		if (!cpu_devs[cluster_id]) {
			ret = amlogic_cpufreq_init_cluster_clks(priv, cluster_id,
								cpu_dev);
			if (ret) {
				ret = dev_err_probe(dev, ret,
						    "failed to initialize cluster%u clocks\n",
						    cluster_id);
				goto clear_config;
			}

			cpu_devs[cluster_id] = cpu_dev;
		}

		snprintf(name, sizeof(name), "speed%d", speed_bins[cluster_id]);
		config.prop_name = name;

		config.regulator_names =
			priv->soc_data->regulator_names[cluster_id];

		if (priv->soc_data->supported_hw) {
			supported_hw = BIT(speed_bins[cluster_id]);
			config.supported_hw = &supported_hw;
			config.supported_hw_count = 1;
		}

		ret = dev_pm_opp_set_config(cpu_dev, &config);
		if (ret < 0)
			goto clear_config;

		dev_set_drvdata(cpu_dev, &priv->clusters[cluster_id]);

		priv->opp_tokens[cpu] = ret;
		cpumask_set_cpu(cpu, &priv->configured_cpus);
	}

	/*
	 * Stage 1: hold shared resources using only their current hardware
	 * state. OPP tables are not available yet.
	 */
	ret = amlogic_cpufreq_hold_shared_resources(priv, cpu_devs,
						    shared_regs);
	if (ret)
		goto clear_shared_resources;

	/*
	 * Stage 2: register cpufreq-dt. Its probe initializes the OPP tables.
	 */
	priv->cpufreq_dt = cpufreq_dt_pdev_register(dev);
	if (IS_ERR(priv->cpufreq_dt)) {
		ret = PTR_ERR(priv->cpufreq_dt);
		priv->cpufreq_dt = NULL;
		goto clear_shared_resources;
	}

	/*
	 * Stage 3: establish each cluster's initial OPP request. The temporary
	 * shared regulator handles remain held throughout this operation.
	 */
	ret = amlogic_cpufreq_init_boot_opps(priv, cpu_devs);
	if (ret) {
		platform_device_unregister(priv->cpufreq_dt);
		priv->cpufreq_dt = NULL;
		goto clear_shared_resources;
	}

	/*
	 * All active clusters now have their initial OPP requests. Release
	 * the temporary regulator handles; OPP configuration owns the
	 * persistent regulator requests from this point onward.
	 */
	amlogic_cpufreq_put_shared_regulators(priv, shared_regs);

	platform_set_drvdata(pdev, priv);

	return 0;

clear_shared_resources:
	amlogic_cpufreq_put_shared_regulators(priv, shared_regs);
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

/*
 * A5, S7 and S7D: 4x Cortex-A55, single cluster with separate CPU and DSU
 * clocks sharing one regulator.
 */
static const char * const amlogic_a5_clk_names[] = {
	"cpu", "dsu", NULL
};

static const struct amlogic_cpufreq_soc_data amlogic_a5_data = {
	.num_clusters = 1,
	.cluster_ids = { 0, 0, 0, 0 },
	.has_dsu = true,
	.clk_names = amlogic_a5_clk_names,
};

/*
 * On A9, cluster0 CPUs and the shared DSU use the same regulator rails. The
 * corresponding CPU/DSU SRAM supplies share another regulator rail.
 *
 * The shared rails are also used by cluster1's DSU supply requests. Regulator
 * constraints from both clusters are aggregated, with the highest voltage
 * requirement determining the rail voltage.
 */
static const char * const amlogic_a9_cluster0_regulator_names[] = {
	"cpu", "cpu-sram", NULL
};

static const char * const amlogic_a9_cluster1_regulator_names[] = {
	"cpu", "cpu-sram", "dsu", "dsu-sram", NULL
};

/*
 * A9: 6x Cortex-A55 + 2x Cortex-A78.
 *
 * Two CPU clusters share one DSU clock. Cluster0 CPUs and the DSU share the
 * same CPU/DSU and SRAM regulator rails, while cluster1 CPUs have independent
 * supplies. Cluster1's DSU supply requests share the rails used by cluster0
 * CPUs.
 */
static const char * const
amlogic_a9_shared_regs[][AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {
	{
		[0] = "cpu",
		[1] = "dsu",
	},
	{
		[0] = "cpu-sram",
		[1] = "dsu-sram",
	},
};

static const struct amlogic_cpufreq_soc_data amlogic_a9_data = {
	.num_clusters = 2,
	.cluster_ids = {
		0, 0, 0, 0, 0, 0,	/* cluster0 */
		1, 1			/* cluster1 */
	},
	.has_dsu = true,
	.shared_dsu = true,
	.clk_names = amlogic_a5_clk_names,
	.regulator_names = {
		[0] = amlogic_a9_cluster0_regulator_names,
		[1] = amlogic_a9_cluster1_regulator_names,
	},
	.shared_regulators = amlogic_a9_shared_regs,
	.num_shared_regulators = ARRAY_SIZE(amlogic_a9_shared_regs),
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
 * S6: 4x Cortex-A510, single cluster with separate CPU and DSU clocks sharing
 * one regulator.
 */
static const struct amlogic_cpufreq_soc_data amlogic_s6_data = {
	.num_clusters = 1,
	.cluster_ids = { 0, 0, 0, 0 },
	.has_dsu = true,
	.supported_hw = true,
	.clk_names = amlogic_a5_clk_names,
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
	{ .compatible = "amlogic,a5", .data = &amlogic_a5_data },
	{ .compatible = "amlogic,a9", .data = &amlogic_a9_data },
	{ .compatible = "amlogic,c3", .data = &amlogic_c3_data },
	{ .compatible = "amlogic,s4", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,s6", .data = &amlogic_s6_data },
	{ .compatible = "amlogic,s7", .data = &amlogic_a5_data },
	{ .compatible = "amlogic,s7d", .data = &amlogic_a5_data },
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
