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

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/err.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/topology.h>

/* The firmware reports one of four bins, 0 being the one needing most volts */
#define AMLOGIC_CPUFREQ_MAX_BIN		3
#define AMLOGIC_CPUFREQ_MAX_CLUSTERS	2
#define AMLOGIC_CPUFREQ_MAX_SUPPLIES	4
#define AMLOGIC_CPUFREQ_CPU_CLK		0
#define AMLOGIC_CPUFREQ_DSU_CLK		1

/* Limit each voltage request change; the regulator handles settling time. */
#define AMLOGIC_CPUFREQ_VOLTAGE_STEP_UV	30000

struct amlogic_cpufreq_soc_data {
	unsigned int num_clusters;
	bool has_dsu;
	bool shared_dsu;
	const char * const *clk_names;
	const char * const *regulator_names[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
	const char * const (*shared_regulators)[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
	unsigned int num_shared_regulators;
};

struct amlogic_cpufreq_supply_pair {
	unsigned int primary;
	unsigned int secondary;
};

struct amlogic_cpufreq_cluster {
	const struct amlogic_cpufreq_soc_data *soc_data;
	struct amlogic_cpufreq_supply_pair
			pairs[AMLOGIC_CPUFREQ_MAX_SUPPLIES / 2];
	unsigned int num_pairs;
	struct clk *cpu_clk;
	struct clk *dsu_clk;
};

struct amlogic_cpufreq {
	struct platform_device *cpufreq_dt;
	const struct amlogic_cpufreq_soc_data *soc_data;
	struct amlogic_cpufreq_cluster cluster[AMLOGIC_CPUFREQ_MAX_CLUSTERS];
	cpumask_t configured_cpus;
	int opp_tokens[NR_CPUS];
};

static const struct amlogic_cpufreq_soc_data amlogic_s4_data = {
	.num_clusters = 1,
};

static const struct amlogic_cpufreq_soc_data amlogic_t7_data = {
	.num_clusters = 2,
};

static const char * const amlogic_s7_clk_names[] = {
	"cpu", "dsu", NULL
};

static const struct amlogic_cpufreq_soc_data amlogic_s7_data = {
	.num_clusters = 1,
	.has_dsu = true,
	.clk_names = amlogic_s7_clk_names,
};

static const char * const amlogic_a9_clk_names[] = {
	"cpu", "dsu", NULL
};

static const char * const amlogic_a9_cluster0_regulator_names[] = {
	"cpu", "cpu-sram", NULL
};

static const char * const amlogic_a9_cluster1_regulator_names[] = {
	"cpu", "cpu-sram", "dsu", "dsu-sram", NULL
};

/* Cluster0 CPU and cluster1 DSU supplies are connected to the same rail. */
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
	.has_dsu = true,
	.shared_dsu = true,
	.clk_names = amlogic_a9_clk_names,
	.regulator_names = {
		[0] = amlogic_a9_cluster0_regulator_names,
		[1] = amlogic_a9_cluster1_regulator_names,
	},
	.shared_regulators = amlogic_a9_shared_regs,
	.num_shared_regulators = ARRAY_SIZE(amlogic_a9_shared_regs),
};

static int amlogic_cpufreq_find_supply(const char * const *names,
				       const char *name)
{
	unsigned int supply;

	for (supply = 0; names[supply]; supply++) {
		if (supply >= AMLOGIC_CPUFREQ_MAX_SUPPLIES)
			return -E2BIG;
		if (!strcmp(names[supply], name))
			return supply;
	}

	return -EINVAL;
}

/*
 * Resolve each cluster's supply list into (primary, secondary) pair
 * descriptors: the core-class supply is listed right before the SRAM
 * supply it must be sequenced with, so list position alone defines the
 * pairs the callbacks have to sequence. The shared_regulators rows pin
 * which supplies sit on shared rails; they are validated against the very
 * same lists, so every index the callbacks work on is established here,
 * once, instead of being passed around as loose numbers. Runs after
 * amlogic_cpufreq_validate_soc_data(), so the lists are well-formed.
 */
static void amlogic_cpufreq_parse_supply_pairs(struct amlogic_cpufreq *priv)
{
	const struct amlogic_cpufreq_soc_data *soc = priv->soc_data;
	unsigned int cluster, i, supply;

	for (cluster = 0; cluster < soc->num_clusters; cluster++) {
		const char * const *names = soc->regulator_names[cluster];
		struct amlogic_cpufreq_cluster *c = &priv->cluster[cluster];

		if (!names)
			continue;

		for (i = 0, supply = 0; names[supply]; supply += 2, i++) {
			if (supply + 1 >= AMLOGIC_CPUFREQ_MAX_SUPPLIES)
				break;

			c->pairs[i].primary = supply;
			c->pairs[i].secondary = supply + 1;
		}

		c->num_pairs = i;
	}
}

static struct platform_device *amlogic_cpufreq_pdev;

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
				     "failed to read cluster%u speed bin\n", cluster);

	if (bin < 0 || bin > AMLOGIC_CPUFREQ_MAX_BIN) {
		dev_warn(dev, "invalid cluster%u speed bin %d, using bin 0\n",
			 cluster, bin);
		bin = 0;
	}

	return bin;
}

static int amlogic_cpufreq_step_supply(struct regulator *reg,
				       unsigned int *current_uv,
				       unsigned int target)
{
	unsigned int next;
	int ret;

	if (*current_uv == target)
		return 0;

	if (*current_uv < target)
		next = min(target, *current_uv + AMLOGIC_CPUFREQ_VOLTAGE_STEP_UV);
	else
		next = max(target, *current_uv - AMLOGIC_CPUFREQ_VOLTAGE_STEP_UV);

	ret = regulator_set_voltage(reg, next, INT_MAX);
	if (!ret)
		*current_uv = next;

	return ret;
}

/*
 * Sequence the supplies which share one physical rail: raise the secondary
 * (typically SRAM) rail before the primary (typically core) rail and lower
 * the primary rail first. The descriptor was resolved at probe time from
 * the SoC data, so the callback works on struct
 * amlogic_cpufreq_supply_pair instead of loose indexes whose meaning would
 * depend on the caller.
 */
static int amlogic_cpufreq_track_pair(
		const struct amlogic_cpufreq_supply_pair *pair,
		struct regulator **regulators,
		unsigned int *current_uv,
		const unsigned int *target)
{
	unsigned int primary = pair->primary;
	unsigned int secondary = pair->secondary;
	int ret;

	/* Raise the secondary rail before the primary rail. */
	if (target[primary] >= current_uv[primary]) {
		ret = amlogic_cpufreq_step_supply(regulators[secondary],
						  &current_uv[secondary],
						  target[secondary]);
		if (ret)
			return ret;

		return amlogic_cpufreq_step_supply(regulators[primary],
						   &current_uv[primary],
						   target[primary]);
	}

	ret = amlogic_cpufreq_step_supply(regulators[primary],
					  &current_uv[primary],
					  target[primary]);
	if (ret)
		return ret;

	return amlogic_cpufreq_step_supply(regulators[secondary],
					   &current_uv[secondary],
					   target[secondary]);
}

static int amlogic_cpufreq_config_regulators(struct device *dev,
		struct dev_pm_opp *old_opp, struct dev_pm_opp *new_opp,
		struct regulator **regulators, unsigned int count)
{
	struct amlogic_cpufreq_cluster *cluster = dev_get_drvdata(dev);
	struct dev_pm_opp_supply old_supplies[AMLOGIC_CPUFREQ_MAX_SUPPLIES];
	struct dev_pm_opp_supply new_supplies[AMLOGIC_CPUFREQ_MAX_SUPPLIES];
	unsigned int current_uv[AMLOGIC_CPUFREQ_MAX_SUPPLIES] = {};
	unsigned int target[AMLOGIC_CPUFREQ_MAX_SUPPLIES];
	unsigned int i, max_steps = 0, step, delta, steps;
	bool paired;
	int ret;

	if (!cluster || count > AMLOGIC_CPUFREQ_MAX_SUPPLIES)
		return -EINVAL;

	/* Only SoCs with shared rails need the paired sequencing. */
	paired = cluster->soc_data->num_shared_regulators > 0;

	ret = dev_pm_opp_get_supplies(new_opp, new_supplies);
	if (ret)
		return ret;

	for (i = 0; i < count; i++) {
		if (!regulators[i] || !new_supplies[i].u_volt)
			return -EINVAL;

		target[i] = new_supplies[i].u_volt;
	}

	/*
	 * The first OPP may match the boot frequency. In that case the OPP
	 * core still calls this callback, but there is no voltage delta to
	 * step through. Establish this consumer's request explicitly, in
	 * reverse list order so secondaries are requested before the primary
	 * rails they must not outrun.
	 */
	if (old_opp == new_opp) {
		for (i = count; i-- > 0;) {
			ret = regulator_set_voltage(regulators[i], target[i],
						    INT_MAX);
			if (ret)
				return ret;
		}

		return 0;
	}

	if (old_opp) {
		ret = dev_pm_opp_get_supplies(old_opp, old_supplies);
		if (ret)
			return ret;

		for (i = 0; i < count; i++) {
			current_uv[i] = old_supplies[i].u_volt;
			delta = target[i] > current_uv[i] ?
				target[i] - current_uv[i] :
				current_uv[i] - target[i];
			steps = DIV_ROUND_UP(delta,
					     AMLOGIC_CPUFREQ_VOLTAGE_STEP_UV);
			max_steps = max(max_steps, steps);
		}
	} else {
		/* No previous OPP request: ramp up from zero. */
		for (i = 0; i < count; i++) {
			steps = DIV_ROUND_UP(target[i],
					     AMLOGIC_CPUFREQ_VOLTAGE_STEP_UV);
			max_steps = max(max_steps, steps);
		}
	}

	/*
	 * Each OPP table has its own regulator consumer handles. Keep this
	 * consumer's request at its OPP voltage (as a minimum constraint);
	 * the regulator core then aggregates requests from all clusters sharing
	 * the same physical rail and selects the highest required voltage.
	 * Never use regulator_get_voltage() here: it returns the aggregate rail
	 * voltage, not this consumer's previous request.
	 */
	for (step = 0; step < max_steps; step++) {
		if (paired) {
			/* Sequence each resolved (primary, secondary) pair. */
			for (i = 0; i < cluster->num_pairs; i++) {
				const struct amlogic_cpufreq_supply_pair
					*pair = &cluster->pairs[i];

				if (pair->secondary >= count)
					continue;

				ret = amlogic_cpufreq_track_pair(pair,
								 regulators,
								 current_uv,
								 target);
				if (ret) {
					dev_err(dev,
						"failed to track supplies %u/%u: %d\n",
						pair->primary,
						pair->secondary, ret);
					return ret;
				}
			}

			/* A trailing supply without a partner scales freely. */
			if (count % 2) {
				ret = amlogic_cpufreq_step_supply(
						regulators[count - 1],
						&current_uv[count - 1],
						target[count - 1]);
				if (ret)
					return ret;
			}

			continue;
		}

		for (i = 0; i < count; i++) {
			ret = amlogic_cpufreq_step_supply(regulators[i],
							  &current_uv[i],
							  target[i]);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int amlogic_cpufreq_config_clks(struct device *dev,
		struct opp_table *opp_table, struct dev_pm_opp *opp,
		void *data, bool scaling_down)
{
	struct amlogic_cpufreq_cluster *cluster = dev_get_drvdata(dev);
	unsigned long cpu_rate, dsu_rate;
	int ret;

	(void)opp_table;
	(void)data;

	if (!cluster)
		return -EINVAL;

	cpu_rate = dev_pm_opp_get_freq_indexed(opp, AMLOGIC_CPUFREQ_CPU_CLK);
	if (!cpu_rate || !cluster->cpu_clk)
		return -EINVAL;

	if (!cluster->soc_data->has_dsu)
		return clk_set_rate(cluster->cpu_clk, cpu_rate);

	dsu_rate = dev_pm_opp_get_freq_indexed(opp, AMLOGIC_CPUFREQ_DSU_CLK);
	if (!dsu_rate || !cluster->dsu_clk)
		return -EINVAL;

	if (cluster->soc_data->shared_dsu) {
		/* Each cluster owns a persistent DSU consumer request. */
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

	/* S7 has a private DSU clock: sequence it around the CPU clock. */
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
 * Apply a temporary voltage constraint for each shared physical rail.
 * The SoC data describes the supply-to-rail mapping, so only active
 * clusters and their boot OPP voltages need to be considered here.
 */
static int amlogic_cpufreq_init_shared_regulators(
		struct amlogic_cpufreq *priv,
		struct dev_pm_opp_supply boot_supplies[AMLOGIC_CPUFREQ_MAX_CLUSTERS]
						 [AMLOGIC_CPUFREQ_MAX_SUPPLIES],
		struct regulator **shared_regs, struct device **cpu_devs)
{
	const struct amlogic_cpufreq_soc_data *soc = priv->soc_data;
	unsigned int i, cluster, supply, members;
	struct device *owner;
	const char *owner_supply;
	unsigned int max_uv;
	int ret;

	for (i = 0; i < soc->num_shared_regulators; i++) {
		members = 0;
		max_uv = 0;
		owner = NULL;
		owner_supply = NULL;

		for (cluster = 0; cluster < soc->num_clusters; cluster++) {
			const char *name = soc->shared_regulators[i][cluster];
			const char * const *names = soc->regulator_names[cluster];
			struct device *cpu_dev = cpu_devs[cluster];

			if (!name || !cpu_dev)
				continue;

			if (!names)
				return -EINVAL;

			supply = amlogic_cpufreq_find_supply(names, name);
			if (supply < 0)
				return supply;

			if (!boot_supplies[cluster][supply].u_volt)
				return -EINVAL;

			if (!owner) {
				owner = cpu_dev;
				owner_supply = name;
			}

			max_uv = max(max_uv,
				     boot_supplies[cluster][supply].u_volt);
			members++;
		}

		/* No extra constraint is needed for a single active consumer. */
		if (members < 2)
			continue;

		shared_regs[i] = regulator_get(owner, owner_supply);
		if (IS_ERR(shared_regs[i])) {
			ret = PTR_ERR(shared_regs[i]);
			shared_regs[i] = NULL;
			return ret;
		}

		ret = regulator_set_voltage(shared_regs[i], max_uv, INT_MAX);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Hold shared resources at the maximum requirement of all active clusters
 * while dev_pm_opp_set_rate() establishes each cluster's own OPP requests.
 */
static int amlogic_cpufreq_init_shared_resources(struct amlogic_cpufreq *priv,
		struct device **cpu_devs)
{
	const struct amlogic_cpufreq_soc_data *soc = priv->soc_data;
	struct dev_pm_opp_supply boot_supplies[AMLOGIC_CPUFREQ_MAX_CLUSTERS]
					 [AMLOGIC_CPUFREQ_MAX_SUPPLIES] = {};
	unsigned long cpu_rates[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {};
	unsigned long max_dsu_rate = 0;
	struct regulator **shared_regs = NULL;
	struct clk *dsu_clk = NULL;
	struct dev_pm_opp *opp;
	unsigned int i;
	bool active_cluster = false;
	int ret = 0;

	if (!soc->num_shared_regulators && !soc->shared_dsu)
		return 0;

	if (soc->num_shared_regulators) {
		shared_regs = kcalloc(soc->num_shared_regulators,
				      sizeof(*shared_regs), GFP_KERNEL);
		if (!shared_regs)
			return -ENOMEM;
	}

	/* cpufreq-dt has registered the OPP tables before this helper runs. */
	for (i = 0; i < soc->num_clusters; i++) {
		struct amlogic_cpufreq_cluster *cluster = &priv->cluster[i];
		struct device *cpu_dev = cpu_devs[i];
		unsigned long current_rate;

		if (!cpu_dev)
			continue;
		if (!cluster->cpu_clk) {
			ret = -EINVAL;
			goto out;
		}

		active_cluster = true;

		current_rate = clk_get_rate(cluster->cpu_clk);
		if (!current_rate) {
			ret = dev_err_probe(cpu_dev, -EINVAL,
					    "CPU clock has zero rate\n");
			goto out;
		}

		cpu_rates[i] = current_rate;
		opp = dev_pm_opp_find_freq_ceil_indexed(cpu_dev,
							&cpu_rates[i],
							AMLOGIC_CPUFREQ_CPU_CLK);
		if (IS_ERR(opp)) {
			ret = dev_err_probe(cpu_dev, PTR_ERR(opp),
					    "failed to find OPP for CPU rate %lu Hz\n",
					    current_rate);
			goto out;
		}

		dev_dbg(cpu_dev,
			"boot CPU rate %lu Hz, using OPP %lu Hz\n",
			current_rate, cpu_rates[i]);

		if (soc->num_shared_regulators) {
			ret = dev_pm_opp_get_supplies(opp, boot_supplies[i]);
			if (ret) {
				dev_pm_opp_put(opp);
				goto out;
			}
		}

		if (soc->shared_dsu) {
			unsigned long rate;

			rate = dev_pm_opp_get_freq_indexed(opp,
							   AMLOGIC_CPUFREQ_DSU_CLK);
			if (!rate) {
				dev_pm_opp_put(opp);
				ret = -EINVAL;
				goto out;
			}
			max_dsu_rate = max(max_dsu_rate, rate);
		}

		dev_pm_opp_put(opp);
	}

	if (!active_cluster) {
		ret = -ENODEV;
		goto out;
	}

	ret = amlogic_cpufreq_init_shared_regulators(priv, boot_supplies,
						     shared_regs, cpu_devs);
	if (ret)
		goto out;

	if (soc->shared_dsu) {
		dsu_clk = of_clk_get(cpu_devs[0]->of_node, AMLOGIC_CPUFREQ_DSU_CLK);
		if (IS_ERR(dsu_clk)) {
			ret = PTR_ERR(dsu_clk);
			dsu_clk = NULL;
			goto out;
		}

		ret = clk_set_min_rate(dsu_clk, max_dsu_rate);
		if (ret)
			goto out;
	}

	/* Temporary constraints protect the first OPP update. */
	for (i = 0; i < soc->num_clusters; i++) {
		struct device *cpu_dev = cpu_devs[i];
		struct dev_pm_opp *opp;

		if (!cpu_dev)
			continue;

		if (!soc->has_dsu)
			opp = dev_pm_opp_find_freq_ceil(cpu_dev, &cpu_rates[i]);
		else

			opp = dev_pm_opp_find_freq_ceil_indexed(cpu_dev,
								&cpu_rates[i],
								AMLOGIC_CPUFREQ_CPU_CLK);
		if (IS_ERR(opp))
			return PTR_ERR(opp);

		ret = dev_pm_opp_set_opp(cpu_dev, opp);
		dev_pm_opp_put(opp);
		if (ret) {
			ret = dev_err_probe(cpu_dev, ret,
					    "failed to initialize cluster%u OPP\n", i);
			goto out;
		}
	}

out:
	if (dsu_clk)
		clk_put(dsu_clk);

	for (i = 0; i < soc->num_shared_regulators; i++) {
		if (shared_regs && shared_regs[i])
			regulator_put(shared_regs[i]);
	}
	kfree(shared_regs);

	return ret;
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
}

static void amlogic_cpufreq_put_clks(struct amlogic_cpufreq *priv)
{
	unsigned int i;

	for (i = 0; i < priv->soc_data->num_clusters; i++) {
		if (!IS_ERR_OR_NULL(priv->cluster[i].dsu_clk))
			clk_put(priv->cluster[i].dsu_clk);
		if (!IS_ERR_OR_NULL(priv->cluster[i].cpu_clk))
			clk_put(priv->cluster[i].cpu_clk);
	}
}

static int amlogic_cpufreq_probe(struct platform_device *pdev)
{
	struct dev_pm_opp_config config = {};
	struct device *dev = &pdev->dev;
	struct amlogic_cpufreq *priv;
	struct device *cpu_devs[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = {};
	int bins[AMLOGIC_CPUFREQ_MAX_CLUSTERS] = { -1, -1 };
	char name[16];
	unsigned int cpu;
	int cluster_id, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->soc_data = dev_get_platdata(dev);

	amlogic_cpufreq_parse_supply_pairs(priv);

	cpumask_clear(&priv->configured_cpus);
	for (cluster_id = 0; cluster_id < priv->soc_data->num_clusters;
	     cluster_id++)
		priv->cluster[cluster_id].soc_data = priv->soc_data;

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

		cluster_id = topology_cluster_id(cpu);
		if (cluster_id < 0 ||
		    cluster_id >= priv->soc_data->num_clusters) {
			dev_err(dev, "invalid cluster %d for CPU%u\n",
				cluster_id, cpu);
			ret = -EINVAL;
			goto clear_config;
		}

		if (bins[cluster_id] < 0) {
			bins[cluster_id] = amlogic_cpufreq_get_speed_bin(dev, cluster_id);
			if (bins[cluster_id] < 0) {
				ret = bins[cluster_id];
				goto clear_config;
			}
		}

		config.regulator_names =
			priv->soc_data->regulator_names[cluster_id];

		snprintf(name, sizeof(name), "speed%d", bins[cluster_id]);
		config.prop_name = name;

		if (!cpu_devs[cluster_id])
			cpu_devs[cluster_id] = cpu_dev;

		/* Acquire persistent clock consumers once per cluster when needed. */
		if (priv->soc_data->clk_names &&
		    !priv->cluster[cluster_id].cpu_clk) {
			priv->cluster[cluster_id].cpu_clk = of_clk_get(cpu_dev->of_node, AMLOGIC_CPUFREQ_CPU_CLK);
			if (IS_ERR(priv->cluster[cluster_id].cpu_clk)) {
				ret = PTR_ERR(priv->cluster[cluster_id].cpu_clk);
				priv->cluster[cluster_id].cpu_clk = NULL;
				goto clear_config;
			}

			priv->cluster[cluster_id].dsu_clk = of_clk_get(cpu_dev->of_node, AMLOGIC_CPUFREQ_DSU_CLK);
			if (IS_ERR(priv->cluster[cluster_id].dsu_clk)) {
				ret = PTR_ERR(priv->cluster[cluster_id].dsu_clk);
				priv->cluster[cluster_id].dsu_clk = NULL;
				goto clear_config;
			}
		}

		dev_set_drvdata(cpu_dev, &priv->cluster[cluster_id]);

		ret = dev_pm_opp_set_config(cpu_dev, &config);
		if (ret < 0) {
			dev_set_drvdata(cpu_dev, NULL);
			goto clear_config;
		}

		priv->opp_tokens[cpu] = ret;
		cpumask_set_cpu(cpu, &priv->configured_cpus);
	}

	priv->cpufreq_dt = platform_device_register_simple("cpufreq-dt", -1,
							   NULL, 0);
	if (IS_ERR(priv->cpufreq_dt)) {
		ret = PTR_ERR(priv->cpufreq_dt);
		goto clear_config;
	}

	ret = amlogic_cpufreq_init_shared_resources(priv, cpu_devs);
	if (ret) {
		platform_device_unregister(priv->cpufreq_dt);
		priv->cpufreq_dt = NULL;
		goto clear_config;
	}

	platform_set_drvdata(pdev, priv);
	return 0;

clear_config:
	amlogic_cpufreq_clear_config(priv);
	amlogic_cpufreq_put_clks(priv);
	return ret;
}

static void amlogic_cpufreq_remove(struct platform_device *pdev)
{
	struct amlogic_cpufreq *priv = platform_get_drvdata(pdev);

	platform_device_unregister(priv->cpufreq_dt);
	amlogic_cpufreq_clear_config(priv);
	amlogic_cpufreq_put_clks(priv);
}

static struct platform_driver amlogic_cpufreq_driver = {
	.probe = amlogic_cpufreq_probe,
	.remove = amlogic_cpufreq_remove,
	.driver = {
		.name = "amlogic-cpufreq",
	},
};

static const struct of_device_id amlogic_cpufreq_match_list[] = {
	{ .compatible = "amlogic,a4", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,a5", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,a9", .data = &amlogic_a9_data },
	{ .compatible = "amlogic,c3", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,s4", .data = &amlogic_s4_data },
	{ .compatible = "amlogic,s6", .data = &amlogic_s7_data },
	{ .compatible = "amlogic,s7", .data = &amlogic_s7_data },
	{ .compatible = "amlogic,s7d", .data = &amlogic_s7_data },
	{ .compatible = "amlogic,t7", .data = &amlogic_t7_data },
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

MODULE_DESCRIPTION("Amlogic CPUFreq speed-bin driver");
MODULE_LICENSE("GPL");
