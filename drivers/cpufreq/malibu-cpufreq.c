// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) CPUFreq DVFS driver.
 *
 * Discovers silicon-binned per-cluster OPPs ("cpu0", "cpu1", "cpu2", plus
 * optional read-only metadata discovery for "dsu") from the Central Power
 * Manager (CPM) power-block service via malibu_cpm_pwrblk_xfer(), and drives
 * the per-cluster non-secure PERF_STATE / CURR_STATE MMIO registers.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/malibu-cpm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/types.h>

#define MBU_CPU_CLUSTERS		3U
#define MBU_CPUFREQ_REG_SIZE		0x20U
#define MBU_CPUFREQ_CLUSTER_STRIDE	0x08U
#define MBU_CPUFREQ_PERF_OFF(c)		((c) * MBU_CPUFREQ_CLUSTER_STRIDE)
#define MBU_CPUFREQ_CURR_OFF(c)		((c) * MBU_CPUFREQ_CLUSTER_STRIDE + 0x04U)
#define MBU_PF_LEVEL_MASK		GENMASK(7, 0)

#define MBU_CPM_MAX_DOMAINS		48U
#define MBU_CPM_MAX_OPPS		32U

#define MBU_PWRBLK_CMD_GET_NUM_DOMAINS	0x0003U
#define MBU_PWRBLK_CMD_GET_DOM_INFO	0x0103U
#define MBU_PWRBLK_CMD_GET_OPPS		0x0203U

#define MBU_PWRBLK_CMD_MASK		GENMASK(15, 0)
#define MBU_PWRBLK_DOM_MASK		GENMASK(23, 16)
#define MBU_PWRBLK_PAIR_MASK		GENMASK(31, 24)
#define MBU_PWRBLK_COUNT_MASK		GENMASK(7, 0)

#define MBU_OPP_FREQ_MASK		GENMASK(13, 0)
#define MBU_OPP_ENABLE_BIT		BIT(14)
#define MBU_OPP_VOLT_MASK		GENMASK(29, 16)
#define MBU_OPP_VALID_BIT		BIT(30)
#define MBU_OPP_FLAGS_MASK		(MBU_OPP_ENABLE_BIT | MBU_OPP_VALID_BIT)
#define MBU_OPP_VOLT_SENTINEL		0x3fffU

#define MBU_RESTORE_TIMEOUT_US		5000U
#define MBU_TRANSITION_LATENCY_NS	1000000U
#define MBU_DOMAIN_NAME_LEN		9U

static bool read_only;
module_param(read_only, bool, 0444);
MODULE_PARM_DESC(read_only,
		 "Block PERF_STATE MMIO writes while exposing OPPs and live state");

static const char *const default_cluster_names[MBU_CPU_CLUSTERS] = {
	"cpu0",
	"cpu1",
	"cpu2",
};

struct malibu_cpu_opp {
	unsigned long freq_hz;
	unsigned long u_volt;
	u8 level;
	bool enabled;
};

struct malibu_domain_meta {
	char name[MBU_DOMAIN_NAME_LEN];
	bool found;
	u8 pwrblk_id;
	unsigned int num_levels;
	unsigned int nr_opps;
	unsigned int nr_enabled;
	unsigned int min_khz;
	unsigned int max_khz;
	struct malibu_cpu_opp opps[MBU_CPM_MAX_OPPS];
};

struct malibu_cpu_cluster {
	unsigned int idx;
	struct malibu_domain_meta meta;
	cpumask_t cpus;
	unsigned int opp_leader_cpu;
	bool opp_added;
	struct cpufreq_frequency_table *freq_table;
	unsigned int nr_table_entries;
	u32 boot_perf_state;
	u32 boot_curr_state;
};

enum malibu_restore_status {
	MBU_RESTORE_EXACT = 0,
	MBU_RESTORE_FLOOR_CLAMPED,
	MBU_RESTORE_STALLED,
};

struct malibu_cpufreq {
	struct device *dev;
	struct device *cpm_dev;
	void __iomem *base;
	resource_size_t reg_size;
	struct malibu_cpu_cluster clusters[MBU_CPU_CLUSTERS];
	struct malibu_domain_meta dsu_meta;
	atomic_t writes_attempted;
	atomic_t writes_blocked;
	bool driver_registered;
};

static DEFINE_MUTEX(malibu_cpufreq_lock);
static struct malibu_cpufreq *malibu_cpufreq_priv;

static void malibu_cpufreq_put_device(void *data)
{
	put_device(data);
}

static struct device *malibu_cpufreq_find_cpm(struct device *dev)
{
	struct platform_device *cpm_pdev;
	struct device_node *cpm_np;
	int ret;

	cpm_np = of_parse_phandle(dev->of_node, "google,cpm", 0);
	if (!cpm_np)
		return ERR_PTR(-EINVAL);

	cpm_pdev = of_find_device_by_node(cpm_np);
	of_node_put(cpm_np);
	if (!cpm_pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, malibu_cpufreq_put_device,
				       &cpm_pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	return &cpm_pdev->dev;
}

static int malibu_freq_table_cmp(const void *a, const void *b)
{
	const struct cpufreq_frequency_table *fa = a;
	const struct cpufreq_frequency_table *fb = b;

	if (fa->frequency < fb->frequency)
		return -1;
	if (fa->frequency > fb->frequency)
		return 1;
	return 0;
}

static int malibu_cpufreq_read_domain_opps(struct malibu_cpufreq *priv,
					   struct malibu_domain_meta *meta,
					   u8 pwrblk_id, unsigned int num_opps)
{
	unsigned int pair, slot;
	u32 resp[3];
	int ret;

	meta->pwrblk_id = pwrblk_id;
	meta->num_levels = min_t(unsigned int, num_opps, MBU_CPM_MAX_OPPS);
	meta->nr_opps = 0;
	meta->nr_enabled = 0;
	meta->min_khz = UINT_MAX;
	meta->max_khz = 0;

	for (pair = 0; pair < meta->num_levels; pair += 2) {
		u32 opp_cmd = FIELD_PREP(MBU_PWRBLK_CMD_MASK,
					 MBU_PWRBLK_CMD_GET_OPPS) |
			      FIELD_PREP(MBU_PWRBLK_DOM_MASK, pwrblk_id) |
			      FIELD_PREP(MBU_PWRBLK_PAIR_MASK, pair);

		ret = malibu_cpm_pwrblk_xfer(priv->cpm_dev, opp_cmd, resp);
		if (ret)
			return ret;

		for (slot = 0; slot < 2 && pair + slot < meta->num_levels; slot++) {
			u32 raw = resp[1 + slot];
			u32 freq_mhz = FIELD_GET(MBU_OPP_FREQ_MASK, raw);
			u32 volt_mv = FIELD_GET(MBU_OPP_VOLT_MASK, raw);
			unsigned int freq_khz;
			struct malibu_cpu_opp *opp;

			if (!(raw & MBU_OPP_FLAGS_MASK) || !freq_mhz)
				continue;
			if (meta->nr_opps >= ARRAY_SIZE(meta->opps))
				break;

			opp = &meta->opps[meta->nr_opps++];
			opp->freq_hz = (unsigned long)freq_mhz * 1000000UL;
			opp->u_volt = (volt_mv == MBU_OPP_VOLT_SENTINEL) ?
				      0UL : (unsigned long)volt_mv * 1000UL;
			opp->level = (u8)(pair + slot);
			opp->enabled = !!(raw & MBU_OPP_ENABLE_BIT);

			if (opp->enabled) {
				freq_khz = freq_mhz * 1000U;
				meta->nr_enabled++;
				if (freq_khz < meta->min_khz)
					meta->min_khz = freq_khz;
				if (freq_khz > meta->max_khz)
					meta->max_khz = freq_khz;
			}
		}
	}

	if (!meta->nr_enabled)
		meta->min_khz = 0;

	return 0;
}

static int malibu_cpufreq_discover_domains(struct malibu_cpufreq *priv)
{
	unsigned int nr_cpm_domains, cpm_dom, i;
	u32 resp[3];
	int ret;

	ret = malibu_cpm_pwrblk_xfer(priv->cpm_dev,
				     MBU_PWRBLK_CMD_GET_NUM_DOMAINS, resp);
	if (ret)
		return dev_err_probe(priv->dev, ret,
				     "failed to query CPM domain count\n");

	nr_cpm_domains = min_t(unsigned int,
			       FIELD_GET(MBU_PWRBLK_COUNT_MASK, resp[0]),
			       MBU_CPM_MAX_DOMAINS);

	for (cpm_dom = 0; cpm_dom < nr_cpm_domains; cpm_dom++) {
		u32 cmd = FIELD_PREP(MBU_PWRBLK_CMD_MASK,
				     MBU_PWRBLK_CMD_GET_DOM_INFO) |
			  FIELD_PREP(MBU_PWRBLK_DOM_MASK, cpm_dom);
		unsigned int num_opps;
		char name[MBU_DOMAIN_NAME_LEN];

		ret = malibu_cpm_pwrblk_xfer(priv->cpm_dev, cmd, resp);
		if (ret)
			return ret;

		memcpy(name, &resp[1], 8);
		name[8] = '\0';
		num_opps = FIELD_GET(MBU_PWRBLK_COUNT_MASK, resp[0]);

		for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
			if (!strcmp(name, priv->clusters[i].meta.name)) {
				ret = malibu_cpufreq_read_domain_opps(priv,
								      &priv->clusters[i].meta,
								      (u8)cpm_dom,
								      num_opps);
				if (ret)
					return ret;
				priv->clusters[i].meta.found = true;
			}
		}

		if (!strcmp(name, "dsu")) {
			ret = malibu_cpufreq_read_domain_opps(priv,
							      &priv->dsu_meta,
							      (u8)cpm_dom,
							      num_opps);
			if (ret)
				dev_warn(priv->dev,
					 "optional dsu OPP discovery failed: %d\n",
					 ret);
			else
				priv->dsu_meta.found = true;
		}
	}

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		if (!priv->clusters[i].meta.found ||
		    !priv->clusters[i].meta.nr_enabled) {
			dev_err(priv->dev,
				"CPM domain '%s' missing or has no enabled OPPs\n",
				priv->clusters[i].meta.name);
			return -ENODEV;
		}
	}

	return 0;
}

static int malibu_cpufreq_build_table(struct malibu_cpufreq *priv,
				      struct malibu_cpu_cluster *cluster)
{
	struct cpufreq_frequency_table *table;
	unsigned int i, j, count = 0;

	table = devm_kcalloc(priv->dev, cluster->meta.nr_enabled + 1,
			     sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	for (i = 0; i < cluster->meta.nr_opps; i++) {
		const struct malibu_cpu_opp *opp = &cluster->meta.opps[i];
		unsigned int freq_khz;
		bool dup = false;

		if (!opp->enabled || !opp->freq_hz)
			continue;

		freq_khz = (unsigned int)(opp->freq_hz / 1000UL);
		for (j = 0; j < count; j++) {
			if (table[j].frequency == freq_khz) {
				if (opp->level == cluster->boot_perf_state)
					table[j].driver_data = opp->level;
				dup = true;
				break;
			}
		}
		if (dup)
			continue;

		table[count].frequency = freq_khz;
		table[count].driver_data = opp->level;
		count++;
	}

	if (!count)
		return -ENODEV;

	sort(table, count, sizeof(*table), malibu_freq_table_cmp, NULL);
	table[count].frequency = CPUFREQ_TABLE_END;
	table[count].driver_data = 0;

	cluster->freq_table = table;
	cluster->nr_table_entries = count;
	cluster->meta.min_khz = table[0].frequency;
	cluster->meta.max_khz = table[count - 1].frequency;

	return 0;
}

static int malibu_cpufreq_map_cpus(struct malibu_cpufreq *priv)
{
	unsigned int cpu, i;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		cpumask_clear(&priv->clusters[i].cpus);
		priv->clusters[i].opp_added = false;
	}

	for_each_possible_cpu(cpu) {
		struct device_node *cpu_np;
		unsigned int aff1;
		int cidx;
		u64 hwid;

		cpu_np = of_get_cpu_node(cpu, NULL);
		if (cpu_np) {
			const __be32 *prop;
			int cells = of_n_addr_cells(cpu_np);
			int len = 0;

			prop = of_get_property(cpu_np, "reg", &len);
			if (prop && cells > 0 && cells <= 2 &&
			    len >= cells * (int)sizeof(*prop)) {
				hwid = of_read_number(prop, cells);
				aff1 = (unsigned int)((hwid >> 8) & 0xffU);
			} else {
				aff1 = cpu;
			}
			of_node_put(cpu_np);
		} else {
			aff1 = cpu;
		}

		if (aff1 <= 1U)
			cidx = 0;
		else if (aff1 <= 5U)
			cidx = 1;
		else if (aff1 == 6U)
			cidx = 2;
		else
			continue;

		cpumask_set_cpu(cpu, &priv->clusters[cidx].cpus);
	}

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		if (cpumask_empty(&priv->clusters[i].cpus)) {
			dev_err(priv->dev, "no CPUs mapped to cluster %u (%s)\n",
				i, priv->clusters[i].meta.name);
			return -ENODEV;
		}
	}

	return 0;
}

static void malibu_cpufreq_remove_opps(struct malibu_cpufreq *priv)
{
	unsigned int i;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		struct malibu_cpu_cluster *cluster = &priv->clusters[i];
		struct device *cpu_dev;

		if (!cluster->opp_added)
			continue;

		cpu_dev = get_cpu_device(cluster->opp_leader_cpu);
		if (cpu_dev)
			dev_pm_opp_remove_all_dynamic(cpu_dev);
		cluster->opp_added = false;
	}
}

static int malibu_cpufreq_add_opps(struct malibu_cpufreq *priv)
{
	cpumask_var_t shared_cpus;
	cpumask_var_t missing_cpus;
	unsigned int i, j;
	int ret = 0;

	if (!zalloc_cpumask_var(&shared_cpus, GFP_KERNEL))
		return -ENOMEM;
	if (!zalloc_cpumask_var(&missing_cpus, GFP_KERNEL)) {
		free_cpumask_var(shared_cpus);
		return -ENOMEM;
	}

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		struct malibu_cpu_cluster *cluster = &priv->clusters[i];
		unsigned int leader_cpu = cpumask_first(&cluster->cpus);
		struct device *leader_dev;
		bool added_any = false;

		if (leader_cpu >= nr_cpu_ids)
			continue;

		leader_dev = get_cpu_device(leader_cpu);
		if (!leader_dev)
			continue;

		for (j = 0; j < cluster->nr_table_entries; j++) {
			struct dev_pm_opp_data opp_data = { };
			unsigned int k;
			u8 level = (u8)cluster->freq_table[j].driver_data;

			opp_data.freq = (unsigned long)cluster->freq_table[j].frequency *
					1000UL;
			opp_data.level = level;

			for (k = 0; k < cluster->meta.nr_opps; k++) {
				if (cluster->meta.opps[k].level == level) {
					opp_data.u_volt = cluster->meta.opps[k].u_volt;
					break;
				}
			}

			ret = dev_pm_opp_add_dynamic(leader_dev, &opp_data);
			if (!ret) {
				added_any = true;
			} else if (ret != -EEXIST) {
				dev_err(priv->dev,
					"cpu%u failed to add OPP %lu Hz (lvl %u): %d\n",
					leader_cpu, opp_data.freq, level, ret);
				if (added_any) {
					cluster->opp_leader_cpu = leader_cpu;
					cluster->opp_added = true;
				}
				malibu_cpufreq_remove_opps(priv);
				goto out_free;
			}
		}

		if (added_any) {
			cluster->opp_leader_cpu = leader_cpu;
			cluster->opp_added = true;
		}

		if (dev_pm_opp_get_sharing_cpus(leader_dev, shared_cpus)) {
			cpumask_clear(shared_cpus);
			cpumask_set_cpu(leader_cpu, shared_cpus);
		}
		cpumask_andnot(missing_cpus, &cluster->cpus, shared_cpus);
		if (!cpumask_empty(missing_cpus)) {
			ret = dev_pm_opp_set_sharing_cpus(leader_dev,
							  missing_cpus);
			if (ret) {
				dev_err(priv->dev,
					"cpu%u failed to share OPPs: %d\n",
					leader_cpu, ret);
				malibu_cpufreq_remove_opps(priv);
				goto out_free;
			}
		}
	}

	ret = 0;

out_free:
	free_cpumask_var(missing_cpus);
	free_cpumask_var(shared_cpus);
	return ret;
}

static struct malibu_cpu_cluster *
malibu_find_cluster_for_cpu(struct malibu_cpufreq *priv, unsigned int cpu)
{
	unsigned int i;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		if (cpumask_test_cpu(cpu, &priv->clusters[i].cpus))
			return &priv->clusters[i];
	}

	return NULL;
}

static unsigned int
malibu_level_to_khz(const struct malibu_cpu_cluster *cluster, u32 level)
{
	unsigned int i;

	for (i = 0; i < cluster->meta.nr_opps; i++) {
		if (cluster->meta.opps[i].level == (level & MBU_PF_LEVEL_MASK))
			return (unsigned int)(cluster->meta.opps[i].freq_hz / 1000UL);
	}

	return 0;
}

static unsigned int malibu_cpufreq_get(unsigned int cpu)
{
	struct malibu_cpufreq *priv = READ_ONCE(malibu_cpufreq_priv);
	struct malibu_cpu_cluster *cluster;
	u32 curr;

	if (!priv)
		return 0;

	cluster = malibu_find_cluster_for_cpu(priv, cpu);
	if (!cluster)
		return 0;

	curr = readl(priv->base + MBU_CPUFREQ_CURR_OFF(cluster->idx)) &
	       MBU_PF_LEVEL_MASK;

	return malibu_level_to_khz(cluster, curr);
}

static int malibu_cpufreq_target_index(struct cpufreq_policy *policy,
				       unsigned int index)
{
	struct malibu_cpufreq *priv = READ_ONCE(malibu_cpufreq_priv);
	struct malibu_cpu_cluster *cluster;
	u32 level;

	if (!priv)
		return -ENODEV;

	cluster = malibu_find_cluster_for_cpu(priv, policy->cpu);
	if (!cluster)
		return -ENODEV;

	if (index >= cluster->nr_table_entries)
		return -EINVAL;

	if (READ_ONCE(read_only)) {
		atomic_inc(&priv->writes_blocked);
		return 0;
	}

	level = cluster->freq_table[index].driver_data & MBU_PF_LEVEL_MASK;
	if (level >= MBU_CPM_MAX_OPPS)
		return -EINVAL;

	atomic_inc(&priv->writes_attempted);
	writel(level, priv->base + MBU_CPUFREQ_PERF_OFF(cluster->idx));

	return 0;
}

static int malibu_cpufreq_init(struct cpufreq_policy *policy)
{
	struct malibu_cpufreq *priv = READ_ONCE(malibu_cpufreq_priv);
	struct malibu_cpu_cluster *cluster;

	if (!priv)
		return -ENODEV;

	cluster = malibu_find_cluster_for_cpu(priv, policy->cpu);
	if (!cluster)
		return -ENODEV;

	cpumask_copy(policy->cpus, &cluster->cpus);
	policy->freq_table = cluster->freq_table;
	policy->cpuinfo.transition_latency = MBU_TRANSITION_LATENCY_NS;
	policy->transition_delay_us = 1000;

	return 0;
}

static struct cpufreq_driver malibu_cpufreq_driver = {
	.name		= "malibu-cpufreq",
	.flags		= CPUFREQ_HAVE_GOVERNOR_PER_POLICY,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= malibu_cpufreq_target_index,
	.get		= malibu_cpufreq_get,
	.init		= malibu_cpufreq_init,
};

static ssize_t boot_perf_states_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		len += sysfs_emit_at(buf, len, "%s%s=0x%02x",
				     i ? " " : "",
				     priv->clusters[i].meta.name,
				     priv->clusters[i].boot_perf_state);
	}
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}
static DEVICE_ATTR_RO(boot_perf_states);

static ssize_t current_states_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		struct malibu_cpu_cluster *cluster = &priv->clusters[i];
		u32 perf = readl(priv->base + MBU_CPUFREQ_PERF_OFF(i)) &
			   MBU_PF_LEVEL_MASK;
		u32 curr = readl(priv->base + MBU_CPUFREQ_CURR_OFF(i)) &
			   MBU_PF_LEVEL_MASK;
		unsigned int khz = malibu_level_to_khz(cluster, curr);

		len += sysfs_emit_at(buf, len, "%s%s:perf=0x%02x,curr=0x%02x,khz=%u",
				     i ? " " : "",
				     cluster->meta.name, perf, curr, khz);
	}
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}
static DEVICE_ATTR_RO(current_states);

static ssize_t writes_attempted_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&priv->writes_attempted));
}
static DEVICE_ATTR_RO(writes_attempted);

static ssize_t writes_blocked_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&priv->writes_blocked));
}
static DEVICE_ATTR_RO(writes_blocked);

static ssize_t discovered_domains_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		const struct malibu_domain_meta *m = &priv->clusters[i].meta;

		len += sysfs_emit_at(buf, len,
				     "%s pwrblk=%u levels=%u enabled=%u min_khz=%u max_khz=%u\n",
				     m->name, m->pwrblk_id, m->num_levels,
				     m->nr_enabled, m->min_khz, m->max_khz);
	}

	if (priv->dsu_meta.found) {
		const struct malibu_domain_meta *m = &priv->dsu_meta;

		len += sysfs_emit_at(buf, len,
				     "%s pwrblk=%u levels=%u enabled=%u min_khz=%u max_khz=%u%s\n",
				     m->name, m->pwrblk_id, m->num_levels,
				     m->nr_enabled, m->min_khz, m->max_khz,
				     " meta_only=1");
	}

	return len;
}
static DEVICE_ATTR_RO(discovered_domains);

static ssize_t boot_perf_khz_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);
	unsigned int i;
	int len = 0;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		const struct malibu_cpu_cluster *cluster = &priv->clusters[i];
		unsigned int khz = malibu_level_to_khz(cluster,
						       cluster->boot_perf_state);

		len += sysfs_emit_at(buf, len, "%s%s=%u",
				     i ? " " : "",
				     cluster->meta.name, khz);
	}
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}
static DEVICE_ATTR_RO(boot_perf_khz);

static ssize_t opp_levels_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct malibu_cpufreq *priv = dev_get_drvdata(dev);
	unsigned int i, j;
	int len = 0;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		const struct malibu_cpu_cluster *cluster = &priv->clusters[i];

		len += sysfs_emit_at(buf, len, "%s", cluster->meta.name);
		for (j = 0; j < cluster->nr_table_entries; j++) {
			len += sysfs_emit_at(buf, len, " 0x%02x=%u",
					     cluster->freq_table[j].driver_data,
					     cluster->freq_table[j].frequency);
		}
		len += sysfs_emit_at(buf, len, "\n");
	}

	return len;
}
static DEVICE_ATTR_RO(opp_levels);

static struct attribute *malibu_cpufreq_attrs[] = {
	&dev_attr_boot_perf_states.attr,
	&dev_attr_boot_perf_khz.attr,
	&dev_attr_opp_levels.attr,
	&dev_attr_current_states.attr,
	&dev_attr_writes_attempted.attr,
	&dev_attr_writes_blocked.attr,
	&dev_attr_discovered_domains.attr,
	NULL,
};
ATTRIBUTE_GROUPS(malibu_cpufreq);

static enum malibu_restore_status
malibu_cpufreq_classify_restore(u32 target, u32 perf, u32 curr)
{
	if (perf != target)
		return MBU_RESTORE_STALLED;
	if (curr == target)
		return MBU_RESTORE_EXACT;
	/*
	 * Malibu OPP indices decrease as frequency increases (0x00 is fastest).
	 * When CPM enforces a hardware frequency floor (e.g. agg=[0..9] on
	 * cpu0), PERF_STATE latches the restored target while CURR_STATE stays
	 * clamped at curr < target (higher-or-equal frequency).
	 */
	if (curr < target)
		return MBU_RESTORE_FLOOR_CLAMPED;
	return MBU_RESTORE_STALLED;
}

static void malibu_cpufreq_restore_boot_votes(struct malibu_cpufreq *priv)
{
	unsigned int i;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		u32 target = priv->clusters[i].boot_perf_state &
			     MBU_PF_LEVEL_MASK;
		ktime_t deadline = ktime_add_us(ktime_get(),
						MBU_RESTORE_TIMEOUT_US);
		enum malibu_restore_status status;
		u32 perf, curr;

		writel(target, priv->base + MBU_CPUFREQ_PERF_OFF(i));

		for (;;) {
			curr = readl(priv->base + MBU_CPUFREQ_CURR_OFF(i)) &
			       MBU_PF_LEVEL_MASK;
			if (curr == target)
				break;
			if (ktime_after(ktime_get(), deadline))
				break;
			usleep_range(50, 100);
		}

		perf = readl(priv->base + MBU_CPUFREQ_PERF_OFF(i)) &
		       MBU_PF_LEVEL_MASK;
		curr = readl(priv->base + MBU_CPUFREQ_CURR_OFF(i)) &
		       MBU_PF_LEVEL_MASK;
		status = malibu_cpufreq_classify_restore(target, perf, curr);

		if (status == MBU_RESTORE_FLOOR_CLAMPED) {
			dev_info(priv->dev,
				 "%s boot vote restored (perf=0x%02x, floor-clamped curr=0x%02x)\n",
				 priv->clusters[i].meta.name, perf, curr);
		} else if (status == MBU_RESTORE_STALLED) {
			dev_warn(priv->dev,
				 "%s restore timed out (target=0x%02x perf=0x%02x curr=0x%02x)\n",
				 priv->clusters[i].meta.name,
				 target, perf, curr);
		}
	}
}

static int malibu_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_cpufreq *priv;
	struct resource *res;
	unsigned int i;
	int ret;

	/*
	 * Legacy DT nodes may share compatible "google,malibu-cpufreq" without
	 * MMIO reg or google,cpm resources. Reject them quietly with -ENODEV so
	 * driver core does not emit spurious -EINVAL errors alongside the real
	 * MMIO cpufreq@200c0790 device.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || !of_property_present(dev->of_node, "google,cpm"))
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	atomic_set(&priv->writes_attempted, 0);
	atomic_set(&priv->writes_blocked, 0);
	strscpy(priv->dsu_meta.name, "dsu", sizeof(priv->dsu_meta.name));

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		const char *name = default_cluster_names[i];

		priv->clusters[i].idx = i;
		of_property_read_string_index(dev->of_node,
					      "google,cluster-domains",
					      i, &name);
		strscpy(priv->clusters[i].meta.name, name,
			sizeof(priv->clusters[i].meta.name));
	}

	priv->cpm_dev = malibu_cpufreq_find_cpm(dev);
	if (IS_ERR(priv->cpm_dev))
		return PTR_ERR(priv->cpm_dev);

	priv->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->reg_size = resource_size(res);
	if (priv->reg_size < MBU_CPUFREQ_REG_SIZE) {
		dev_err(dev, "MMIO window too small (0x%llx < 0x%x)\n",
			(unsigned long long)priv->reg_size,
			MBU_CPUFREQ_REG_SIZE);
		return -EINVAL;
	}

	ret = malibu_cpufreq_map_cpus(priv);
	if (ret)
		return ret;

	ret = malibu_cpufreq_discover_domains(priv);
	if (ret)
		return ret;

	for (i = 0; i < MBU_CPU_CLUSTERS; i++) {
		priv->clusters[i].boot_perf_state =
			readl(priv->base + MBU_CPUFREQ_PERF_OFF(i)) &
			MBU_PF_LEVEL_MASK;
		priv->clusters[i].boot_curr_state =
			readl(priv->base + MBU_CPUFREQ_CURR_OFF(i)) &
			MBU_PF_LEVEL_MASK;

		ret = malibu_cpufreq_build_table(priv, &priv->clusters[i]);
		if (ret)
			return ret;
	}

	if (cpufreq_get_current_driver()) {
		dev_err(dev,
			"cpufreq driver '%s' already registered; unbind/unload before probing\n",
			cpufreq_get_current_driver());
		return -EBUSY;
	}

	ret = malibu_cpufreq_add_opps(priv);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, priv);

	mutex_lock(&malibu_cpufreq_lock);
	if (malibu_cpufreq_priv) {
		mutex_unlock(&malibu_cpufreq_lock);
		malibu_cpufreq_remove_opps(priv);
		return -EBUSY;
	}
	WRITE_ONCE(malibu_cpufreq_priv, priv);
	ret = cpufreq_register_driver(&malibu_cpufreq_driver);
	if (ret) {
		WRITE_ONCE(malibu_cpufreq_priv, NULL);
		mutex_unlock(&malibu_cpufreq_lock);
		malibu_cpufreq_remove_opps(priv);
		return ret;
	}
	priv->driver_registered = true;
	mutex_unlock(&malibu_cpufreq_lock);

	dev_info(dev, "registered (%s) boot_perf=[0x%02x,0x%02x,0x%02x]\n",
		 READ_ONCE(read_only) ? "read-only" : "rw",
		 priv->clusters[0].boot_perf_state,
		 priv->clusters[1].boot_perf_state,
		 priv->clusters[2].boot_perf_state);

	return 0;
}

static void malibu_cpufreq_remove(struct platform_device *pdev)
{
	struct malibu_cpufreq *priv = platform_get_drvdata(pdev);

	if (!priv)
		return;

	mutex_lock(&malibu_cpufreq_lock);
	if (priv->driver_registered) {
		cpufreq_unregister_driver(&malibu_cpufreq_driver);
		priv->driver_registered = false;
	}
	if (!READ_ONCE(read_only) && atomic_read(&priv->writes_attempted) > 0)
		malibu_cpufreq_restore_boot_votes(priv);
	if (malibu_cpufreq_priv == priv)
		WRITE_ONCE(malibu_cpufreq_priv, NULL);
	mutex_unlock(&malibu_cpufreq_lock);

	malibu_cpufreq_remove_opps(priv);
}

static const struct of_device_id malibu_cpufreq_of_match[] = {
	{ .compatible = "google,malibu-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_cpufreq_of_match);

static struct platform_driver malibu_cpufreq_platform_driver = {
	.probe		= malibu_cpufreq_probe,
	.remove		= malibu_cpufreq_remove,
	.driver		= {
		.name		= "malibu-cpufreq",
		.of_match_table	= malibu_cpufreq_of_match,
		.dev_groups	= malibu_cpufreq_groups,
	},
};
module_platform_driver(malibu_cpufreq_platform_driver);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Google Tensor G6 (Malibu) CPUFreq DVFS driver");
MODULE_LICENSE("GPL");
