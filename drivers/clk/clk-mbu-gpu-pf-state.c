// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) GPU PFSM clock and core-logic power domain driver.
 *
 * Discovers silicon-binned "gpu" OPPs from the Malibu Central Power Manager
 * (CPM) power-block service via malibu_cpm_pwrblk_xfer(), drives the non-secure
 * GPU PFSM CSRs when the GPU power domain is active, and optionally manages the
 * GPU core-logic power-gate subdomain register (0x3480a004).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/malibu-cpm.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <soc/google/mbu_gpu_pf_state.h>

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

#define MBU_GPU_PFSM_CTRL_OFF		0x00U
#define MBU_GPU_PFSM_TRIG_OFF		0x04U
#define MBU_GPU_PFSM_STATUS_OFF		0x08U
#define MBU_GPU_PFSM_LEVEL_SHIFT	1U
#define MBU_GPU_PFSM_LEVEL_MASK		GENMASK(4, 0)
#define MBU_GPU_PFSM_STATE_MASK		GENMASK(6, 5)
#define MBU_GPU_PFSM_STATE_READY	0x20U
#define MBU_GPU_PFSM_BUSY_BIT		BIT(6)
#define MBU_GPU_PFSM_ERR_READY_MASK	0x320U
#define MBU_GPU_PFSM_IDLE_READS		4U
#define MBU_GPU_PFSM_TIMEOUT_US		10000U

#define MBU_GPU_FABRIC_VOTE_OFF		0x1cU
#define MBU_GPU_FABRIC_TRIG_OFF		0x24U
#define MBU_GPU_FABRIC_ENABLE_BIT	BIT(15)
#define MBU_GPU_FABRIC_MAX_STATES	32U
#define MBU_GPU_FABRIC_MIN_UNSET	UINT_MAX

#define MBU_GPU_CORE_CTRL_POWER_ON_VAL	0x0U
#define MBU_GPU_CORE_CTRL_POWER_OFF_VAL	0x8U
#define MBU_GPU_CORE_CTRL_ACK_MASK	(BIT(0) | BIT(1))

static bool fabric_vote_enable = true;
module_param(fabric_vote_enable, bool, 0644);
MODULE_PARM_DESC(fabric_vote_enable,
		 "Enable GPU-coupled 3-bus IRM fabric voting when supported (default true)");

static unsigned int fabric_vote_min_levels[3] = {
	MBU_GPU_FABRIC_MIN_UNSET,
	MBU_GPU_FABRIC_MIN_UNSET,
	MBU_GPU_FABRIC_MIN_UNSET,
};

static unsigned int nr_fabric_vote_min_levels;
module_param_array(fabric_vote_min_levels, uint, &nr_fabric_vote_min_levels, 0644);
MODULE_PARM_DESC(fabric_vote_min_levels,
		 "Override minimum PF-state levels (fabhbw,memss,gmc) where 0 is fastest");

struct mbu_gpu_opp {
	unsigned long freq_hz;
	unsigned long u_volt;
	u8 level;
	bool enabled;
};

struct mbu_gpu_fabric_vote {
	u32 v0;
	u32 v1;
	u32 v2;
};

struct mbu_gpu_pf_state {
	struct device *dev;
	struct device *cpm_dev;
	struct clk_hw hw;
	void __iomem *pfsm;
	void __iomem *fabric;
	resource_size_t fabric_size;
	struct mutex lock; /* serializes PFSM and fabric vote updates */

	unsigned int nr_opps;
	unsigned int nr_enabled;
	struct mbu_gpu_opp opps[MBU_CPM_MAX_OPPS];

	unsigned int nr_fabric_states;
	struct mbu_gpu_fabric_vote fabric_votes[MBU_GPU_FABRIC_MAX_STATES];
	u32 dt_fabric_min_levels[3];

	unsigned long saved_rate;
	unsigned long min_rate;
};

static inline struct mbu_gpu_pf_state *hw_to_pf_state(struct clk_hw *hw)
{
	return container_of(hw, struct mbu_gpu_pf_state, hw);
}

static void mbu_gpu_put_device(void *data)
{
	put_device(data);
}

static struct device *mbu_gpu_find_cpm_dev(struct device *dev)
{
	struct of_phandle_args pd;
	struct device_node *cpm_np = NULL;
	struct device *cpm_dev;
	int ret;

	ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells", 0, &pd);
	if (!ret) {
		if (of_device_is_compatible(pd.np, "google,malibu-cpm-io"))
			cpm_np = pd.np;
		else
			of_node_put(pd.np);
	}

	if (!cpm_np)
		cpm_np = of_find_compatible_node(NULL, NULL,
						 "google,malibu-cpm-io");
	if (!cpm_np)
		return ERR_PTR(-ENODEV);

	cpm_dev = bus_find_device_by_of_node(&platform_bus_type, cpm_np);
	of_node_put(cpm_np);
	if (!cpm_dev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, mbu_gpu_put_device, cpm_dev);
	if (ret)
		return ERR_PTR(ret);

	return cpm_dev;
}

static int mbu_gpu_pf_state_query_opps(struct mbu_gpu_pf_state *pf,
				       const char *domain_name)
{
	unsigned int nr_cpm_domains, cpm_dom;
	bool found = false;
	u32 resp[3];
	int ret;

	ret = malibu_cpm_pwrblk_xfer(pf->cpm_dev, MBU_PWRBLK_CMD_GET_NUM_DOMAINS,
				     resp);
	if (ret)
		return dev_err_probe(pf->dev, ret,
				     "failed to query CPM domain count\n");

	nr_cpm_domains = min_t(unsigned int,
			       FIELD_GET(MBU_PWRBLK_COUNT_MASK, resp[0]),
			       MBU_CPM_MAX_DOMAINS);

	for (cpm_dom = 0; cpm_dom < nr_cpm_domains; cpm_dom++) {
		u32 cmd = FIELD_PREP(MBU_PWRBLK_CMD_MASK, MBU_PWRBLK_CMD_GET_DOM_INFO) |
			  FIELD_PREP(MBU_PWRBLK_DOM_MASK, cpm_dom);
		unsigned int num_opps, pair, slot;
		char name[9];

		ret = malibu_cpm_pwrblk_xfer(pf->cpm_dev, cmd, resp);
		if (ret)
			return ret;

		memcpy(name, &resp[1], 8);
		name[8] = '\0';
		if (strcmp(name, domain_name))
			continue;

		found = true;
		num_opps = min_t(unsigned int,
				 FIELD_GET(MBU_PWRBLK_COUNT_MASK, resp[0]),
				 MBU_CPM_MAX_OPPS);

		for (pair = 0; pair < num_opps; pair += 2) {
			u32 opp_cmd = FIELD_PREP(MBU_PWRBLK_CMD_MASK, MBU_PWRBLK_CMD_GET_OPPS) |
				      FIELD_PREP(MBU_PWRBLK_DOM_MASK, cpm_dom) |
				      FIELD_PREP(MBU_PWRBLK_PAIR_MASK, pair);

			ret = malibu_cpm_pwrblk_xfer(pf->cpm_dev, opp_cmd, resp);
			if (ret)
				return ret;

			for (slot = 0; slot < 2 && pair + slot < num_opps; slot++) {
				u32 raw = resp[1 + slot];
				u32 freq_mhz = FIELD_GET(MBU_OPP_FREQ_MASK, raw);
				u32 volt_mv = FIELD_GET(MBU_OPP_VOLT_MASK, raw);
				struct mbu_gpu_opp *opp;

				if (!(raw & MBU_OPP_FLAGS_MASK) || !freq_mhz)
					continue;
				if (pf->nr_opps >= ARRAY_SIZE(pf->opps))
					break;

				opp = &pf->opps[pf->nr_opps++];
				opp->freq_hz = (unsigned long)freq_mhz * 1000000UL;
				opp->u_volt = (volt_mv == MBU_OPP_VOLT_SENTINEL) ?
					      0UL : (unsigned long)volt_mv * 1000UL;
				opp->level = pair + slot;
				opp->enabled = !!(raw & MBU_OPP_ENABLE_BIT);
				if (opp->enabled) {
					pf->nr_enabled++;
					if (!pf->min_rate || opp->freq_hz < pf->min_rate)
						pf->min_rate = opp->freq_hz;
				}
			}
		}
		break;
	}

	if (!found || !pf->nr_enabled)
		return -ENODEV;

	return 0;
}

static const struct mbu_gpu_opp *
mbu_gpu_find_by_level(const struct mbu_gpu_pf_state *pf, u8 level)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		if (pf->opps[i].level == level)
			return &pf->opps[i];
	}
	return NULL;
}

static const struct mbu_gpu_opp *
mbu_gpu_find_by_rate(const struct mbu_gpu_pf_state *pf, unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		if (pf->opps[i].enabled && pf->opps[i].freq_hz == rate)
			return &pf->opps[i];
	}
	return NULL;
}

static u32 mbu_gpu_fabric_min_level(const struct mbu_gpu_pf_state *pf,
				    unsigned int idx)
{
	u32 override = READ_ONCE(fabric_vote_min_levels[idx]);

	if (override != MBU_GPU_FABRIC_MIN_UNSET)
		return override;

	return pf->dt_fabric_min_levels[idx];
}

static void mbu_gpu_write_fabric_vote(struct mbu_gpu_pf_state *pf, u8 level)
{
	const struct mbu_gpu_fabric_vote *v, *idle;
	u32 v0, v1, v2, val;

	/*
	 * Malibu DT exposes a 0x28-byte fabric_vote window with vote at 0x1c
	 * and trigger at 0x24; skip writes unless window and table exist.
	 */
	if (!pf->fabric || pf->fabric_size < MBU_GPU_FABRIC_TRIG_OFF + 4 ||
	    !pf->nr_fabric_states || level >= pf->nr_fabric_states)
		return;

	idle = &pf->fabric_votes[pf->nr_fabric_states - 1];
	if (!READ_ONCE(fabric_vote_enable)) {
		v0 = idle->v0;
		v1 = idle->v1;
		v2 = idle->v2;
	} else {
		v = &pf->fabric_votes[level];
		v0 = clamp_t(u32, max(v->v0, mbu_gpu_fabric_min_level(pf, 0)),
			     0U, idle->v0);
		v1 = clamp_t(u32, max(v->v1, mbu_gpu_fabric_min_level(pf, 1)),
			     0U, idle->v1);
		v2 = clamp_t(u32, max(v->v2, mbu_gpu_fabric_min_level(pf, 2)),
			     0U, idle->v2);
	}

	val = MBU_GPU_FABRIC_ENABLE_BIT |
	      ((v0 & 0xfU) << 8) |
	      ((v1 & 0xfU) << 4) |
	      (v2 & 0xfU);
	writel(val, pf->fabric + MBU_GPU_FABRIC_VOTE_OFF);
	writel(0x1U, pf->fabric + MBU_GPU_FABRIC_TRIG_OFF);
}

static int mbu_gpu_pfsm_wait_idle(struct mbu_gpu_pf_state *pf, u32 *status_out)
{
	ktime_t deadline = ktime_add_us(ktime_get(), MBU_GPU_PFSM_TIMEOUT_US);
	u32 last = 0;

	for (;;) {
		bool busy = false;

		for (unsigned int i = 0; i < MBU_GPU_PFSM_IDLE_READS; i++) {
			last = readl(pf->pfsm + MBU_GPU_PFSM_STATUS_OFF);
			if (last & MBU_GPU_PFSM_BUSY_BIT) {
				busy = true;
				break;
			}
		}
		if (!busy) {
			if (status_out)
				*status_out = last;
			return 0;
		}
		if (ktime_after(ktime_get(), deadline)) {
			if (status_out)
				*status_out = last;
			return -ETIMEDOUT;
		}
		udelay(1);
	}
}

static int mbu_gpu_set_rate_hw(struct mbu_gpu_pf_state *pf, unsigned long rate)
{
	const struct mbu_gpu_opp *opp = mbu_gpu_find_by_rate(pf, rate);
	u32 status;
	int ret = 0;

	if (!opp)
		return -EINVAL;

	mutex_lock(&pf->lock);

	ret = mbu_gpu_pfsm_wait_idle(pf, &status);
	if (ret) {
		dev_err(pf->dev, "PFSM busy before change (status=%#x)\n",
			status);
		goto out_unlock;
	}

	if ((status & MBU_GPU_PFSM_LEVEL_MASK) == opp->level) {
		mbu_gpu_write_fabric_vote(pf, opp->level);
		pf->saved_rate = rate;
		goto out_unlock;
	}

	if ((status & MBU_GPU_PFSM_STATE_MASK) != MBU_GPU_PFSM_STATE_READY) {
		dev_err(pf->dev, "LPCM not ready for PFSM change (status=%#x)\n",
			status);
		ret = -EIO;
		goto out_unlock;
	}

	if (opp->level > (status & MBU_GPU_PFSM_LEVEL_MASK))
		mbu_gpu_write_fabric_vote(pf, opp->level);

	writel(((u32)opp->level << MBU_GPU_PFSM_LEVEL_SHIFT) | 0x1U,
	       pf->pfsm + MBU_GPU_PFSM_CTRL_OFF);
	writel(0x1U, pf->pfsm + MBU_GPU_PFSM_TRIG_OFF);

	ret = readl_poll_timeout(pf->pfsm + MBU_GPU_PFSM_STATUS_OFF,
				 status,
				 (status & MBU_GPU_PFSM_LEVEL_MASK) == opp->level,
				 10, MBU_GPU_PFSM_TIMEOUT_US);
	if (ret) {
		dev_err(pf->dev,
			"PFSM transition to level %u timed out (status=%#x)\n",
			opp->level, status);
		ret = -ETIMEDOUT;
		goto out_unlock;
	}

	ret = mbu_gpu_pfsm_wait_idle(pf, &status);
	if (ret) {
		dev_err(pf->dev,
			"PFSM busy after transition to level %u (status=%#x)\n",
			opp->level, status);
		goto out_unlock;
	}

	if ((status & MBU_GPU_PFSM_ERR_READY_MASK) != MBU_GPU_PFSM_STATE_READY) {
		dev_err(pf->dev, "PFSM error on level %u (status=%#x)\n",
			opp->level, status);
		ret = -EIO;
		goto out_unlock;
	}

	mbu_gpu_write_fabric_vote(pf, opp->level);
	pf->saved_rate = rate;

out_unlock:
	mutex_unlock(&pf->lock);
	return ret;
}

static unsigned long mbu_gpu_pf_state_recalc_rate(struct clk_hw *hw,
						  unsigned long parent_rate)
{
	struct mbu_gpu_pf_state *pf = hw_to_pf_state(hw);
	const struct mbu_gpu_opp *opp;
	unsigned long rate = pf->saved_rate ? pf->saved_rate : pf->min_rate;
	int rpm_ret;

	rpm_ret = pm_runtime_get_if_active(pf->dev);
	if (rpm_ret <= 0)
		return rate;

	opp = mbu_gpu_find_by_level(pf, readl(pf->pfsm + MBU_GPU_PFSM_STATUS_OFF) &
					MBU_GPU_PFSM_LEVEL_MASK);
	if (opp)
		rate = opp->freq_hz;

	pm_runtime_put_noidle(pf->dev);
	return rate;
}

static int mbu_gpu_pf_state_determine_rate(struct clk_hw *hw,
					   struct clk_rate_request *req)
{
	struct mbu_gpu_pf_state *pf = hw_to_pf_state(hw);
	unsigned long best_ceil = 0;
	unsigned long max_freq = 0;
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		unsigned long f = pf->opps[i].freq_hz;

		if (!pf->opps[i].enabled)
			continue;
		if (f > max_freq)
			max_freq = f;
		if (f >= req->rate && (!best_ceil || f < best_ceil))
			best_ceil = f;
	}

	req->rate = best_ceil ? best_ceil : max_freq;
	return 0;
}

static int mbu_gpu_pf_state_set_rate(struct clk_hw *hw, unsigned long rate,
				     unsigned long parent_rate)
{
	struct mbu_gpu_pf_state *pf = hw_to_pf_state(hw);
	int rpm_ret, ret;

	rpm_ret = pm_runtime_get_if_active(pf->dev);
	if (rpm_ret <= 0) {
		if (!mbu_gpu_find_by_rate(pf, rate))
			return -EINVAL;
		mutex_lock(&pf->lock);
		pf->saved_rate = rate;
		mutex_unlock(&pf->lock);
		return 0;
	}

	ret = mbu_gpu_set_rate_hw(pf, rate);
	pm_runtime_put_noidle(pf->dev);
	return ret;
}

static const struct clk_ops mbu_gpu_pf_state_clk_ops = {
	.recalc_rate = mbu_gpu_pf_state_recalc_rate,
	.determine_rate = mbu_gpu_pf_state_determine_rate,
	.set_rate = mbu_gpu_pf_state_set_rate,
};

int mbu_gpu_pf_state_populate_opps(struct device *consumer_dev)
{
	struct device_node *clk_np;
	struct platform_device *clk_pdev;
	struct mbu_gpu_pf_state *pf;
	unsigned int i;
	int ret = 0;

	if (!consumer_dev || !consumer_dev->of_node)
		return -EINVAL;

	clk_np = of_parse_phandle(consumer_dev->of_node, "clocks", 0);
	if (!clk_np)
		return -ENODEV;

	clk_pdev = of_find_device_by_node(clk_np);
	of_node_put(clk_np);
	if (!clk_pdev)
		return -EPROBE_DEFER;

	pf = platform_get_drvdata(clk_pdev);
	if (!pf) {
		put_device(&clk_pdev->dev);
		return -EPROBE_DEFER;
	}

	for (i = 0; i < pf->nr_opps; i++) {
		const struct mbu_gpu_opp *o = &pf->opps[i];
		struct dev_pm_opp_data opp_data = {
			.level = o->level,
			.freq = o->freq_hz,
			.u_volt = o->u_volt,
		};

		ret = dev_pm_opp_add_dynamic(consumer_dev, &opp_data);
		if (ret)
			break;
		if (!o->enabled) {
			ret = dev_pm_opp_disable(consumer_dev, o->freq_hz);
			if (ret)
				break;
		}
	}

	put_device(&clk_pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(mbu_gpu_pf_state_populate_opps);

static int mbu_gpu_pf_state_runtime_suspend(struct device *dev)
{
	struct mbu_gpu_pf_state *pf = dev_get_drvdata(dev);
	const struct mbu_gpu_opp *min_opp = mbu_gpu_find_by_rate(pf, pf->min_rate);

	if (min_opp) {
		mutex_lock(&pf->lock);
		mbu_gpu_write_fabric_vote(pf, min_opp->level);
		mutex_unlock(&pf->lock);
	}
	return 0;
}

static int mbu_gpu_pf_state_runtime_resume(struct device *dev)
{
	struct mbu_gpu_pf_state *pf = dev_get_drvdata(dev);
	const struct mbu_gpu_opp *opp;
	u8 cur_level;

	if (pf->saved_rate) {
		int ret = mbu_gpu_set_rate_hw(pf, pf->saved_rate);

		if (ret)
			dev_warn(dev, "failed to restore GPU rate %lu Hz (%d)\n",
				 pf->saved_rate, ret);
		return 0;
	}

	mutex_lock(&pf->lock);
	cur_level = readl(pf->pfsm + MBU_GPU_PFSM_STATUS_OFF) &
		    MBU_GPU_PFSM_LEVEL_MASK;
	opp = mbu_gpu_find_by_level(pf, cur_level);
	if (opp)
		pf->saved_rate = opp->freq_hz;
	mbu_gpu_write_fabric_vote(pf, cur_level);
	mutex_unlock(&pf->lock);
	return 0;
}

static const struct dev_pm_ops mbu_gpu_pf_state_pm_ops = {
	RUNTIME_PM_OPS(mbu_gpu_pf_state_runtime_suspend,
		       mbu_gpu_pf_state_runtime_resume, NULL)
};

static int mbu_gpu_pf_state_parse_fabric_votes(struct mbu_gpu_pf_state *pf)
{
	struct device_node *np = pf->dev->of_node;
	const char *prop_name = "google,pf-state-rates";
	u32 raw[MBU_GPU_FABRIC_MAX_STATES * 3];
	int count, states, i, ret;

	count = of_property_count_u32_elems(np, prop_name);
	if (count == -EINVAL) {
		prop_name = "pf_state_rates";
		count = of_property_count_u32_elems(np, prop_name);
	}
	if (count == -EINVAL)
		return 0;
	if (count < 0)
		return count;
	if (count % 3)
		return -EINVAL;

	states = count / 3;
	if (states > MBU_GPU_FABRIC_MAX_STATES)
		return -EINVAL;

	ret = of_property_read_u32_array(np, prop_name, raw, count);
	if (ret)
		return ret;

	for (i = 0; i < states; i++) {
		pf->fabric_votes[i].v0 = raw[i * 3];
		pf->fabric_votes[i].v1 = raw[i * 3 + 1];
		pf->fabric_votes[i].v2 = raw[i * 3 + 2];
	}
	pf->nr_fabric_states = states;

	ret = of_property_read_u32_array(np, "google,fabric-vote-min-levels",
					 pf->dt_fabric_min_levels, 3);
	if (ret && ret != -EINVAL)
		return ret;

	return 0;
}

static int mbu_gpu_pf_state_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "gpu_pf_state_clk",
		.ops = &mbu_gpu_pf_state_clk_ops,
	};
	struct mbu_gpu_pf_state *pf;
	struct resource *res;
	const char *domain_name = "gpu";
	int ret;

	pf = devm_kzalloc(dev, sizeof(*pf), GFP_KERNEL);
	if (!pf)
		return -ENOMEM;

	pf->dev = dev;
	mutex_init(&pf->lock);

	pf->pfsm = devm_platform_ioremap_resource_byname(pdev, "pfsm-ns");
	if (IS_ERR(pf->pfsm))
		return dev_err_probe(dev, PTR_ERR(pf->pfsm),
				     "failed to map pfsm-ns registers\n");

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fabric_vote");
	if (res) {
		pf->fabric_size = resource_size(res);
		pf->fabric = devm_ioremap(dev, res->start, pf->fabric_size);
		if (!pf->fabric)
			return -ENOMEM;
	}

	ret = mbu_gpu_pf_state_parse_fabric_votes(pf);
	if (ret)
		return dev_err_probe(dev, ret, "invalid google,pf-state-rates\n");

	pf->cpm_dev = mbu_gpu_find_cpm_dev(dev);
	if (IS_ERR(pf->cpm_dev))
		return dev_err_probe(dev, PTR_ERR(pf->cpm_dev),
				     "failed to locate Malibu CPM supplier\n");

	of_property_read_string(dev->of_node, "google,domain-name", &domain_name);
	ret = mbu_gpu_pf_state_query_opps(pf, domain_name);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, pf);

	/*
	 * Enable runtime PM before registering the clock so CCF tracks
	 * core->rpm_enabled and runtime-resumes sswrp_gpu_pd around clock ops.
	 */
	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	pf->hw.init = &init;
	ret = devm_clk_hw_register(dev, &pf->hw);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register gpu_pf_state_clk\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pf->hw);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register clock provider\n");

	dev_info(dev, "Malibu GPU PFSM clock ready: %u OPPs (%u enabled, min=%lu MHz)\n",
		 pf->nr_opps, pf->nr_enabled, pf->min_rate / 1000000UL);
	return 0;
}

static const struct of_device_id mbu_gpu_pf_state_of_match[] = {
	{ .compatible = "google,mbu-gpu-pf-state" },
	{ }
};
MODULE_DEVICE_TABLE(of, mbu_gpu_pf_state_of_match);

static struct platform_driver mbu_gpu_pf_state_driver = {
	.probe = mbu_gpu_pf_state_probe,
	.driver = {
		.name = "google-mbu-gpu-pf-state",
		.of_match_table = mbu_gpu_pf_state_of_match,
		.pm = pm_ptr(&mbu_gpu_pf_state_pm_ops),
	},
};

struct mbu_gpu_core_logic_pd {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *base;
};

static int mbu_gpu_core_logic_power_on(struct generic_pm_domain *genpd)
{
	struct mbu_gpu_core_logic_pd *pd =
		container_of(genpd, struct mbu_gpu_core_logic_pd, genpd);
	u32 ack;
	int ret;

	ret = pm_runtime_resume_and_get(pd->dev);
	if (ret < 0)
		return ret;

	writel(MBU_GPU_CORE_CTRL_POWER_ON_VAL, pd->base);
	ret = readl_poll_timeout(pd->base, ack,
				 ack & MBU_GPU_CORE_CTRL_ACK_MASK, 0, 10000);
	if (ret)
		pm_runtime_put(pd->dev);

	return ret;
}

static int mbu_gpu_core_logic_power_off(struct generic_pm_domain *genpd)
{
	struct mbu_gpu_core_logic_pd *pd =
		container_of(genpd, struct mbu_gpu_core_logic_pd, genpd);
	u32 ack;
	int ret;

	writel(MBU_GPU_CORE_CTRL_POWER_OFF_VAL, pd->base);
	ret = readl_poll_timeout(pd->base, ack,
				 ack & MBU_GPU_CORE_CTRL_ACK_MASK, 0, 10000);
	pm_runtime_put(pd->dev);

	return ret;
}

static void mbu_gpu_core_logic_del_provider(void *data)
{
	of_genpd_del_provider(data);
}

static void mbu_gpu_core_logic_remove_pd(void *data)
{
	WARN_ON(pm_genpd_remove(data));
}

struct mbu_gpu_subdomain_link {
	struct of_phandle_args parent;
	struct device_node *child_np;
};

static void mbu_gpu_core_logic_del_subdomain(void *data)
{
	struct mbu_gpu_subdomain_link *sub = data;
	struct of_phandle_args child = {
		.np = sub->child_np,
		.args_count = 0,
	};

	of_genpd_remove_subdomain(&sub->parent, &child);
	of_node_put(sub->parent.np);
}

static int mbu_gpu_core_logic_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mbu_gpu_core_logic_pd *pd;
	struct mbu_gpu_subdomain_link *sub;
	struct of_phandle_args parent_args;
	struct of_phandle_args child_args = {
		.np = dev->of_node,
		.args_count = 0,
	};
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->dev = dev;
	pd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pd->base))
		return dev_err_probe(dev, PTR_ERR(pd->base),
				     "failed to map gpu_control register\n");

	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable runtime PM on gpu_core_logic_pd\n");

	pd->genpd.name = "gpu_core_logic_pd";
	pd->genpd.power_on = mbu_gpu_core_logic_power_on;
	pd->genpd.power_off = mbu_gpu_core_logic_power_off;

	ret = pm_genpd_init(&pd->genpd, NULL, true);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, mbu_gpu_core_logic_remove_pd,
				       &pd->genpd);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, mbu_gpu_core_logic_del_provider,
				       dev->of_node);
	if (ret)
		return ret;

	ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells", 0,
					 &parent_args);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to parse parent power-domain\n");

	ret = of_genpd_add_subdomain(&parent_args, &child_args);
	if (ret) {
		of_node_put(parent_args.np);
		return dev_err_probe(dev, ret,
				     "failed to attach gpu_core_logic_pd subdomain\n");
	}

	sub = devm_kzalloc(dev, sizeof(*sub), GFP_KERNEL);
	if (!sub) {
		of_genpd_remove_subdomain(&parent_args, &child_args);
		of_node_put(parent_args.np);
		return -ENOMEM;
	}
	sub->parent = parent_args;
	sub->child_np = dev->of_node;

	return devm_add_action_or_reset(dev, mbu_gpu_core_logic_del_subdomain,
					sub);
}

static const struct of_device_id mbu_gpu_core_logic_pd_of_match[] = {
	{ .compatible = "google,mbu-gpu-core-logic-pd" },
	{ }
};
MODULE_DEVICE_TABLE(of, mbu_gpu_core_logic_pd_of_match);

static struct platform_driver mbu_gpu_core_logic_pd_driver = {
	.probe = mbu_gpu_core_logic_pd_probe,
	.driver = {
		.name = "google-mbu-gpu-core-logic-pd",
		.of_match_table = mbu_gpu_core_logic_pd_of_match,
	},
};

static struct platform_driver *const mbu_gpu_pf_drivers[] = {
	&mbu_gpu_core_logic_pd_driver,
	&mbu_gpu_pf_state_driver,
};

static int __init mbu_gpu_pf_state_init(void)
{
	return platform_register_drivers(mbu_gpu_pf_drivers,
					 ARRAY_SIZE(mbu_gpu_pf_drivers));
}
module_init(mbu_gpu_pf_state_init);

static void __exit mbu_gpu_pf_state_exit(void)
{
	platform_unregister_drivers(mbu_gpu_pf_drivers,
				    ARRAY_SIZE(mbu_gpu_pf_drivers));
}
module_exit(mbu_gpu_pf_state_exit);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Google Malibu (Tensor G6) GPU PFSM clock and core-logic PD provider");
MODULE_LICENSE("GPL");
