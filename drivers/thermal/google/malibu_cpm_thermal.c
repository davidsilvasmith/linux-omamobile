// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) CPM thermal sensor provider.
 *
 * Exposes the 11 active on-die TMU channels (sparse IDs 0..16) and 8 board
 * NTC thermistor channels (IDs 0..7) described under the CPM node in
 * malibu.dtsi. Readings traverse either the optional dedicated CPM thermal
 * mailbox channel or the parent CPM I/O provider on channel 0x0c.
 */

#include <linux/completion.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/mailbox_client.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#define MALIBU_CPM_THERMAL_SVC_TMU	0
#define MALIBU_CPM_THERMAL_SVC_NTC	1
#define MALIBU_CPM_TMU_MAX_ID		17
#define MALIBU_CPM_NTC_MAX_ID		8
#define MALIBU_CPM_MBOX_TIMEOUT_MS	1000
#define MALIBU_CPM_MBOX_REQ		0xa000000cU
#define MALIBU_CPM_MBOX_STATUS_MASK	GENMASK(31, 24)

struct malibu_cpm_thermal_data {
	u8 service;
	unsigned int max_sensors;
};

struct malibu_cpm_thermal;

struct malibu_cpm_thermal_sensor {
	struct malibu_cpm_thermal *priv;
	u8 id;
};

struct malibu_cpm_thermal {
	struct device *dev;
	const struct malibu_cpm_thermal_data *data;
	struct mbox_client mbox_client;
	struct mbox_chan *mbox_chan;
	struct completion rx_done;
	struct mutex lock; /* Serializes mailbox transactions. */
	u32 reply[4];
	bool has_mbox;
	struct malibu_cpm_thermal_sensor sensors[];
};

static void malibu_cpm_thermal_rx(struct mbox_client *client, void *msg)
{
	struct malibu_cpm_thermal *priv =
		container_of(client, struct malibu_cpm_thermal, mbox_client);

	memcpy(priv->reply, msg, sizeof(priv->reply));
	complete(&priv->rx_done);
}

static void malibu_cpm_thermal_free_mbox(void *data)
{
	mbox_free_channel(data);
}

static int malibu_cpm_thermal_mbox_read(struct malibu_cpm_thermal *priv,
					u8 sensor_id, int *temp_mc)
{
	u32 frame[4] = {
		MALIBU_CPM_MBOX_REQ,
		((u32)priv->data->service << 24) | sensor_id,
		0,
		0,
	};
	int ret;

	guard(mutex)(&priv->lock);
	reinit_completion(&priv->rx_done);
	ret = mbox_send_message(priv->mbox_chan, frame);
	if (ret < 0)
		return ret;

	if (!wait_for_completion_timeout(&priv->rx_done,
					 msecs_to_jiffies(MALIBU_CPM_MBOX_TIMEOUT_MS)))
		return -ETIMEDOUT;

	if (FIELD_GET(MALIBU_CPM_MBOX_STATUS_MASK, priv->reply[1]))
		return -EPIPE;

	*temp_mc = (s32)priv->reply[2];
	return 0;
}

static int malibu_cpm_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct malibu_cpm_thermal_sensor *sensor = thermal_zone_device_priv(tz);
	struct malibu_cpm_thermal *priv = sensor->priv;

	if (priv->has_mbox)
		return malibu_cpm_thermal_mbox_read(priv, sensor->id, temp);

	if (!priv->dev->parent)
		return -ENODEV;

	return malibu_cpm_read_thermal(priv->dev->parent, priv->data->service,
				       sensor->id, temp);
}

static const struct thermal_zone_device_ops malibu_cpm_thermal_ops = {
	.get_temp = malibu_cpm_thermal_get_temp,
};

static int malibu_cpm_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct malibu_cpm_thermal_data *data;
	struct malibu_cpm_thermal *priv;
	struct thermal_zone_device *tz;
	unsigned int i, zones = 0;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	priv = devm_kzalloc(dev, struct_size(priv, sensors, data->max_sensors),
			    GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->data = data;
	mutex_init(&priv->lock);
	init_completion(&priv->rx_done);

	if (of_property_present(dev->of_node, "mboxes")) {
		priv->mbox_client.dev = dev;
		priv->mbox_client.rx_callback = malibu_cpm_thermal_rx;
		priv->mbox_client.tx_block = true;
		priv->mbox_client.tx_tout = MALIBU_CPM_MBOX_TIMEOUT_MS;

		priv->mbox_chan = mbox_request_channel(&priv->mbox_client, 0);
		if (IS_ERR(priv->mbox_chan))
			return dev_err_probe(dev, PTR_ERR(priv->mbox_chan),
					     "failed to request thermal mailbox\n");

		ret = devm_add_action_or_reset(dev, malibu_cpm_thermal_free_mbox,
					       priv->mbox_chan);
		if (ret)
			return ret;
		priv->has_mbox = true;
	}

	for (i = 0; i < data->max_sensors; i++) {
		priv->sensors[i].priv = priv;
		priv->sensors[i].id = i;

		tz = devm_thermal_of_zone_register(dev, i, &priv->sensors[i],
						   &malibu_cpm_thermal_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
		}
		zones++;
	}

	dev_info(dev, "registered %u thermal zones\n", zones);
	return 0;
}

static const struct malibu_cpm_thermal_data malibu_tmu_data = {
	.service = MALIBU_CPM_THERMAL_SVC_TMU,
	.max_sensors = MALIBU_CPM_TMU_MAX_ID,
};

static const struct malibu_cpm_thermal_data malibu_ntc_data = {
	.service = MALIBU_CPM_THERMAL_SVC_NTC,
	.max_sensors = MALIBU_CPM_NTC_MAX_ID,
};

static const struct of_device_id malibu_cpm_thermal_of_match[] = {
	{ .compatible = "google,malibu-cpm-tmu", .data = &malibu_tmu_data },
	{ .compatible = "google,tmu-thermal", .data = &malibu_tmu_data },
	{ .compatible = "google,malibu-cpm-ntc", .data = &malibu_ntc_data },
	{ .compatible = "google,ntc-thermal", .data = &malibu_ntc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_cpm_thermal_of_match);

static struct platform_driver malibu_cpm_thermal_driver = {
	.probe = malibu_cpm_thermal_probe,
	.driver = {
		.name = "malibu-cpm-thermal",
		.of_match_table = malibu_cpm_thermal_of_match,
	},
};
module_platform_driver(malibu_cpm_thermal_driver);

MODULE_DESCRIPTION("Google Tensor G6 (Malibu) CPM thermal sensor driver");
MODULE_LICENSE("GPL");
