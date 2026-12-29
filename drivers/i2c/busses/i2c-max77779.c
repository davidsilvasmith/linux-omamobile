// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room SPMI-to-I2C master controller driver for Maxim MAX77779
 *
 * Copyright (C) 2026 David Smith <dave@davidsilvasmith.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/string.h>

#define MAX77779_I2CM_INT		0x00
#define MAX77779_I2CM_INT_DONEI		BIT(0)
#define MAX77779_I2CM_INT_ERRI		BIT(7)

#define MAX77779_I2CM_INTMASK		0x01
#define MAX77779_I2CM_INTMASK_DONEIM	BIT(0)
#define MAX77779_I2CM_INTMASK_ERRIM	BIT(7)
#define MAX77779_I2CM_INTMASK_ALL	(MAX77779_I2CM_INTMASK_DONEIM | \
					 MAX77779_I2CM_INTMASK_ERRIM)

#define MAX77779_I2CM_STATUS		0x02
#define MAX77779_I2CM_STATUS_ERR_MASK	GENMASK(6, 0)
#define MAX77779_I2CM_ERR_ARB_LOSS	BIT(0)
#define MAX77779_I2CM_ERR_TIMEOUT	BIT(1)
#define MAX77779_I2CM_ERR_ADDR_NACK	BIT(2)
#define MAX77779_I2CM_ERR_DATA_NACK	BIT(3)
#define MAX77779_I2CM_ERR_RX_FIFO_NA	BIT(4)
#define MAX77779_I2CM_ERR_START_SEQ	BIT(5)
#define MAX77779_I2CM_ERR_STOP_SEQ	BIT(6)

#define MAX77779_I2CM_TIMEOUT		0x03
#define MAX77779_I2CM_TIMEOUT_DEFAULT	0xff

#define MAX77779_I2CM_CTRL		0x04
#define MAX77779_I2CM_CTRL_I2CEN	BIT(0)
#define MAX77779_I2CM_CTRL_SPEED_MASK	GENMASK(2, 1)

#define MAX77779_I2CM_SLADD		0x05
#define MAX77779_I2CM_SLADD_ID_MASK	GENMASK(7, 1)

#define MAX77779_I2CM_TX_CNT		0x06
#define MAX77779_I2CM_TX_BUF		0x07

#define MAX77779_I2CM_RX_CNT		0x29
#define MAX77779_I2CM_CMD		0x2a
#define MAX77779_I2CM_CMD_WRITE		BIT(0)
#define MAX77779_I2CM_CMD_READ		BIT(1)
#define MAX77779_I2CM_RX_BUF		0x2b

#define MAX77779_I2CM_MAX_REG		0x4a
#define MAX77779_I2CM_MAX_TX		32
#define MAX77779_I2CM_MAX_RX		32
#define MAX77779_I2CM_SPMI_CHUNK_SIZE	16

#define MAX77779_I2CM_POLL_STEP_US	200
#define MAX77779_I2CM_XFER_TIMEOUT_MS	50

struct max77779_i2cm {
	struct regmap *regmap;
	struct i2c_adapter adap;
	struct mutex lock; /* Serializes I2CM register transactions */
	struct completion done;
	int irq;
	u8 speed;
	u8 timeout;
};

static const struct regmap_config max77779_i2cm_regmap_cfg = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = MAX77779_I2CM_MAX_REG,
	.max_raw_read = MAX77779_I2CM_SPMI_CHUNK_SIZE,
	.max_raw_write = MAX77779_I2CM_SPMI_CHUNK_SIZE,
};

/* Approximate byte-frame duration (us) for hardware speed selectors 0..3. */
static const unsigned int max77779_i2cm_byte_us[] = { 85, 26, 23, 13 };

static u8 max77779_i2cm_freq_to_speed(u32 freq_hz)
{
	if (freq_hz <= 100000)
		return 0;
	if (freq_hz <= 300000)
		return 1;
	if (freq_hz <= 400000)
		return 2;
	return 3;
}

static int max77779_i2cm_write_buf(struct max77779_i2cm *priv, u8 reg,
				   const u8 *buf, size_t len)
{
	size_t off = 0;
	int ret;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off,
				     MAX77779_I2CM_SPMI_CHUNK_SIZE);

		ret = regmap_bulk_write(priv->regmap, reg + off, buf + off,
					chunk);
		if (ret)
			return ret;
		off += chunk;
	}

	return 0;
}

static int max77779_i2cm_read_buf(struct max77779_i2cm *priv, u8 reg,
				  u8 *buf, size_t len)
{
	size_t off = 0;
	int ret;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off,
				     MAX77779_I2CM_SPMI_CHUNK_SIZE);

		ret = regmap_bulk_read(priv->regmap, reg + off, buf + off,
				       chunk);
		if (ret)
			return ret;
		off += chunk;
	}

	return 0;
}

static int max77779_i2cm_decode_status(u8 status)
{
	u8 err = status & MAX77779_I2CM_STATUS_ERR_MASK;

	if (!err)
		return 0;
	if (err & MAX77779_I2CM_ERR_TIMEOUT)
		return -ETIMEDOUT;
	if (err & (MAX77779_I2CM_ERR_ADDR_NACK | MAX77779_I2CM_ERR_DATA_NACK))
		return -ENXIO;
	if (err & MAX77779_I2CM_ERR_ARB_LOSS)
		return -EAGAIN;
	if (err & MAX77779_I2CM_ERR_RX_FIFO_NA)
		return -ENOBUFS;
	if (err & (MAX77779_I2CM_ERR_START_SEQ | MAX77779_I2CM_ERR_STOP_SEQ))
		return -EBADMSG;

	return -EIO;
}

static irqreturn_t max77779_i2cm_irq(int irq, void *data)
{
	struct max77779_i2cm *priv = data;
	unsigned int intr = 0;
	int ret;

	ret = regmap_read(priv->regmap, MAX77779_I2CM_INT, &intr);
	if (ret)
		return IRQ_NONE;

	if (intr) {
		regmap_write(priv->regmap, MAX77779_I2CM_INT, intr);
		if (intr & (MAX77779_I2CM_INT_DONEI | MAX77779_I2CM_INT_ERRI))
			complete(&priv->done);
		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static int max77779_i2cm_wait_done(struct max77779_i2cm *priv,
				   size_t tx_len, size_t rx_len)
{
	unsigned int est_us, intr = 0;
	unsigned long timeout_jiffies;
	int ret;

	if (priv->irq > 0) {
		timeout_jiffies = msecs_to_jiffies(MAX77779_I2CM_XFER_TIMEOUT_MS);
		if (!wait_for_completion_timeout(&priv->done, timeout_jiffies))
			return -ETIMEDOUT;
		return 0;
	}

	/*
	 * Sleep for a conservative fraction of the estimated frame duration
	 * (address + data bytes + start/stop overhead) before polling DONEI.
	 */
	est_us = (unsigned int)(tx_len + rx_len + 2) *
		 max77779_i2cm_byte_us[priv->speed];
	if (est_us > 100)
		usleep_range(est_us, est_us + 200);

	ret = regmap_read_poll_timeout(priv->regmap, MAX77779_I2CM_INT, intr,
				       intr & (MAX77779_I2CM_INT_DONEI |
					       MAX77779_I2CM_INT_ERRI),
				       MAX77779_I2CM_POLL_STEP_US,
				       MAX77779_I2CM_XFER_TIMEOUT_MS * 1000);
	if (ret)
		return ret;

	return 0;
}

static int max77779_i2cm_validate_msgs(const struct i2c_msg *msgs, int num,
				       const struct i2c_msg **tx_msg,
				       const struct i2c_msg **rx_msg)
{
	*tx_msg = NULL;
	*rx_msg = NULL;

	if (num < 1 || num > 2)
		return -EOPNOTSUPP;

	if (msgs[0].flags & I2C_M_TEN)
		return -EOPNOTSUPP;

	if (num == 1) {
		if (!msgs[0].len)
			return -EOPNOTSUPP;
		if (msgs[0].flags & I2C_M_RD) {
			if (msgs[0].len > MAX77779_I2CM_MAX_RX)
				return -EOPNOTSUPP;
			*rx_msg = &msgs[0];
		} else {
			if (msgs[0].len > MAX77779_I2CM_MAX_TX)
				return -EOPNOTSUPP;
			*tx_msg = &msgs[0];
		}
		return 0;
	}

	if ((msgs[1].flags & I2C_M_TEN) || msgs[0].addr != msgs[1].addr)
		return -EOPNOTSUPP;
	if ((msgs[0].flags & I2C_M_RD) || !(msgs[1].flags & I2C_M_RD))
		return -EOPNOTSUPP;
	if (!msgs[0].len || !msgs[1].len)
		return -EOPNOTSUPP;
	if (msgs[0].len > MAX77779_I2CM_MAX_TX ||
	    msgs[1].len > MAX77779_I2CM_MAX_RX)
		return -EOPNOTSUPP;

	*tx_msg = &msgs[0];
	*rx_msg = &msgs[1];
	return 0;
}

static int max77779_i2cm_xfer(struct i2c_adapter *adap,
			      struct i2c_msg *msgs, int num)
{
	struct max77779_i2cm *priv = i2c_get_adapdata(adap);
	const struct i2c_msg *tx_msg, *rx_msg;
	unsigned int status = 0;
	size_t tx_len, rx_len;
	u8 ctrl, cmd = 0;
	int ret;

	ret = max77779_i2cm_validate_msgs(msgs, num, &tx_msg, &rx_msg);
	if (ret)
		return ret;

	tx_len = tx_msg ? tx_msg->len : 0;
	rx_len = rx_msg ? rx_msg->len : 0;
	ctrl = FIELD_PREP(MAX77779_I2CM_CTRL_SPEED_MASK, priv->speed);

	mutex_lock(&priv->lock);

	ret = regmap_write(priv->regmap, MAX77779_I2CM_CTRL,
			   ctrl | MAX77779_I2CM_CTRL_I2CEN);
	if (ret)
		goto out_unlock;

	ret = regmap_write(priv->regmap, MAX77779_I2CM_INT,
			   MAX77779_I2CM_INT_DONEI | MAX77779_I2CM_INT_ERRI);
	if (ret)
		goto out_disable;

	ret = regmap_write(priv->regmap, MAX77779_I2CM_INTMASK,
			   priv->irq > 0 ? 0 : MAX77779_I2CM_INTMASK_ALL);
	if (ret)
		goto out_disable;

	ret = regmap_write(priv->regmap, MAX77779_I2CM_TIMEOUT, priv->timeout);
	if (ret)
		goto out_disable;

	ret = regmap_write(priv->regmap, MAX77779_I2CM_SLADD,
			   FIELD_PREP(MAX77779_I2CM_SLADD_ID_MASK,
				      msgs[0].addr));
	if (ret)
		goto out_disable;

	ret = regmap_write(priv->regmap, MAX77779_I2CM_TX_CNT, tx_len);
	if (ret)
		goto out_disable;

	if (tx_len) {
		ret = max77779_i2cm_write_buf(priv, MAX77779_I2CM_TX_BUF,
					      tx_msg->buf, tx_len);
		if (ret)
			goto out_disable;
		cmd |= MAX77779_I2CM_CMD_WRITE;
	}

	ret = regmap_write(priv->regmap, MAX77779_I2CM_RX_CNT,
			   rx_len ? rx_len - 1 : 0);
	if (ret)
		goto out_disable;

	if (rx_len)
		cmd |= MAX77779_I2CM_CMD_READ;

	if (priv->irq > 0)
		reinit_completion(&priv->done);

	/* Writing CMD launches the hardware state machine. */
	ret = regmap_write(priv->regmap, MAX77779_I2CM_CMD, cmd);
	if (ret)
		goto out_disable;

	ret = max77779_i2cm_wait_done(priv, tx_len, rx_len);
	if (ret) {
		unsigned int err_status = 0;

		if (!regmap_read(priv->regmap, MAX77779_I2CM_STATUS,
				 &err_status)) {
			int dec = max77779_i2cm_decode_status(err_status);

			if (dec)
				ret = dec;
		}
		goto out_disable;
	}

	ret = regmap_read(priv->regmap, MAX77779_I2CM_STATUS, &status);
	if (ret)
		goto out_disable;

	ret = max77779_i2cm_decode_status(status);
	if (ret)
		goto out_disable;

	if (rx_len)
		ret = max77779_i2cm_read_buf(priv, MAX77779_I2CM_RX_BUF,
					     rx_msg->buf, rx_len);

out_disable:
	regmap_write(priv->regmap, MAX77779_I2CM_INTMASK,
		     MAX77779_I2CM_INTMASK_ALL);
	regmap_write(priv->regmap, MAX77779_I2CM_INT,
		     MAX77779_I2CM_INT_DONEI | MAX77779_I2CM_INT_ERRI);
	regmap_write(priv->regmap, MAX77779_I2CM_CTRL, ctrl);
out_unlock:
	mutex_unlock(&priv->lock);

	return ret ? ret : num;
}

static u32 max77779_i2cm_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm max77779_i2cm_algo = {
	.xfer = max77779_i2cm_xfer,
	.functionality = max77779_i2cm_func,
};

static const struct i2c_adapter_quirks max77779_i2cm_quirks = {
	.flags = I2C_AQ_COMB_WRITE_THEN_READ | I2C_AQ_NO_ZERO_LEN |
		 I2C_AQ_NO_REP_START,
	.max_num_msgs = 2,
	.max_write_len = MAX77779_I2CM_MAX_TX,
	.max_read_len = MAX77779_I2CM_MAX_RX,
	.max_comb_1st_msg_len = MAX77779_I2CM_MAX_TX,
	.max_comb_2nd_msg_len = MAX77779_I2CM_MAX_RX,
};

static int max77779_i2cm_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct max77779_i2cm *priv;
	u32 freq_hz = 400000;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->timeout = MAX77779_I2CM_TIMEOUT_DEFAULT;
	device_property_read_u32(dev, "clock-frequency", &freq_hz);
	priv->speed = max77779_i2cm_freq_to_speed(freq_hz);
	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;
	init_completion(&priv->done);

	priv->regmap = devm_regmap_init_spmi_ext(sdev,
						 &max77779_i2cm_regmap_cfg);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "failed to initialize SPMI regmap\n");

	ret = regmap_write(priv->regmap, MAX77779_I2CM_INTMASK,
			   MAX77779_I2CM_INTMASK_ALL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to mask interrupts\n");

	if (device_property_present(dev, "interrupts") ||
	    device_property_present(dev, "interrupts-extended")) {
		priv->irq = of_irq_get(dev->of_node, 0);
		if (priv->irq < 0)
			return dev_err_probe(dev, priv->irq,
					     "failed to get IRQ\n");
		if (priv->irq > 0) {
			ret = devm_request_threaded_irq(dev, priv->irq, NULL,
							max77779_i2cm_irq,
							IRQF_ONESHOT,
							"max77779-i2cm", priv);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to request IRQ\n");
		}
	}

	priv->adap.owner = THIS_MODULE;
	priv->adap.algo = &max77779_i2cm_algo;
	priv->adap.quirks = &max77779_i2cm_quirks;
	priv->adap.dev.parent = dev;
	priv->adap.dev.of_node = dev->of_node;
	strscpy(priv->adap.name, "max77779-i2cm", sizeof(priv->adap.name));
	i2c_set_adapdata(&priv->adap, priv);
	spmi_device_set_drvdata(sdev, priv);

	ret = i2c_add_adapter(&priv->adap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add I2C adapter\n");

	return 0;
}

static void max77779_i2cm_remove(struct spmi_device *sdev)
{
	struct max77779_i2cm *priv = spmi_device_get_drvdata(sdev);

	i2c_del_adapter(&priv->adap);
}

static const struct of_device_id max77779_i2cm_of_match[] = {
	{ .compatible = "maxim,max77779-i2cm-spmi" },
	{ .compatible = "maxim,max77779i2cm-spmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_i2cm_of_match);

static struct spmi_driver max77779_i2cm_driver = {
	.driver = {
		.name = "max77779-i2cm",
		.of_match_table = max77779_i2cm_of_match,
	},
	.probe = max77779_i2cm_probe,
	.remove = max77779_i2cm_remove,
};
module_spmi_driver(max77779_i2cm_driver);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Maxim MAX77779 SPMI-to-I2C master controller driver");
MODULE_LICENSE("GPL");
