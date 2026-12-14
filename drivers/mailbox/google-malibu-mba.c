// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/spinlock.h>

#define MALIBU_MBA_KICK			0x00
#define MALIBU_MBA_IRQ_CONTROL		0x04
#define MALIBU_MBA_IRQ_STATUS		0x08
#define MALIBU_MBA_OUTSTANDING		0x10
#define MALIBU_MBA_STORAGE_WORDS	0x34
#define MALIBU_MBA_FRAME_BASE		0x100

#define MALIBU_MBA_RX_IRQ		BIT(0)
#define MALIBU_MBA_TX_IRQ		BIT(8)
#define MALIBU_MBA_IRQ_ENABLE_MASK	0x01010100
#define MALIBU_MBA_FRAME_WORDS		4
#define MALIBU_MBA_RESET_FRAME		0x100

struct malibu_mba {
	void __iomem *base;
	struct mbox_controller controller;
	struct mbox_chan channel;
	struct notifier_block restart_nb;
	spinlock_t lock; /* Serialize queue cursors and IRQ control. */
	unsigned int slots;
	unsigned int tx_slot;
	unsigned int rx_slot;
	int irq;
	bool started;
	bool used;
	bool tx_pending;
	bool tx_reset;
	bool irq_disabled;
};

static void __iomem *malibu_mba_slot(struct malibu_mba *mba, unsigned int slot)
{
	return mba->base + MALIBU_MBA_FRAME_BASE + slot * MALIBU_MBA_FRAME_WORDS * sizeof(u32);
}

static void malibu_mba_complete_tx(struct malibu_mba *mba)
{
	if (mba->tx_reset) {
		mba->rx_slot = 0;
		mba->tx_slot = 0;
	}
	mba->tx_pending = false;
	mba->tx_reset = false;
}

static int malibu_mba_send(struct mbox_chan *chan, void *data)
{
	struct malibu_mba *mba = chan->con_priv;
	const u32 *words = data;
	void __iomem *slot;
	unsigned int i;

	if (!words)
		return -EINVAL;

	guard(spinlock_irqsave)(&mba->lock);
	if (!mba->started || mba->tx_pending)
		return -EBUSY;

	slot = malibu_mba_slot(mba, mba->tx_slot);
	for (i = 0; i < MALIBU_MBA_FRAME_WORDS; i++)
		writel(words[i], slot + i * sizeof(u32));
	mba->tx_reset = mba->tx_slot == 0 && words[0] == MALIBU_MBA_RESET_FRAME;
	mba->tx_slot = (mba->tx_slot + 1) % mba->slots;
	mba->tx_pending = true;
	mba->used = true;
	writel(1, mba->base + MALIBU_MBA_KICK);
	return 0;
}

static void malibu_mba_tx_irq(struct malibu_mba *mba)
{
	scoped_guard(spinlock_irqsave, &mba->lock) {
		if (!mba->started)
			return;
		if (readl(mba->base + MALIBU_MBA_IRQ_STATUS) & MALIBU_MBA_TX_IRQ)
			writel(MALIBU_MBA_TX_IRQ, mba->base + MALIBU_MBA_IRQ_STATUS);
		if (!mba->tx_pending || readl(mba->base + MALIBU_MBA_OUTSTANDING))
			return;
		malibu_mba_complete_tx(mba);
	}

	/* Mailbox core can submit the next frame from the completion. */
	mbox_chan_txdone(&mba->channel, 0);
}

static bool malibu_mba_pop_rx(struct malibu_mba *mba,
			      u32 words[MALIBU_MBA_FRAME_WORDS])
{
	void __iomem *slot;
	u32 status;
	unsigned int i;

	guard(spinlock_irqsave)(&mba->lock);
	if (!mba->started)
		return false;
	status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
	if (!(status & MALIBU_MBA_RX_IRQ))
		return false;

	slot = malibu_mba_slot(mba, mba->rx_slot);
	for (i = 0; i < MALIBU_MBA_FRAME_WORDS; i++)
		words[i] = readl(slot + i * sizeof(u32));
	mba->rx_slot = (mba->rx_slot + 1) % mba->slots;
	mba->used = true;
	writel(MALIBU_MBA_RX_IRQ, mba->base + MALIBU_MBA_IRQ_STATUS);
	readl(mba->base + MALIBU_MBA_IRQ_STATUS);
	return true;
}

static void malibu_mba_drain_rx(struct malibu_mba *mba)
{
	u32 words[MALIBU_MBA_FRAME_WORDS];
	unsigned int i;

	for (i = 0; i < mba->slots; i++) {
		if (!malibu_mba_pop_rx(mba, words))
			break;
		mbox_chan_received_data(&mba->channel, words);
	}
}

static irqreturn_t malibu_mba_irq(int irq, void *data)
{
	struct malibu_mba *mba = data;
	u32 status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);

	if (!(status & (MALIBU_MBA_RX_IRQ | MALIBU_MBA_TX_IRQ)))
		return IRQ_NONE;
	if (status & MALIBU_MBA_TX_IRQ)
		malibu_mba_tx_irq(mba);
	if (status & MALIBU_MBA_RX_IRQ)
		malibu_mba_drain_rx(mba);
	return IRQ_HANDLED;
}

static int malibu_mba_startup(struct mbox_chan *chan)
{
	struct malibu_mba *mba = chan->con_priv;
	bool need_enable = false;
	u32 config;
	u32 outstanding, status;
	bool used;

	/* The mailbox core's blocking timeout cannot cancel a hardware send. */
	if (chan->cl->tx_block)
		return -EOPNOTSUPP;

	scoped_guard(spinlock_irqsave, &mba->lock) {
		status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
		outstanding = readl(mba->base + MALIBU_MBA_OUTSTANDING);
		used = mba->used;
		/* A used queue has no verified protocol for a new client's starting slot. */
		if (used || outstanding || (status & MALIBU_MBA_RX_IRQ))
			goto busy;
		writel(MALIBU_MBA_TX_IRQ, mba->base + MALIBU_MBA_IRQ_STATUS);
		config = readl(mba->base + MALIBU_MBA_IRQ_CONTROL);
		writel(config | MALIBU_MBA_IRQ_ENABLE_MASK, mba->base + MALIBU_MBA_IRQ_CONTROL);
		mba->started = true;
		if (mba->irq_disabled) {
			mba->irq_disabled = false;
			need_enable = true;
		}
	}

	if (need_enable)
		enable_irq(mba->irq);
	return 0;

busy:
	dev_warn(mba->controller.dev,
		 "mailbox startup rejected: used=%u outstanding=%#x irq_status=%#x\n",
		 used, outstanding, status);
	return -EBUSY;
}

static void malibu_mba_shutdown(struct mbox_chan *chan)
{
	struct malibu_mba *mba = chan->con_priv;
	bool need_disable = false;
	u32 config;

	scoped_guard(spinlock_irqsave, &mba->lock) {
		mba->started = false;
		config = readl(mba->base + MALIBU_MBA_IRQ_CONTROL);
		writel(config & ~MALIBU_MBA_IRQ_ENABLE_MASK, mba->base + MALIBU_MBA_IRQ_CONTROL);
		readl(mba->base + MALIBU_MBA_IRQ_CONTROL);
		if (!mba->irq_disabled) {
			mba->irq_disabled = true;
			need_disable = true;
		}
	}

	if (need_disable)
		disable_irq(mba->irq);
}

static bool malibu_mba_peek_data(struct mbox_chan *chan)
{
	struct malibu_mba *mba = chan->con_priv;

	guard(spinlock_irqsave)(&mba->lock);
	return mba->started &&
	       (readl(mba->base + MALIBU_MBA_IRQ_STATUS) & MALIBU_MBA_RX_IRQ);
}

static const struct mbox_chan_ops malibu_mba_ops = {
	.send_data = malibu_mba_send,
	.startup = malibu_mba_startup,
	.shutdown = malibu_mba_shutdown,
	.peek_data = malibu_mba_peek_data,
};

static struct platform_driver malibu_mba_driver;

u32 malibu_mba_poll_and_outstanding(struct mbox_chan *chan)
{
	struct malibu_mba *mba;
	u32 status, out;

	if (!chan || !chan->mbox || !chan->mbox->dev ||
	    chan->mbox->dev->driver != &malibu_mba_driver.driver)
		return 0;

	mba = chan->con_priv;
	if (!mba)
		return 0;

	malibu_mba_tx_irq(mba);
	malibu_mba_drain_rx(mba);

	guard(spinlock_irqsave)(&mba->lock);
	out = readl(mba->base + MALIBU_MBA_OUTSTANDING);
	status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
	return out | (mba->tx_pending ? BIT(31) : 0) |
	       ((status & MALIBU_MBA_RX_IRQ) ? BIT(30) : 0);
}
EXPORT_SYMBOL_GPL(malibu_mba_poll_and_outstanding);

static void malibu_mba_quiesce_hw_locked(struct malibu_mba *mba)
{
	unsigned int i;
	u32 status;

	for (i = 0; i < 2500; i++) {
		status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
		if (status & MALIBU_MBA_TX_IRQ)
			writel(MALIBU_MBA_TX_IRQ, mba->base + MALIBU_MBA_IRQ_STATUS);
		if (!readl(mba->base + MALIBU_MBA_OUTSTANDING))
			break;
		udelay(100);
	}

	for (i = 0; i < mba->slots; i++) {
		status = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
		if (!(status & MALIBU_MBA_RX_IRQ))
			break;
		mba->rx_slot = (mba->rx_slot + 1) % mba->slots;
		writel(MALIBU_MBA_RX_IRQ, mba->base + MALIBU_MBA_IRQ_STATUS);
		readl(mba->base + MALIBU_MBA_IRQ_STATUS);
	}

	writel(MALIBU_MBA_RX_IRQ | MALIBU_MBA_TX_IRQ,
	       mba->base + MALIBU_MBA_IRQ_STATUS);
	readl(mba->base + MALIBU_MBA_IRQ_STATUS);
}

static void malibu_mba_quiesce_hw(struct malibu_mba *mba, bool atomic_ctx)
{
	bool need_disable = false;
	bool locked;
	unsigned long flags = 0;
	u32 config;

	if (atomic_ctx) {
		locked = spin_trylock_irqsave(&mba->lock, flags);
		if (!locked) {
			dev_warn(mba->controller.dev,
				 "mailbox restart could not lock queue for quiesce\n");
			return;
		}
	} else {
		spin_lock_irqsave(&mba->lock, flags);
	}

	mba->started = false;
	config = readl(mba->base + MALIBU_MBA_IRQ_CONTROL);
	writel(config & ~MALIBU_MBA_IRQ_ENABLE_MASK,
	       mba->base + MALIBU_MBA_IRQ_CONTROL);
	readl(mba->base + MALIBU_MBA_IRQ_CONTROL);
	if (!atomic_ctx && !mba->irq_disabled) {
		mba->irq_disabled = true;
		need_disable = true;
	}
	spin_unlock_irqrestore(&mba->lock, flags);

	if (need_disable)
		disable_irq(mba->irq);

	if (atomic_ctx) {
		locked = spin_trylock_irqsave(&mba->lock, flags);
		if (!locked) {
			dev_warn(mba->controller.dev,
				 "mailbox restart skipped RX drain: queue is busy\n");
			return;
		}
	} else {
		spin_lock_irqsave(&mba->lock, flags);
	}

	malibu_mba_quiesce_hw_locked(mba);
	spin_unlock_irqrestore(&mba->lock, flags);
}

static int malibu_mba_restart_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct malibu_mba *mba = container_of(nb, struct malibu_mba, restart_nb);

	malibu_mba_quiesce_hw(mba, true);
	return NOTIFY_DONE;
}

static void malibu_mba_unregister_restart(void *data)
{
	unregister_restart_handler(data);
}

static void malibu_mba_platform_shutdown(struct platform_device *pdev)
{
	struct malibu_mba *mba = platform_get_drvdata(pdev);

	if (mba)
		malibu_mba_quiesce_hw(mba, irqs_disabled());
}

static int malibu_mba_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct malibu_mba *mba;
	u32 pending, words;
	int ret;

	mba = devm_kzalloc(dev, sizeof(*mba), GFP_KERNEL);
	if (!mba)
		return -ENOMEM;
	mba->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mba->base))
		return PTR_ERR(mba->base);
	if (resource_size(res) < MALIBU_MBA_FRAME_BASE + MALIBU_MBA_FRAME_WORDS * sizeof(u32))
		return dev_err_probe(dev, -EINVAL, "mailbox window is too small\n");

	words = readl(mba->base + MALIBU_MBA_STORAGE_WORDS);
	if (words < MALIBU_MBA_FRAME_WORDS || words % MALIBU_MBA_FRAME_WORDS ||
	    words > (resource_size(res) - MALIBU_MBA_FRAME_BASE) / sizeof(u32))
		return dev_err_probe(dev, -EINVAL, "invalid mailbox frame storage\n");
	mba->slots = words / MALIBU_MBA_FRAME_WORDS;
	spin_lock_init(&mba->lock);

	mba->irq = platform_get_irq(pdev, 0);
	if (mba->irq < 0)
		return mba->irq;
	/* Match the firmware handoff before the queue is available to clients. */
	pending = readl(mba->base + MALIBU_MBA_IRQ_STATUS);
	pending &= MALIBU_MBA_RX_IRQ | MALIBU_MBA_TX_IRQ;
	if (pending) {
		writel(pending, mba->base + MALIBU_MBA_IRQ_STATUS);
		dev_info(dev, "mailbox probe acknowledged IRQ status %#x\n", pending);
	}

	mba->irq_disabled = true;
	ret = devm_request_irq(dev, mba->irq, malibu_mba_irq,
			       IRQF_NO_AUTOEN | IRQF_NO_SUSPEND, dev_name(dev), mba);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request mailbox IRQ\n");

	platform_set_drvdata(pdev, mba);
	mba->restart_nb.notifier_call = malibu_mba_restart_notify;
	mba->restart_nb.priority = SYS_OFF_PRIO_FIRMWARE;
	ret = register_restart_handler(&mba->restart_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register MBA restart handler\n");
	ret = devm_add_action_or_reset(dev, malibu_mba_unregister_restart,
				       &mba->restart_nb);
	if (ret)
		return ret;

	mba->channel.con_priv = mba;
	mba->controller.dev = dev;
	mba->controller.ops = &malibu_mba_ops;
	mba->controller.chans = &mba->channel;
	mba->controller.num_chans = 1;
	mba->controller.txdone_irq = true;
	return devm_mbox_controller_register(dev, &mba->controller);
}

static const struct of_device_id malibu_mba_of_match[] = {
	{ .compatible = "google,malibu-mba-v3-queue" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_mba_of_match);

static struct platform_driver malibu_mba_driver = {
	.probe = malibu_mba_probe,
	.shutdown = malibu_mba_platform_shutdown,
	.driver = {
		.name = "google-malibu-mba",
		.of_match_table = malibu_mba_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(malibu_mba_driver);

MODULE_DESCRIPTION("Google Malibu MBA v3 queued mailbox");
MODULE_LICENSE("GPL");
