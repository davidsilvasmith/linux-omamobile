// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room MediaTek A900A timesync_eap (mediatek,timesync) and
 * /dev/gps_sync_eintcnt readiness driver for Kodiak GNSS synchronization.
 */

#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time64.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "t7xx_timesync.h"

struct t7xx_timesync_state {
	struct mutex lock; /* Serializes timesync probe and chardev lifecycle */
	struct device *dev;
	struct miscdevice miscdev;
	wait_queue_head_t wq;
	atomic_t seq;
	atomic_t eint_cnt;
	bool registered;
	bool dt_bound;
};

static struct t7xx_timesync_state t7xx_ts_state = {
	.lock = __MUTEX_INITIALIZER(t7xx_ts_state.lock),
	.wq = __WAIT_QUEUE_HEAD_INITIALIZER(t7xx_ts_state.wq),
	.seq = ATOMIC_INIT(0),
	.eint_cnt = ATOMIC_INIT(0),
};

void t7xx_timesync_fill_payload(void *buf, size_t len)
{
	struct t7xx_timesync_payload payload = {};
	struct timespec64 ts;
	u32 flags = T7XX_TIMESYNC_FLAG_VALID;
	u32 seq;

	if (!buf || len < sizeof(payload))
		return;

	ktime_get_real_ts64(&ts);
	seq = (u32)atomic_inc_return(&t7xx_ts_state.seq);
	if (READ_ONCE(t7xx_ts_state.dt_bound))
		flags |= T7XX_TIMESYNC_FLAG_DT_EAP;

	payload.tv_sec = cpu_to_le64((u64)ts.tv_sec);
	payload.tv_nsec = cpu_to_le64((u64)ts.tv_nsec);
	payload.boottime_ns = cpu_to_le64(ktime_get_boottime_ns());
	payload.seq = cpu_to_le32(seq);
	payload.flags = cpu_to_le32(flags);

	memset(buf, 0, len);
	memcpy(buf, &payload, sizeof(payload));
}

u32 t7xx_timesync_get_eint_count(void)
{
	return (u32)atomic_read(&t7xx_ts_state.eint_cnt);
}

void t7xx_timesync_record_eint(void)
{
	atomic_inc(&t7xx_ts_state.eint_cnt);
	wake_up_interruptible_all(&t7xx_ts_state.wq);
}

static int t7xx_timesync_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static ssize_t t7xx_timesync_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	u32 cnt = t7xx_timesync_get_eint_count();
	char msg[32];
	int len;

	if (*ppos > 0)
		return 0;

	len = scnprintf(msg, sizeof(msg), "%u\n", cnt);
	if (count < len)
		return -EINVAL;

	if (copy_to_user(buf, msg, len))
		return -EFAULT;

	*ppos += len;
	return len;
}

static __poll_t t7xx_timesync_poll(struct file *file, poll_table *wait)
{
	poll_wait(file, &t7xx_ts_state.wq, wait);
	return EPOLLIN | EPOLLRDNORM;
}

static const struct file_operations t7xx_timesync_fops = {
	.owner = THIS_MODULE,
	.open = t7xx_timesync_open,
	.read = t7xx_timesync_read,
	.poll = t7xx_timesync_poll,
	.llseek = noop_llseek,
};

static int t7xx_timesync_probe(struct platform_device *pdev)
{
	int ret;

	guard(mutex)(&t7xx_ts_state.lock);
	if (t7xx_ts_state.registered)
		return -EBUSY;

	t7xx_ts_state.dev = &pdev->dev;
	t7xx_ts_state.miscdev.minor = MISC_DYNAMIC_MINOR;
	t7xx_ts_state.miscdev.name = "gps_sync_eintcnt";
	t7xx_ts_state.miscdev.fops = &t7xx_timesync_fops;
	t7xx_ts_state.miscdev.mode = 0444;
	t7xx_ts_state.miscdev.parent = &pdev->dev;

	ret = misc_register(&t7xx_ts_state.miscdev);
	if (ret) {
		t7xx_ts_state.dev = NULL;
		return ret;
	}

	t7xx_ts_state.registered = true;
	WRITE_ONCE(t7xx_ts_state.dt_bound, true);
	dev_info(&pdev->dev, "timesync_eap registered /dev/%s\n",
		 t7xx_ts_state.miscdev.name);
	return 0;
}

static void t7xx_timesync_remove(struct platform_device *pdev)
{
	guard(mutex)(&t7xx_ts_state.lock);
	if (!t7xx_ts_state.registered)
		return;

	WRITE_ONCE(t7xx_ts_state.dt_bound, false);
	t7xx_ts_state.registered = false;
	misc_deregister(&t7xx_ts_state.miscdev);
	t7xx_ts_state.dev = NULL;
}

static const struct of_device_id t7xx_timesync_of_match[] = {
	{ .compatible = "mediatek,timesync" },
	{ }
};
MODULE_DEVICE_TABLE(of, t7xx_timesync_of_match);

struct platform_driver t7xx_timesync_driver = {
	.probe = t7xx_timesync_probe,
	.remove = t7xx_timesync_remove,
	.driver = {
		.name = "mtk-timesync-eap",
		.of_match_table = t7xx_timesync_of_match,
	},
};
