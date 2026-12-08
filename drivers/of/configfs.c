// SPDX-License-Identifier: GPL-2.0-only
/*
 * Configfs interface for dynamic Device Tree overlays.
 */

#define pr_fmt(fmt) "OF: configfs: " fmt

#include <linux/cleanup.h>
#include <linux/configfs.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/slab.h>

struct cfs_overlay_item {
	struct config_item item;
	struct mutex lock; /* Serializes overlay apply/read/release. */
	void *dtbo;
	size_t dtbo_size;
	int ovcs_id;
};

static inline struct cfs_overlay_item *to_cfs_overlay_item(struct config_item *item)
{
	return item ? container_of(item, struct cfs_overlay_item, item) : NULL;
}

static ssize_t cfs_overlay_item_dtbo_read(struct config_item *item,
					  void *buf, size_t max_count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	guard(mutex)(&overlay->lock);
	if (!overlay->dtbo)
		return -EINVAL;

	if (buf)
		memcpy(buf, overlay->dtbo, min(max_count, overlay->dtbo_size));

	return overlay->dtbo_size;
}

static ssize_t cfs_overlay_item_dtbo_write(struct config_item *item,
					   const void *buf, size_t count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);
	void *dtbo;
	int err;

	if (!count || count > SZ_2M)
		return -EINVAL;

	guard(mutex)(&overlay->lock);
	if (overlay->ovcs_id > 0)
		return -EBUSY;

	dtbo = kmemdup(buf, count, GFP_KERNEL);
	if (!dtbo)
		return -ENOMEM;

	err = of_overlay_fdt_apply(dtbo, count, &overlay->ovcs_id, NULL);
	if (err) {
		kfree(dtbo);
		overlay->ovcs_id = 0;
		return err;
	}

	overlay->dtbo = dtbo;
	overlay->dtbo_size = count;

	return count;
}

CONFIGFS_BIN_ATTR(cfs_overlay_item_, dtbo, NULL, SZ_2M);

static struct configfs_bin_attribute *cfs_overlay_bin_attrs[] = {
	&cfs_overlay_item_attr_dtbo,
	NULL,
};

static ssize_t cfs_overlay_item_status_show(struct config_item *item, char *page)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	guard(mutex)(&overlay->lock);
	return sysfs_emit(page, "%s\n",
			  overlay->ovcs_id > 0 ? "applied" : "unapplied");
}

CONFIGFS_ATTR_RO(cfs_overlay_item_, status);

static struct configfs_attribute *cfs_overlay_attrs[] = {
	&cfs_overlay_item_attr_status,
	NULL,
};

static void cfs_overlay_release(struct config_item *item)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	if (overlay->ovcs_id > 0)
		of_overlay_remove(&overlay->ovcs_id);
	kfree(overlay->dtbo);
	mutex_destroy(&overlay->lock);
	kfree(overlay);
}

static struct configfs_item_operations cfs_overlay_item_ops = {
	.release = cfs_overlay_release,
};

static const struct config_item_type cfs_overlay_type = {
	.ct_item_ops = &cfs_overlay_item_ops,
	.ct_bin_attrs = cfs_overlay_bin_attrs,
	.ct_attrs = cfs_overlay_attrs,
	.ct_owner = THIS_MODULE,
};

static struct config_item *cfs_overlay_group_make_item(struct config_group *group,
						       const char *name)
{
	struct cfs_overlay_item *overlay;

	overlay = kzalloc_obj(*overlay);
	if (!overlay)
		return ERR_PTR(-ENOMEM);

	mutex_init(&overlay->lock);
	config_item_init_type_name(&overlay->item, name, &cfs_overlay_type);
	return &overlay->item;
}

static void cfs_overlay_group_drop_item(struct config_group *group,
					struct config_item *item)
{
	config_item_put(item);
}

static struct configfs_group_operations cfs_overlays_ops = {
	.make_item = cfs_overlay_group_make_item,
	.drop_item = cfs_overlay_group_drop_item,
};

static const struct config_item_type cfs_overlays_type = {
	.ct_group_ops = &cfs_overlays_ops,
	.ct_owner = THIS_MODULE,
};

static const struct config_item_type of_cfs_root_type = {
	.ct_owner = THIS_MODULE,
};

static struct configfs_subsystem of_cfs_subsys = {
	.su_group = {
		.cg_item = {
			.ci_namebuf = "device-tree",
			.ci_type = &of_cfs_root_type,
		},
	},
	.su_mutex = __MUTEX_INITIALIZER(of_cfs_subsys.su_mutex),
};

static struct config_group *of_cfs_overlays_group;

static int __init of_cfs_init(void)
{
	int ret;

	config_group_init(&of_cfs_subsys.su_group);
	ret = configfs_register_subsystem(&of_cfs_subsys);
	if (ret)
		return ret;

	of_cfs_overlays_group = configfs_register_default_group(&of_cfs_subsys.su_group,
								"overlays",
								&cfs_overlays_type);
	if (IS_ERR(of_cfs_overlays_group)) {
		configfs_unregister_subsystem(&of_cfs_subsys);
		return PTR_ERR(of_cfs_overlays_group);
	}

	return 0;
}
module_init(of_cfs_init);

static void __exit of_cfs_exit(void)
{
	configfs_unregister_default_group(of_cfs_overlays_group);
	configfs_unregister_subsystem(&of_cfs_subsys);
}
module_exit(of_cfs_exit);

MODULE_DESCRIPTION("Device Tree overlay configfs interface");
MODULE_LICENSE("GPL");
