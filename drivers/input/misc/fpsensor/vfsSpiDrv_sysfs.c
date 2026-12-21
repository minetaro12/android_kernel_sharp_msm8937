/* drivers/sharp/shfpsensor/shfpsensor_sysfs.c
 *
 * Copyright (c) 2014-2015, Sharp. All rights reserved.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/module.h>
#include <linux/types.h>
#include <linux/init.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/err.h>

struct class *shfpsensor_class;
EXPORT_SYMBOL_GPL(shfpsensor_class);

/*
 * Create sysfs interface
 */
static void set_shfpsensor_attr(struct device *dev, struct device_attribute *attributes[])
{
	int i;

	for (i = 0; attributes[i] != NULL; i++) {
		if ((device_create_file(dev, attributes[i])) < 0) {
			pr_err("%s: fail device_create_file(dev, attributes[%d])\n", __func__, i);
		}
	}
}

int shfpsensor_register(struct device *dev, void *drvdata, struct device_attribute *attributes[], char *name)
{
	int ret = 0;

	if (!shfpsensor_class) {
		shfpsensor_class = class_create(THIS_MODULE, "fpsensor");
		if (IS_ERR(shfpsensor_class)) {
			return PTR_ERR(shfpsensor_class);
		}
	}

	dev = device_create(shfpsensor_class, NULL, 0, drvdata, "%s", name);

	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		pr_err("%s: device_create failed![%d]\n", __func__, ret);
		return ret;
	}

	set_shfpsensor_attr(dev, attributes);

	return 0;
}
EXPORT_SYMBOL_GPL(shfpsensor_register);

void shfpsensor_unregister(struct device *dev, struct device_attribute *attributes[])
{
	int i;

	for (i = 0; attributes[i] != NULL; i++) {
		device_remove_file(dev, attributes[i]);
	}
}
EXPORT_SYMBOL_GPL(shfpsensor_unregister);

void destroy_shfpsensor_class(void)
{
	if (shfpsensor_class) {
		class_destroy(shfpsensor_class);
		shfpsensor_class = NULL;
	}
}
EXPORT_SYMBOL_GPL(destroy_shfpsensor_class);

static int __init shfpsensor_class_init(void)
{
	pr_info("%s\n", __func__);
	shfpsensor_class = class_create(THIS_MODULE, "fpsensor");

	if (IS_ERR(shfpsensor_class)) {
		pr_err("%s, create shfpsensor_class is failed.(err=%d)\n",
			__func__, IS_ERR(shfpsensor_class));
		return PTR_ERR(shfpsensor_class);
	}

	shfpsensor_class->dev_uevent = NULL;

	return 0;
}

static void __exit shfpsensor_class_exit(void)
{
	if (shfpsensor_class) {
		class_destroy(shfpsensor_class);
		shfpsensor_class = NULL;
	}
}

subsys_initcall(shfpsensor_class_init);
module_exit(shfpsensor_class_exit);

MODULE_DESCRIPTION("shfpsensor sysfs class");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("SHARP CORPORATION");
MODULE_VERSION("1.00");
