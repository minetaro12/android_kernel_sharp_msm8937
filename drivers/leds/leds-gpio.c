/*
 * LEDs driver for GPIOs
 *
 * Copyright (C) 2007 8D Technologies inc.
 * Raphael Assenat <raph@8d.com>
 * Copyright (C) 2008 Freescale Semiconductor, Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 */
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>


#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
#include <linux/qpnp/pin.h>
#include <linux/pwm.h>
#include <linux/qpnp/pwm.h>

#define DEFAULT_PAUSE_HI_MS (131)
#define DEFAULT_PAUSE_LO_MS (4869)
#define PAUSE_HILO_MIN      ((unsigned int)(1))
#define PAUSE_HILO_MAX      ((unsigned int)(10000))

enum gpio_led_status {
	GPIO_LED_STAT_OFF,
	GPIO_LED_STAT_LIGHT,
	GPIO_LED_STAT_BLINK,
	GPIO_LED_STAT_INVALID,
};

struct gpio_led_shared_data {
	enum gpio_led_status stat;
	int pwm_gpio;
	unsigned int pause_hi;
	unsigned int pause_lo;
	struct pwm_device *pwmdev;
};

#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
struct gpio_led_data {
	struct led_classdev cdev;
	unsigned gpio;
	struct work_struct work;
	u8 new_level;
	u8 can_sleep;
	u8 active_low;
	u8 blinking;
	int (*platform_gpio_blink_set)(unsigned gpio, int state,
			unsigned long *delay_on, unsigned long *delay_off);
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	struct gpio_led_shared_data *led_shared_data;
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
};

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
static const struct qpnp_pin_cfg gpio_pwm_pin_cfg_pwm = {
	.mode         = QPNP_PIN_MODE_DIG_OUT,
	.output_type  = QPNP_PIN_OUT_BUF_CMOS,
	.invert       = QPNP_PIN_INVERT_DISABLE,
	.pull         = QPNP_PIN_GPIO_PULL_NO,
	.vin_sel      = QPNP_PIN_VIN0,
	.out_strength = QPNP_PIN_OUT_STRENGTH_MED,
	.src_sel      = QPNP_PIN_SEL_FUNC_1,
	.master_en    = QPNP_PIN_MASTER_ENABLE,
	.aout_ref     = 0,
	.ain_route    = 0,
	.cs_out       = 0,
};

static const struct qpnp_pin_cfg gpio_pwm_pin_cfg_high = {
	.mode         = QPNP_PIN_MODE_DIG_OUT,
	.output_type  = QPNP_PIN_OUT_BUF_CMOS,
	.invert       = QPNP_PIN_INVERT_DISABLE,
	.pull         = QPNP_PIN_GPIO_PULL_NO,
	.vin_sel      = QPNP_PIN_VIN0,
	.out_strength = QPNP_PIN_OUT_STRENGTH_MED,
	.src_sel      = QPNP_PIN_SEL_FUNC_CONSTANT,
	.master_en    = QPNP_PIN_MASTER_ENABLE,
	.aout_ref     = 0,
	.ain_route    = 0,
	.cs_out       = 0,
};

static const struct qpnp_pin_cfg gpio_pwm_pin_cfg_low = {
	.mode         = QPNP_PIN_MODE_DIG_OUT,
	.output_type  = QPNP_PIN_OUT_BUF_CMOS,
	.invert       = QPNP_PIN_INVERT_DISABLE,
	.pull         = QPNP_PIN_GPIO_PULL_NO,
	.vin_sel      = QPNP_PIN_VIN0,
	.out_strength = QPNP_PIN_OUT_STRENGTH_MED,
	.src_sel      = QPNP_PIN_SEL_FUNC_CONSTANT,
	.master_en    = QPNP_PIN_MASTER_ENABLE,
	.aout_ref     = 0,
	.ain_route    = 0,
	.cs_out       = 0,
};

struct gpio_leds_priv;
static struct gpio_leds_priv *gpio_led_get_priv(struct gpio_led_data *led_dat);
static int gpio_led_light_count(struct gpio_leds_priv *priv);
static void gpio_led_set_level_all(struct gpio_leds_priv *priv, int level);

static void gpio_led_collect_pause_value(unsigned int *value)
{
	*value = min(*value, PAUSE_HILO_MAX);
	*value = max(*value, PAUSE_HILO_MIN);
}

static void gpio_led_pwm_pulse(struct gpio_led_shared_data *led_shared_dat
									, int enable)
{
	int rc = 0;
	int duty_us = 0, period_us=0;
	struct pwm_device *pwmdev = NULL;
	pr_debug("%s: called enable=%d\n", __func__, enable);
	pwmdev = led_shared_dat->pwmdev;

	if (IS_ERR_OR_NULL(pwmdev)) {
		pr_err("%s: pwm not configured\n", __func__);
		return;
	}

	if (enable) {
		rc = qpnp_pin_config(led_shared_dat->pwm_gpio,
			(struct qpnp_pin_cfg*)&gpio_pwm_pin_cfg_pwm);
		if (rc) {
			pr_err("%s: failed to pin_config rc=%d\n",
				__func__, rc);
			return;
		}

		duty_us = led_shared_dat->pause_hi * 1000;
		period_us = (led_shared_dat->pause_hi + led_shared_dat->pause_lo) * 1000;
		pr_debug("%s: config_us duty=%d, period_us=%d\n", __func__,
			duty_us, period_us);
		rc = pwm_config_us(led_shared_dat->pwmdev, duty_us, period_us);
		if (rc) {
			pr_err("%s: failed to pwm_config_us rc=%d\n",
				__func__, rc);
			return;
		}

		rc = pwm_enable(pwmdev);
		if (rc) {
			pr_err("%s: failed to pwm_enable rc=%d\n",
				__func__, rc);
			return;
		}
	} else {
		pwm_disable(pwmdev);
	}
}


static void gpio_led_pwm_high(struct gpio_led_shared_data *led_shared_dat)
{
	int ret = 0;
	pr_debug("%s: called\n", __func__);
	ret = qpnp_pin_config(led_shared_dat->pwm_gpio,
		(struct qpnp_pin_cfg*)&gpio_pwm_pin_cfg_high);
	if (ret) {
		pr_err("%s: failed to pin_config(high) ret=%d\n", __func__, ret);
		return;
	}
	if (gpio_is_valid(led_shared_dat->pwm_gpio)) {
		gpio_set_value(led_shared_dat->pwm_gpio, 1);
	} else {
		pr_err("%s: pwm_gpio not configured\n", __func__);
	}
}


static void gpio_led_pwm_low(struct gpio_led_shared_data *led_shared_dat)
{
	int ret = 0;
	pr_debug("%s: called\n",  __func__);
	if (!gpio_is_valid(led_shared_dat->pwm_gpio)) {
		pr_err("%s: pwm_gpio not configured\n", __func__);
		return;
	}

	gpio_set_value(led_shared_dat->pwm_gpio, 0);
	ret = qpnp_pin_config(led_shared_dat->pwm_gpio,
		(struct qpnp_pin_cfg*)&gpio_pwm_pin_cfg_low);
	if (ret) {
		pr_err("%s: failed to pin_config(low) ret=%d\n", __func__, ret);
	}
}

static void gpio_led_light_set(struct gpio_led_data *led_dat, int level)
{
	struct gpio_led_shared_data *led_shared_dat = led_dat->led_shared_data;
	struct gpio_leds_priv *priv = gpio_led_get_priv(led_dat);

	pr_debug("%s: begin stat = %d, level = %d\n", __func__, led_shared_dat->stat, level);
	if (led_shared_dat->stat == GPIO_LED_STAT_BLINK) {
		if (level) {
			pr_debug("%s: stop blink\n", __func__);
			gpio_led_pwm_pulse(led_shared_dat, false);
			gpio_led_pwm_low(led_shared_dat);
			gpio_led_set_level_all(priv, 0);
			led_shared_dat->stat = GPIO_LED_STAT_OFF;
		} else {
			pr_debug("%s: don't stop blink\n", __func__);
			return;
		}
	}

	if (led_shared_dat->stat == GPIO_LED_STAT_OFF) {
		if (level) {
			pr_debug("%s:LED light up(first)\n", __func__);
			gpio_set_value(led_dat->gpio, level);
			gpio_led_pwm_high(led_shared_dat);
			led_dat->new_level = level;
			led_shared_dat->stat = GPIO_LED_STAT_LIGHT;
		}
	} else /*(led_shared_dat->stat == GPIO_LED_STAT_LIGHT)*/{
		if (level) {/* light up */
			if (led_dat->new_level != level) {
				pr_debug("%s:LED light up\n", __func__);
				gpio_set_value(led_dat->gpio, level);
				led_dat->new_level = level;
			}
		} else { /* turn-off */
			if (led_dat->new_level != level) {
				gpio_set_value(led_dat->gpio, level);
				led_dat->new_level = level;
				if (gpio_led_light_count(priv) == 0) {
					pr_debug("%s:LED turn-off(last)\n", __func__);
					gpio_led_pwm_low(led_shared_dat);
					led_shared_dat->stat = GPIO_LED_STAT_OFF;
				} else {
					pr_debug("%s:LED turn-off\n", __func__);
				}
			}
		}
	}
	pr_debug("%s: end stat = %d\n", __func__, led_shared_dat->stat);
}

static void gpio_led_blink_set(struct gpio_led_data *led_dat,
	unsigned int level)
{
	struct gpio_led_shared_data *led_shared_dat = led_dat->led_shared_data;
	struct gpio_leds_priv *priv = gpio_led_get_priv(led_dat);

	pr_debug("%s: begin stat = %d, level = %d\n", __func__, led_shared_dat->stat, level);
	if (led_shared_dat->stat == GPIO_LED_STAT_LIGHT) {
		if (level) {
			pr_debug("%s: stop light\n", __func__);
			gpio_led_pwm_low(led_shared_dat);
			gpio_led_set_level_all(priv, 0);
			led_shared_dat->stat = GPIO_LED_STAT_OFF;
		} else {
			pr_debug("%s: don't stop light\n", __func__);
			return;
		}
	}

	if (led_shared_dat->stat == GPIO_LED_STAT_OFF) {
		if (level) {/* blink start */
			pr_debug("%s:LED blink start(first)\n", __func__);
			gpio_set_value(led_dat->gpio, level);
			gpio_led_pwm_pulse(led_shared_dat, true);
			led_dat->new_level = level;
			led_shared_dat->stat = GPIO_LED_STAT_BLINK;
		}
	} else /*(led_shared_dat->stat = GPIO_LED_STAT_BLINK)*/{
		if (level) {/* light up */
			if (led_dat->new_level != level) {
				pr_debug("%s:LED light up\n", __func__);
				gpio_set_value(led_dat->gpio, level);
				led_dat->new_level = level;
			}

		} else { /* turn-off */
			if (led_dat->new_level != level) {
				gpio_set_value(led_dat->gpio, level);
				led_dat->new_level = level;

				if (gpio_led_light_count(priv) == 0) {
					pr_debug("%s:LED turn-off(last)\n", __func__);
					gpio_led_pwm_pulse(led_shared_dat, false);
					gpio_led_pwm_low(led_shared_dat);
					led_shared_dat->stat = GPIO_LED_STAT_OFF;
				} else {
					pr_debug("%s:LED turn-off\n", __func__);
				}
			}
		}
	}

	pr_debug("%s: end stat = %d\n", __func__, led_shared_dat->stat);
}
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */

static void gpio_led_work(struct work_struct *work)
{
	struct gpio_led_data *led_dat =
		container_of(work, struct gpio_led_data, work);

	if (led_dat->blinking) {
		led_dat->platform_gpio_blink_set(led_dat->gpio,
						 led_dat->new_level,
						 NULL, NULL);
		led_dat->blinking = 0;
	} else
		gpio_set_value_cansleep(led_dat->gpio, led_dat->new_level);
}

static void gpio_led_set(struct led_classdev *led_cdev,
	enum led_brightness value)
{
	struct gpio_led_data *led_dat =
		container_of(led_cdev, struct gpio_led_data, cdev);
	int level;

	if (value == LED_OFF)
		level = 0;
	else
		level = 1;

#ifndef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	if (led_dat->active_low)
		level = !level;

	/* Setting GPIOs with I2C/etc requires a task context, and we don't
	 * seem to have a reliable way to know if we're already in one; so
	 * let's just assume the worst.
	 */
	if (led_dat->can_sleep) {
		led_dat->new_level = level;
		schedule_work(&led_dat->work);
	} else {
		if (led_dat->blinking) {
			led_dat->platform_gpio_blink_set(led_dat->gpio, level,
							 NULL, NULL);
			led_dat->blinking = 0;
		} else
			gpio_set_value(led_dat->gpio, level);
	}
#else
	gpio_led_light_set(led_dat, level);
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
}

static int gpio_blink_set(struct led_classdev *led_cdev,
	unsigned long *delay_on, unsigned long *delay_off)
{
	struct gpio_led_data *led_dat =
		container_of(led_cdev, struct gpio_led_data, cdev);

	led_dat->blinking = 1;
	return led_dat->platform_gpio_blink_set(led_dat->gpio, GPIO_LED_BLINK,
						delay_on, delay_off);
}

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
static int gpio_pwm_blink_set(struct led_classdev *led_cdev,
	unsigned int value)
{
	int level = 0;
	struct gpio_led_data *led_dat =
		container_of(led_cdev, struct gpio_led_data, cdev);

	level = value ? 1 : 0;
	gpio_led_blink_set(led_dat, level);
	return 0;
}

static ssize_t gpio_led_blink_store(struct device *dev,
	struct device_attribute *attr,
	const char *buf, size_t count)
{
	unsigned int data = 0;
	ssize_t ret = -EINVAL;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);

	pr_debug("%s count=%zu\n", __func__, count);

	ret = kstrtouint(buf, 10, &data);
	if (ret) {
		return ret;
	}

	pr_debug("%s param=%u\n", __func__, data);

	gpio_pwm_blink_set(led_cdev, data);
	return count;
}

static ssize_t gpio_led_blink_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	int blinking = 0;
	struct gpio_led_data *led;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	led = container_of(led_cdev, struct gpio_led_data, cdev);
	blinking = (led->led_shared_data->stat == GPIO_LED_STAT_BLINK)
				&& led->new_level;

	return snprintf(buf, PAGE_SIZE, "%d\n", blinking);
}

static ssize_t gpio_led_pause_lo_store(struct device *dev,
	struct device_attribute *attr,
	const char *buf, size_t count)
{
	unsigned int data = 0;
	ssize_t ret = -EINVAL;
	struct gpio_led_data *led;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);

	pr_debug("%s count=%zu\n", __func__, count);

	ret = kstrtouint(buf, 10, &data);
	if (ret) {
		return ret;
	}

	led = container_of(led_cdev, struct gpio_led_data, cdev);

	pr_debug("%s param=%u\n", __func__, data);
	gpio_led_collect_pause_value(&data);
	led->led_shared_data->pause_lo = data;

	return count;
}

static ssize_t gpio_led_pause_lo_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gpio_led_data *led;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	led = container_of(led_cdev, struct gpio_led_data, cdev);

	return snprintf(buf, PAGE_SIZE, "%d\n", led->led_shared_data->pause_lo);
}

static ssize_t gpio_led_pause_hi_store(struct device *dev,
	struct device_attribute *attr,
	const char *buf, size_t count)
{
	unsigned int data = 0;
	ssize_t ret = -EINVAL;
	struct gpio_led_data *led;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);

	pr_debug("%s count=%zu\n", __func__, count);

	ret = kstrtouint(buf, 10, &data);
	if (ret) {
		return ret;
	}

	led = container_of(led_cdev, struct gpio_led_data, cdev);

	pr_debug("%s param=%u\n", __func__, data);
	gpio_led_collect_pause_value(&data);
	led->led_shared_data->pause_hi = data;

	return count;
}

static ssize_t gpio_led_pause_hi_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct gpio_led_data *led;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	led = container_of(led_cdev, struct gpio_led_data, cdev);

	return snprintf(buf, PAGE_SIZE, "%d\n", led->led_shared_data->pause_hi);
}

static DEVICE_ATTR(blink, 0664, gpio_led_blink_show, gpio_led_blink_store);
static DEVICE_ATTR(pause_lo, 0664, gpio_led_pause_lo_show, gpio_led_pause_lo_store);
static DEVICE_ATTR(pause_hi, 0664, gpio_led_pause_hi_show, gpio_led_pause_hi_store);

static struct attribute *blink_attrs[] = {
	&dev_attr_blink.attr,
	&dev_attr_pause_lo.attr,
	&dev_attr_pause_hi.attr,
	NULL
};

static const struct attribute_group blink_attr_group = {
	.attrs = blink_attrs,
};
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */

static int create_gpio_led(const struct gpio_led *template,
#ifndef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	struct gpio_led_data *led_dat, struct device *parent,
#else
	struct gpio_led_data *led_dat,
	struct gpio_led_shared_data *led_shared_dat,
	struct device *parent,
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	int (*blink_set)(unsigned, int, unsigned long *, unsigned long *))
{
	int ret, state;

	led_dat->gpio = -1;

	/* skip leds that aren't available */
	if (!gpio_is_valid(template->gpio)) {
		dev_info(parent, "Skipping unavailable LED gpio %d (%s)\n",
				template->gpio, template->name);
		return 0;
	}

	ret = devm_gpio_request(parent, template->gpio, template->name);
	if (ret < 0)
		return ret;

	led_dat->cdev.name = template->name;
	led_dat->cdev.default_trigger = template->default_trigger;
	led_dat->gpio = template->gpio;
	led_dat->can_sleep = gpio_cansleep(template->gpio);
	led_dat->active_low = template->active_low;
	led_dat->blinking = 0;
	if (blink_set) {
		led_dat->platform_gpio_blink_set = blink_set;
		led_dat->cdev.blink_set = gpio_blink_set;
	}
	led_dat->cdev.brightness_set = gpio_led_set;
	if (template->default_state == LEDS_GPIO_DEFSTATE_KEEP)
		state = !!gpio_get_value_cansleep(led_dat->gpio) ^ led_dat->active_low;
	else
		state = (template->default_state == LEDS_GPIO_DEFSTATE_ON);
	led_dat->cdev.brightness = state ? LED_FULL : LED_OFF;
	if (!template->retain_state_suspended)
		led_dat->cdev.flags |= LED_CORE_SUSPENDRESUME;

	ret = gpio_direction_output(led_dat->gpio, led_dat->active_low ^ state);
	if (ret < 0)
		return ret;

	INIT_WORK(&led_dat->work, gpio_led_work);

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	led_dat->led_shared_data = led_shared_dat;
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	ret = led_classdev_register(parent, &led_dat->cdev);
	if (ret < 0)
		return ret;

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	ret = sysfs_create_group(&led_dat->cdev.dev->kobj,
			 						&blink_attr_group);
	if (ret < 0) {
		pr_err("%s: failed to sysfs_create_group(blink)\n", __func__);
		return ret;
	}
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	return 0;
}

static void delete_gpio_led(struct gpio_led_data *led)
{
	if (!gpio_is_valid(led->gpio))
		return;
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	sysfs_remove_group(&led->cdev.dev->kobj,
			 						&blink_attr_group);
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	led_classdev_unregister(&led->cdev);
	cancel_work_sync(&led->work);
}

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
static void create_gpio_led_shared_data(struct platform_device *pdev,
								struct gpio_led_shared_data *led_shared_dat)
{
	int ret = 0;

	led_shared_dat->pwm_gpio = of_get_named_gpio(pdev->dev.of_node,
		"pwm_gpio", 0);
	if (!gpio_is_valid(led_shared_dat->pwm_gpio)) {
		led_shared_dat->pwm_gpio = -1;
	} else {
		ret = devm_gpio_request(&pdev->dev,
			led_shared_dat->pwm_gpio, "led_pwm_gpio");
		if (ret < 0) {
			pr_err("%s: failed to gpio_request(led_pwm_gpio(%d))\n",
				__func__, led_shared_dat->pwm_gpio);
			led_shared_dat->pwm_gpio = -1;
		}
	}
	ret = of_property_read_u32(pdev->dev.of_node,
		"default-pause-hi-ms", &led_shared_dat->pause_hi);
	if (ret) {
		led_shared_dat->pause_hi = DEFAULT_PAUSE_HI_MS;
	}
	gpio_led_collect_pause_value(&led_shared_dat->pause_hi);

	ret = of_property_read_u32(pdev->dev.of_node,
		"default-pause-lo-ms", &led_shared_dat->pause_lo);
	if (ret) {
		led_shared_dat->pause_lo = DEFAULT_PAUSE_LO_MS;
	}
	gpio_led_collect_pause_value(&led_shared_dat->pause_lo);

	led_shared_dat->pwmdev
		= devm_pwm_get(&pdev->dev, NULL);
	if (IS_ERR_OR_NULL(led_shared_dat->pwmdev)) {
		pr_err("%s: failed to pwm_get\n", __func__);
		led_shared_dat->pwmdev = NULL;
	}
	pr_debug("%s: pwm_gpio = %d, pause_hi/lo = %d/%d pwmdev=%p\n", __func__,
		led_shared_dat->pwm_gpio, led_shared_dat->pause_hi,
		led_shared_dat->pause_lo,
		led_shared_dat->pwmdev);
}
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */

struct gpio_leds_priv {
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	struct gpio_led_shared_data led_shared_data;
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	int num_leds;
	struct gpio_led_data leds[];
};

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
static struct gpio_leds_priv *gpio_led_get_priv(struct gpio_led_data *led_dat)
{
	struct gpio_led_shared_data *led_shared_dat = led_dat->led_shared_data;
	struct gpio_leds_priv *priv = container_of(led_shared_dat,
										struct gpio_leds_priv, led_shared_data);
	return priv;
}


static int gpio_led_light_count(struct gpio_leds_priv *priv)
{
	int i = 0;
	int count = 0;
	for (i = 0; i < priv->num_leds; i++) {
		if (priv->leds[i].new_level != 0) {
			count++;
		}
	}
	return count;
}

static void gpio_led_set_level_all(struct gpio_leds_priv *priv, int level)
{
	int i = 0;
	for (i = 0; i < priv->num_leds; i++) {
		if (priv->leds[i].new_level != level) {
			pr_debug("%s: set_value(%d) to led_dat[%d].gpio\n", __func__,
						level, i);
			priv->leds[i].new_level = level;
			gpio_set_value(priv->leds[i].gpio, priv->leds[i].new_level);
		}
	}
}
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */

static inline int sizeof_gpio_leds_priv(int num_leds)
{
	return sizeof(struct gpio_leds_priv) +
		(sizeof(struct gpio_led_data) * num_leds);
}

/* Code to create from OpenFirmware platform devices */
#ifdef CONFIG_OF_GPIO
static struct gpio_leds_priv *gpio_leds_create_of(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node, *child;
	struct gpio_leds_priv *priv;
	int count, ret;

	/* count LEDs in this device, so we know how much to allocate */
	count = of_get_available_child_count(np);
	if (!count)
		return ERR_PTR(-ENODEV);

	for_each_available_child_of_node(np, child)
		if (of_get_gpio(child, 0) == -EPROBE_DEFER)
			return ERR_PTR(-EPROBE_DEFER);

	priv = devm_kzalloc(&pdev->dev, sizeof_gpio_leds_priv(count),
			GFP_KERNEL);
	if (!priv)
		return ERR_PTR(-ENOMEM);

	for_each_available_child_of_node(np, child) {
		struct gpio_led led = {};
		enum of_gpio_flags flags;
		const char *state;

		led.gpio = of_get_gpio_flags(child, 0, &flags);
		led.active_low = flags & OF_GPIO_ACTIVE_LOW;
		led.name = of_get_property(child, "label", NULL) ? : child->name;
		led.default_trigger =
			of_get_property(child, "linux,default-trigger", NULL);
		state = of_get_property(child, "default-state", NULL);
		if (state) {
			if (!strcmp(state, "keep"))
				led.default_state = LEDS_GPIO_DEFSTATE_KEEP;
			else if (!strcmp(state, "on"))
				led.default_state = LEDS_GPIO_DEFSTATE_ON;
			else
				led.default_state = LEDS_GPIO_DEFSTATE_OFF;
		}

		if (of_get_property(child, "retain-state-suspended", NULL))
			led.retain_state_suspended = 1;

		ret = create_gpio_led(&led, &priv->leds[priv->num_leds++],
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
					  &priv->led_shared_data,
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
				      &pdev->dev, NULL);
		if (ret < 0) {
			of_node_put(child);
			goto err;
		}
	}

	return priv;

err:
	for (count = priv->num_leds - 2; count >= 0; count--)
		delete_gpio_led(&priv->leds[count]);
	return ERR_PTR(-ENODEV);
}

static const struct of_device_id of_gpio_leds_match[] = {
	{ .compatible = "gpio-leds", },
	{},
};

MODULE_DEVICE_TABLE(of, of_gpio_leds_match);
#else /* CONFIG_OF_GPIO */
static struct gpio_leds_priv *gpio_leds_create_of(struct platform_device *pdev)
{
	return ERR_PTR(-ENODEV);
}
#endif /* CONFIG_OF_GPIO */

static int gpio_led_probe(struct platform_device *pdev)
{
	struct gpio_led_platform_data *pdata = dev_get_platdata(&pdev->dev);
	struct gpio_leds_priv *priv;
	int i, ret = 0;

	if (pdata && pdata->num_leds) {
		priv = devm_kzalloc(&pdev->dev,
				sizeof_gpio_leds_priv(pdata->num_leds),
					GFP_KERNEL);
		if (!priv)
			return -ENOMEM;

		priv->num_leds = pdata->num_leds;
		for (i = 0; i < priv->num_leds; i++) {
			ret = create_gpio_led(&pdata->leds[i],
					      &priv->leds[i],
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
					      &priv->led_shared_data,
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
					      &pdev->dev, pdata->gpio_blink_set);
			if (ret < 0) {
				/* On failure: unwind the led creations */
				for (i = i - 1; i >= 0; i--)
					delete_gpio_led(&priv->leds[i]);
				return ret;
			}
		}
	} else {
		priv = gpio_leds_create_of(pdev);
		if (IS_ERR(priv))
			return PTR_ERR(priv);
	}
#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	create_gpio_led_shared_data(pdev, &priv->led_shared_data);
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */

	platform_set_drvdata(pdev, priv);

	return 0;
}

static int gpio_led_remove(struct platform_device *pdev)
{
	struct gpio_leds_priv *priv = platform_get_drvdata(pdev);
	int i;

#ifdef CONFIG_LEDS_GPIO_BLINK_QPNP /* CUST_ID_00011 */
	struct gpio_led_shared_data *led_shared_dat = &priv->led_shared_data;
	if (led_shared_dat->stat == GPIO_LED_STAT_BLINK) {
		gpio_led_pwm_pulse(led_shared_dat, false);
		gpio_led_pwm_low(led_shared_dat);
	} else if (led_shared_dat->stat == GPIO_LED_STAT_LIGHT) {
		gpio_led_pwm_low(led_shared_dat);
	}
	if (!IS_ERR_OR_NULL(led_shared_dat->pwmdev)) {
		pwm_put(led_shared_dat->pwmdev);
	}
	if (gpio_is_valid(led_shared_dat->pwm_gpio)) {
		devm_gpio_free(&pdev->dev,
			led_shared_dat->pwm_gpio);
	}
#endif /* CONFIG_LEDS_GPIO_BLINK_QPNP */
	for (i = 0; i < priv->num_leds; i++)
		delete_gpio_led(&priv->leds[i]);

	return 0;
}

static struct platform_driver gpio_led_driver = {
	.probe		= gpio_led_probe,
	.remove		= gpio_led_remove,
	.driver		= {
		.name	= "leds-gpio",
		.owner	= THIS_MODULE,
		.of_match_table = of_match_ptr(of_gpio_leds_match),
	},
};

module_platform_driver(gpio_led_driver);

MODULE_AUTHOR("Raphael Assenat <raph@8d.com>, Trent Piepho <tpiepho@freescale.com>");
MODULE_DESCRIPTION("GPIO LED driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:leds-gpio");
