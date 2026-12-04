// SPDX-License-Identifier: GPL-2.0
/*
 * WD My Cloud (Gen 1) system LED -- port of the vendor 3.2 driver
 * drivers/leds/leds-wd.c (+ drivers/leds/leds-wd.h) to the modern LED
 * class API.
 *
 * The system_led is a tri-color LED wired to SoC GPIO lines 5 (green),
 * 6 (blue), 7 (red), driven in GPIO mode through the GPIO block's
 * output register (same bit positions gpio-ls1024a exposes; the lines
 * are active-high). The vendor driver additionally implements a
 * hardware "pulse" (breathing) mode: the three lines are handed to the
 * SoC's PWM channels PWM1/PWM2/PWM3 by switching the 2-bit pin-mux
 * fields in the GPIO block's PIN_SELECT register (offset 0x58, field
 * value 1 = PWM function), and the PWM low-duty registers are ramped
 * 0..N in 50 ms steps so the active color fades out and back in.
 *
 * Vendor register semantics (from the 3.2.68 GPL drop: leds-wd.c,
 * leds-wd.h, wd-fan.c and mach-comcerto headers):
 *   - PWM block at COMCERTO_APB_TIMER_BASE + 0x8000 = 0x90458000,
 *     clock divider register at +0x00 (bit31 = divider enable),
 *   - MAX_EN_PWMn at +0x08 + 8*n: bit31 = channel enable,
 *     bits 0:19 = period in PWM ticks,
 *   - LOW_DUTY_PWMn at +0x0c + 8*n: bits 0:19 = low time, so
 *     LOW_DUTY = 0 means the output is fully on and LOW_DUTY = period
 *     means fully off,
 *   - vendor mach init sets the divider to 255 and enables it.
 *
 * sysfs interface, per LED device /sys/class/leds/system_led:
 *   brightness  0..5, vendor STATE_LED_* numbering: 0 = off, 1 = red,
 *               2 = green, 3 = blue, 4 = yellow (red+green),
 *               5 = white (all three; also the boot default, as on the
 *               vendor kernel)
 *   blink       0 = steady, 1 = blink (250 ms toggle), 2 = force blink
 *               (sticky until another mode is set, vendor semantics),
 *               3 = hardware pulse/breathing through PWM1/2/3
 *
 * Deviations from the vendor driver, all deliberate:
 *   - the wifi LED (GPIO 12/13, PWM4/5) is not ported (not needed);
 *   - while breathing, the period (MAX_EN value bits) of the active
 *     channel is set explicitly each cycle instead of |= with stale
 *     values left on the inactive channels, so switching the color
 *     switches the breathing color instead of accumulating colors;
 *   - breathing for the "white" (all) state ramps all three channels
 *     instead of only the red one, which is what the vendor code does
 *     and looks like a copy-paste bug there.
 *
 * The pulse ramp itself stays bit-for-bit vendor: LOW_DUTY ramped
 * 1..pulse_steps and back to 0 with 50 ms per step (pulse_steps is the
 * vendor PWM_index, default 32).
 */

#include <linux/clk.h>
#include <linux/freezer.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/wait.h>

/* GPIO block (syscon at 0x90470000) register offsets */
#define GPIO_OUTPUT_REG		0x00
#define GPIO_OE_REG		0x04
#define GPIO_PIN_SELECT_REG	0x58

/* system LED lines, GPIO OUTPUT_REG bits, 1 = on */
#define LED_BIT_GREEN		BIT(5)	/* GPIO5 -> PWM1 */
#define LED_BIT_BLUE		BIT(6)	/* GPIO6 -> PWM2 */
#define LED_BIT_RED		BIT(7)	/* GPIO7 -> PWM3 */
#define LED_BITS_ALL		(LED_BIT_RED | LED_BIT_GREEN | LED_BIT_BLUE)

/* PIN_SELECT 2-bit mux fields: value 1 selects the PWM function */
#define PINSEL_GREEN		BIT(10)
#define PINSEL_BLUE		BIT(12)
#define PINSEL_RED		BIT(14)
#define PINSEL_PWM_ALL		(PINSEL_GREEN | PINSEL_BLUE | PINSEL_RED)
#define PINSEL_FIELD_ALL	((3u << 10) | (3u << 12) | (3u << 14))

/* PWM block (own reg range starting at 0x90458000) */
#define PWM_CLKDIV_REG		0x00	/* bits 0:15 divider, bit31 enable */
#define PWM_MAX_EN(ch)		(0x08 + (ch) * 8)
#define PWM_LOW_DUTY(ch)	(0x0c + (ch) * 8)

#define PWM_CLKDIV_VALUE	0xff	/* vendor mach init */
#define PWM_CLKDIV_EN		BIT(31)
#define PWM_CH_EN		BIT(31)
#define PWM_PERIOD_MASK		0x000fffff	/* bits 0:19 */

/* PWM channels backing the LED colors */
#define PWM_CH_GREEN		1
#define PWM_CH_BLUE		2
#define PWM_CH_RED		3

/* brightness == vendor STATE_LED_* numbering */
#define WD_LED_OFF		0
#define WD_LED_RED		1
#define WD_LED_GREEN		2
#define WD_LED_BLUE		3
#define WD_LED_YELLOW		4	/* red + green */
#define WD_LED_WHITE		5	/* all three */

/* blink modes, vendor _BLINK_* / _PULSE */
#define WD_BLINK_NONE		0
#define WD_BLINK_YES		1
#define WD_BLINK_FORCE		2
#define WD_BLINK_PULSE		3

#define WD_BLINK_PERIOD_MS	250	/* vendor HDD_BLINK_RATE */
#define WD_PULSE_STEP_MS	50	/* vendor breathing ramp step */

static unsigned int pulse_steps = 32;	/* vendor PWM_index */
module_param(pulse_steps, uint, 0644);
MODULE_PARM_DESC(pulse_steps,
		 "breathing ramp length in PWM ticks (vendor PWM_index, default 32)");

struct wd_led {
	struct led_classdev cdev;
	struct regmap *gpio;
	void __iomem *pwm;
	struct clk *clk;
	struct task_struct *thread;
	wait_queue_head_t wait;
	int blink;		/* WD_BLINK_* */
	int color;		/* WD_LED_* */
	bool pwm_muxed;
};

static inline struct wd_led *cdev_to_wd(struct led_classdev *cdev)
{
	return container_of(cdev, struct wd_led, cdev);
}

/* --- GPIO-mode color control (vendor write_led_gpio / system_led_set) --- */

static void wd_led_gpio_color(struct wd_led *led, int color)
{
	u32 bits = 0;

	switch (color) {
	case WD_LED_RED:
		bits = LED_BIT_RED;
		break;
	case WD_LED_GREEN:
		bits = LED_BIT_GREEN;
		break;
	case WD_LED_BLUE:
		bits = LED_BIT_BLUE;
		break;
	case WD_LED_YELLOW:
		bits = LED_BIT_RED | LED_BIT_GREEN;
		break;
	case WD_LED_WHITE:
		bits = LED_BITS_ALL;
		break;
	default:
		bits = 0;
		break;
	}

	regmap_update_bits(led->gpio, GPIO_OUTPUT_REG, LED_BITS_ALL, bits);
}

/* --- PWM pulse mode (vendor system_led_blink + sequoia_blink_thread) --- */

static void wd_led_pwm_mux(struct wd_led *led, bool to_pwm)
{
	if (to_pwm) {
		int ch;

		/* pins to the PWM function (2-bit fields = 1) */
		regmap_update_bits(led->gpio, GPIO_PIN_SELECT_REG,
				   PINSEL_FIELD_ALL, PINSEL_PWM_ALL);
		/* enable the three channels, keep their period values */
		for (ch = PWM_CH_GREEN; ch <= PWM_CH_RED; ch++) {
			u32 v = readl(led->pwm + PWM_MAX_EN(ch));

			writel(v | PWM_CH_EN, led->pwm + PWM_MAX_EN(ch));
		}
		led->pwm_muxed = true;
	} else {
		/* back to GPIO mode; OUTPUT_REG still holds the last color */
		regmap_update_bits(led->gpio, GPIO_PIN_SELECT_REG,
				   PINSEL_FIELD_ALL, 0);
		led->pwm_muxed = false;
	}
}

static int wd_led_thread(void *data)
{
	struct wd_led *led = data;

	set_freezable();

	while (!kthread_should_stop()) {
		/* vendor thread: always re-assert the current color first */
		wd_led_gpio_color(led, READ_ONCE(led->color));

		wait_event_freezable_timeout(led->wait,
			READ_ONCE(led->blink) != WD_BLINK_NONE ||
			kthread_should_stop(),
			MAX_SCHEDULE_TIMEOUT);

		if (kthread_should_stop())
			break;

		switch (READ_ONCE(led->blink)) {
		case WD_BLINK_YES:
		case WD_BLINK_FORCE:
			wd_led_gpio_color(led, WD_LED_OFF);
			msleep_interruptible(WD_BLINK_PERIOD_MS);
			wd_led_gpio_color(led, READ_ONCE(led->color));
			msleep_interruptible(WD_BLINK_PERIOD_MS);
			break;

		case WD_BLINK_PULSE: {
			unsigned int steps = READ_ONCE(pulse_steps);
			unsigned int i;
			u32 act_mask = 0, v;
			int ch;

			if (steps == 0)
				steps = 1;

			/*
			 * Period on the active color's channel(s), zero on
			 * the rest; the enable bits were set at pulse entry.
			 */
			switch (READ_ONCE(led->color)) {
			case WD_LED_RED:
				act_mask = BIT(PWM_CH_RED);
				break;
			case WD_LED_GREEN:
				act_mask = BIT(PWM_CH_GREEN);
				break;
			case WD_LED_BLUE:
				act_mask = BIT(PWM_CH_BLUE);
				break;
			case WD_LED_YELLOW:
				act_mask = BIT(PWM_CH_GREEN) | BIT(PWM_CH_RED);
				break;
			case WD_LED_WHITE:
				/* vendor breathed only red here; ramp all */
				act_mask = BIT(PWM_CH_GREEN) | BIT(PWM_CH_BLUE) |
					   BIT(PWM_CH_RED);
				break;
			default:
				act_mask = 0;
				break;
			}

			for (ch = PWM_CH_GREEN; ch <= PWM_CH_RED; ch++) {
				v = readl(led->pwm + PWM_MAX_EN(ch)) & PWM_CH_EN;
				if (act_mask & BIT(ch))
					v |= steps;
				writel(v, led->pwm + PWM_MAX_EN(ch));
			}

			/* fade out: low duty 1..steps, 50 ms per step */
			for (i = 1; i <= steps; i++) {
				for (ch = PWM_CH_GREEN; ch <= PWM_CH_RED; ch++)
					writel(i, led->pwm + PWM_LOW_DUTY(ch));
				if (kthread_should_stop())
					return 0;
				msleep_interruptible(WD_PULSE_STEP_MS);
			}
			/* fade back in: steps-1..0 (0 = fully on) */
			for (i = steps - 1; ; i--) {
				for (ch = PWM_CH_GREEN; ch <= PWM_CH_RED; ch++)
					writel(i, led->pwm + PWM_LOW_DUTY(ch));
				if (i == 0 || kthread_should_stop())
					break;
				msleep_interruptible(WD_PULSE_STEP_MS);
			}
			break;
		}

		default:
			break;
		}
	}

	return 0;
}

/* --- LED classdev + sysfs --- */

static int wd_led_brightness_set_blocking(struct led_classdev *led_cdev,
					  enum led_brightness brightness)
{
	struct wd_led *led = cdev_to_wd(led_cdev);

	WRITE_ONCE(led->color, (int)brightness);

	/*
	 * Invisible while the pins are muxed to PWM (the thread picks the
	 * new color up on its next pulse cycle); takes effect immediately
	 * in GPIO mode, same as the vendor color_set.
	 */
	wd_led_gpio_color(led, brightness);

	return 0;
}

static ssize_t blink_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct wd_led *led = cdev_to_wd(led_cdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(led->blink));
}

static ssize_t blink_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t size)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct wd_led *led = cdev_to_wd(led_cdev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < WD_BLINK_NONE || val > WD_BLINK_PULSE)
		return -EINVAL;

	/* vendor: any blink call first returns the pins to GPIO mode */
	wd_led_pwm_mux(led, false);

	/* sticky force mode: keep the current flag (vendor semantics) */
	if (val == WD_BLINK_FORCE && led->blink == WD_BLINK_FORCE)
		return size;

	if (val == WD_BLINK_PULSE)
		wd_led_pwm_mux(led, true);

	WRITE_ONCE(led->blink, val);
	if (val != WD_BLINK_NONE)
		wake_up(&led->wait);

	return size;
}

static DEVICE_ATTR_RW(blink);

static struct attribute *wd_led_attrs[] = {
	&dev_attr_blink.attr,
	NULL,
};

static const struct attribute_group wd_led_group = {
	.attrs = wd_led_attrs,
};

static const struct attribute_group *wd_led_groups[] = {
	&wd_led_group,
	NULL,
};

/* --- platform driver --- */

static int wd_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct wd_led *led;
	u32 tmp;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->gpio = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "wdc,gpio-syscon");
	if (IS_ERR(led->gpio))
		return dev_err_probe(dev, PTR_ERR(led->gpio),
				     "missing/invalid wdc,gpio-syscon\n");

	led->pwm = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(led->pwm))
		return dev_err_probe(dev, PTR_ERR(led->pwm),
				     "cannot map PWM block\n");

	/* rtc_tim domain, already held on by the clocksource driver */
	led->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(led->clk))
		return dev_err_probe(dev, PTR_ERR(led->clk),
				     "cannot enable PWM clock\n");

	init_waitqueue_head(&led->wait);
	led->color = WD_LED_WHITE;	/* vendor default: STATE_LED_ALL */
	led->blink = WD_BLINK_NONE;

	/* drive the LED lines as outputs (vendor mach init did this too) */
	regmap_update_bits(led->gpio, GPIO_OE_REG, LED_BITS_ALL, LED_BITS_ALL);
	/* start in GPIO mode; pulse is opt-in through the blink attribute */
	regmap_update_bits(led->gpio, GPIO_PIN_SELECT_REG,
			   PINSEL_FIELD_ALL, 0);
	/* PWM clock divider + enable, same values as the vendor mach init */
	tmp = readl(led->pwm + PWM_CLKDIV_REG);
	writel(tmp | PWM_CLKDIV_VALUE | PWM_CLKDIV_EN,
	       led->pwm + PWM_CLKDIV_REG);

	led->cdev = (struct led_classdev){
		.name = "system_led",
		.max_brightness = WD_LED_WHITE,
		.brightness_set_blocking = wd_led_brightness_set_blocking,
		.groups = wd_led_groups,
	};

	/* vendor boot default: all three colors on */
	wd_led_gpio_color(led, led->color);

	ret = devm_led_classdev_register(dev, &led->cdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot register system_led\n");
	led->cdev.brightness = WD_LED_WHITE;	/* match the hardware */

	led->thread = kthread_run(wd_led_thread, led, "wd-system-led");
	if (IS_ERR(led->thread))
		return dev_err_probe(dev, PTR_ERR(led->thread),
				     "cannot start blink thread\n");

	platform_set_drvdata(pdev, led);
	dev_info(dev, "WD My Cloud system LED ready (pulse steps %u)\n",
		 pulse_steps);

	return 0;
}

static void wd_led_remove(struct platform_device *pdev)
{
	struct wd_led *led = platform_get_drvdata(pdev);

	kthread_stop(led->thread);
	/* pins back to GPIO; the last color keeps showing */
	regmap_update_bits(led->gpio, GPIO_PIN_SELECT_REG,
			   PINSEL_FIELD_ALL, 0);
}

static void wd_led_shutdown(struct platform_device *pdev)
{
	struct wd_led *led = platform_get_drvdata(pdev);

	/*
	 * Restore the GPIO mux so direct OUTPUT_REG pokes (the poweroff
	 * driver clears these bits) stay visible after we are gone.
	 */
	regmap_update_bits(led->gpio, GPIO_PIN_SELECT_REG,
			   PINSEL_FIELD_ALL, 0);
}

static const struct of_device_id wd_led_of_match[] = {
	{ .compatible = "wdc,mycloud-gen1-leds" },
	{ },
};
MODULE_DEVICE_TABLE(of, wd_led_of_match);

static struct platform_driver wd_led_driver = {
	.probe = wd_led_probe,
	.remove = wd_led_remove,
	.shutdown = wd_led_shutdown,
	.driver = {
		.name = "leds-ls1024a-wd",
		.of_match_table = wd_led_of_match,
	},
};
module_platform_driver(wd_led_driver);

MODULE_AUTHOR("Arya Ahmadi-Ardakani <arya.ahmadi-ardakani@wdc.com>");
MODULE_DESCRIPTION("WD My Cloud (LS1024A) tri-color system LED with vendor PWM pulse mode");
MODULE_LICENSE("GPL");
