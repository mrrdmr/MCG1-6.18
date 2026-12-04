// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto C2000 (LS1024A) RTC -- port of the vendor 3.2
 * driver drivers/rtc/rtc-c2k.c to the modern RTC class API.
 *
 * Register map from the vendor include/linux/rtc/rtc-c2k.h. All data
 * registers are 16 bits wide and BCD-coded. The RTC sits behind a slow
 * APB bridge: a read is triggered by writing 0x00010000 to the target
 * register and polling until that busy bit clears; accesses need a few
 * microseconds between them (vendor used udelay(5) both ways).
 *
 * Device wiring (WD My Cloud Gen 1, LS1024A):
 *   - regs at 0x904e0000 (vendor COMCERTO_APB_RTC_BASE, 32 bytes),
 *   - alarm IRQ: vendor IRQ_RTC_ALM = SPI_IRQ(31) = 94 = GIC_SPI 62
 *     (vendor SPI_IRQ(x) = 63 + x; mapping cross-checked against the
 *     clocksource timer: IRQ_TIMER1 = SPI_IRQ(25) = 88 and ls1024a.dtsi
 *     uses GIC_SPI 56 for that same line). IRQ_RTC_PRI (GIC_SPI 63) is
 *     not used by the vendor driver either.
 *
 * The board has no RTC backup battery, so time does not survive a
 * power cut; it does survive warm reboots. On an invalid date the
 * driver initializes the block to the vendor's fixed default time and
 * emits the same warning string the vendor kernel did.
 */

#include <linux/bcd.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

#define C2K_RTC_RTCCON		0x00	/* control */
#define C2K_RTC_RTCALM		0x04	/* alarm enable bits, per field */
#define C2K_RTC_ALMSEC		0x08
#define C2K_RTC_ALMMIN		0x0c
#define C2K_RTC_ALMHOUR		0x10
#define C2K_RTC_ALMDATE		0x14
#define C2K_RTC_ALMDAY		0x18
#define C2K_RTC_ALMMON		0x1c
#define C2K_RTC_ALMYEAR		0x20
#define C2K_RTC_BCDSEC		0x24
#define C2K_RTC_BCDMIN		0x28
#define C2K_RTC_BCDHOUR		0x2c
#define C2K_RTC_BCDDATE		0x30
#define C2K_RTC_BCDDAY		0x34
#define C2K_RTC_BCDMON		0x38
#define C2K_RTC_BCDYEAR		0x3c
#define C2K_RTC_RTCIM		0x40	/* interrupt mode */
#define C2K_RTC_RTCPEND		0x44	/* interrupt pending */

#define C2K_RTC_RTCCON_STARTB	BIT(0)	/* halt while writing */
#define C2K_RTC_RTCCON_RTCEN	BIT(1)	/* write enable */
#define C2K_RTC_RTCCON_CLKRST	BIT(2)

#define C2K_RTC_RTCIM_ALMEN	(0x3u << 0)
#define C2K_RTC_RTCALM_ALMEN	0xff

#define C2K_RTC_READ_TRIGGER	0x00010000
#define C2K_RTC_READ_BUSY	0x00010000
#define C2K_RTC_DATA_MASK	0x0000ffff

/* bound the vendor's infinite busy-wait at ~500 us per register */
#define C2K_RTC_READ_RETRIES	100
#define C2K_RTC_APB_DELAY_US	5

/* vendor probe defaults, written when the date is invalid */
#define C2K_RTC_DEF_YEAR	112	/* 2012, in the year-2000 convention */
#define C2K_RTC_DEF_MON		6	/* June, tm_mon + 1 convention below */
#define C2K_RTC_DEF_DATE	12
#define C2K_RTC_DEF_WDAY	3	/* Wednesday */
#define C2K_RTC_DEF_HOUR	18
#define C2K_RTC_DEF_MIN		25
#define C2K_RTC_DEF_SEC		1

struct c2k_rtc {
	void __iomem *base;
	struct rtc_device *rtc;
};

static u32 c2k_rtc_read(struct c2k_rtc *rtc, unsigned int off)
{
	u32 val;
	int i;

	writel(C2K_RTC_READ_TRIGGER, rtc->base + off);
	udelay(C2K_RTC_APB_DELAY_US);

	val = readl(rtc->base + off);
	for (i = 0; i < C2K_RTC_READ_RETRIES && (val & C2K_RTC_READ_BUSY); i++) {
		udelay(C2K_RTC_APB_DELAY_US);
		val = readl(rtc->base + off);
	}

	WARN_ONCE(val & C2K_RTC_READ_BUSY,
		  "c2k-rtc: read timeout at offset 0x%02x\n", off);

	return val & C2K_RTC_DATA_MASK;
}

static void c2k_rtc_write(struct c2k_rtc *rtc, u32 val, unsigned int off)
{
	writel(val & C2K_RTC_DATA_MASK, rtc->base + off);
	udelay(C2K_RTC_APB_DELAY_US);
}

static int c2k_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct c2k_rtc *rtc = dev_get_drvdata(dev);

	tm->tm_year = c2k_rtc_read(rtc, C2K_RTC_BCDYEAR);
	tm->tm_mon = c2k_rtc_read(rtc, C2K_RTC_BCDMON);
	tm->tm_mday = c2k_rtc_read(rtc, C2K_RTC_BCDDATE);
	tm->tm_wday = c2k_rtc_read(rtc, C2K_RTC_BCDDAY);
	tm->tm_hour = c2k_rtc_read(rtc, C2K_RTC_BCDHOUR);
	tm->tm_min = c2k_rtc_read(rtc, C2K_RTC_BCDMIN);
	tm->tm_sec = c2k_rtc_read(rtc, C2K_RTC_BCDSEC);

	/* vendor mapping: BCD year 0..99 = 2000..2099, tm_mon - 1 */
	tm->tm_year = bcd2bin(tm->tm_year) + 100;
	tm->tm_mon = bcd2bin(tm->tm_mon) - 1;
	tm->tm_mday = bcd2bin(tm->tm_mday);
	tm->tm_wday = bcd2bin(tm->tm_wday);
	tm->tm_hour = bcd2bin(tm->tm_hour);
	tm->tm_min = bcd2bin(tm->tm_min);
	tm->tm_sec = bcd2bin(tm->tm_sec);

	return rtc_valid_tm(tm);
}

static int c2k_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct c2k_rtc *rtc = dev_get_drvdata(dev);
	int year = tm->tm_year - 100;

	if (year < 0 || year >= 100) {
		dev_err(dev, "rtc only supports 100 years\n");
		return -EINVAL;
	}

	/* vendor sequence: halt, write min..sec with sec last, resume */
	c2k_rtc_write(rtc, C2K_RTC_RTCCON_STARTB | C2K_RTC_RTCCON_RTCEN |
		      C2K_RTC_RTCCON_CLKRST, C2K_RTC_RTCCON);

	c2k_rtc_write(rtc, bin2bcd(tm->tm_min), C2K_RTC_BCDMIN);
	c2k_rtc_write(rtc, bin2bcd(tm->tm_hour), C2K_RTC_BCDHOUR);
	c2k_rtc_write(rtc, bin2bcd(tm->tm_mday), C2K_RTC_BCDDATE);
	c2k_rtc_write(rtc, bin2bcd(tm->tm_wday), C2K_RTC_BCDDAY);
	c2k_rtc_write(rtc, bin2bcd(tm->tm_mon + 1), C2K_RTC_BCDMON);
	c2k_rtc_write(rtc, bin2bcd(year), C2K_RTC_BCDYEAR);
	c2k_rtc_write(rtc, bin2bcd(tm->tm_sec), C2K_RTC_BCDSEC);

	c2k_rtc_write(rtc, C2K_RTC_RTCCON_RTCEN | C2K_RTC_RTCCON_CLKRST,
		      C2K_RTC_RTCCON);

	return 0;
}

static int c2k_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct c2k_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *alm_tm = &alrm->time;
	u32 alm_en;

	alm_tm->tm_sec = c2k_rtc_read(rtc, C2K_RTC_ALMSEC);
	alm_tm->tm_min = c2k_rtc_read(rtc, C2K_RTC_ALMMIN);
	alm_tm->tm_hour = c2k_rtc_read(rtc, C2K_RTC_ALMHOUR);
	alm_tm->tm_mon = c2k_rtc_read(rtc, C2K_RTC_ALMMON);
	alm_tm->tm_mday = c2k_rtc_read(rtc, C2K_RTC_ALMDATE);
	alm_tm->tm_wday = c2k_rtc_read(rtc, C2K_RTC_ALMDAY);
	alm_tm->tm_year = c2k_rtc_read(rtc, C2K_RTC_ALMYEAR);

	alm_en = c2k_rtc_read(rtc, C2K_RTC_RTCALM);
	alrm->enabled = (alm_en & C2K_RTC_RTCALM_ALMEN) ? 1 : 0;

	/* decode the alarm enable field: disabled fields become -1 */
	if (alm_en & 0x01)	/* seconds enabled */
		alm_tm->tm_sec = bcd2bin(alm_tm->tm_sec);
	else
		alm_tm->tm_sec = -1;

	if (alm_en & 0x02)	/* minutes enabled */
		alm_tm->tm_min = bcd2bin(alm_tm->tm_min);
	else
		alm_tm->tm_min = -1;

	if (alm_en & 0x04)	/* hours enabled */
		alm_tm->tm_hour = bcd2bin(alm_tm->tm_hour);
	else
		alm_tm->tm_hour = -1;

	if (alm_en & 0x08)	/* day of month enabled */
		alm_tm->tm_mday = bcd2bin(alm_tm->tm_mday);
	else
		alm_tm->tm_mday = -1;

	if (alm_en & 0x10)	/* day of week enabled */
		alm_tm->tm_wday = bcd2bin(alm_tm->tm_wday);
	else
		alm_tm->tm_wday = -1;

	if (alm_en & 0x20) {	/* month enabled */
		alm_tm->tm_mon = bcd2bin(alm_tm->tm_mon);
		alm_tm->tm_mon -= 1;
	} else {
		alm_tm->tm_mon = -1;
	}

	if (alm_en & 0x40) {	/* year enabled */
		alm_tm->tm_year = bcd2bin(alm_tm->tm_year);
		alm_tm->tm_year += 100;
	} else {
		alm_tm->tm_year = -1;
	}

	return 0;
}

/* vendor c2k_rtc_setaie: RTCIM bits 0-1 gate the alarm interrupt */
static int c2k_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct c2k_rtc *rtc = dev_get_drvdata(dev);
	u32 tmp;

	tmp = c2k_rtc_read(rtc, C2K_RTC_RTCIM) & ~C2K_RTC_RTCIM_ALMEN;
	if (enabled)
		tmp |= C2K_RTC_RTCIM_ALMEN;
	c2k_rtc_write(rtc, tmp, C2K_RTC_RTCIM);

	return 0;
}

static int c2k_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct c2k_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alrm->time;
	int year = tm->tm_year - 100;

	/* vendor: enable every alarm field, then write the ones given */
	c2k_rtc_write(rtc, C2K_RTC_RTCIM_ALMEN, C2K_RTC_RTCIM);
	c2k_rtc_write(rtc, C2K_RTC_RTCALM_ALMEN, C2K_RTC_RTCALM);

	if (tm->tm_sec >= 0 && tm->tm_sec < 60)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_sec), C2K_RTC_ALMSEC);
	if (tm->tm_min >= 0 && tm->tm_min < 60)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_min), C2K_RTC_ALMMIN);
	if (tm->tm_hour >= 0 && tm->tm_hour < 24)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_hour), C2K_RTC_ALMHOUR);
	if (tm->tm_mday >= 1 && tm->tm_mday < 32)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_mday), C2K_RTC_ALMDATE);
	if (tm->tm_wday >= 0 && tm->tm_wday < 7)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_wday), C2K_RTC_ALMDAY);
	if (tm->tm_mon >= 0 && tm->tm_mon < 12)
		c2k_rtc_write(rtc, bin2bcd(tm->tm_mon + 1), C2K_RTC_ALMMON);
	if (year >= 0 && year < 100)
		c2k_rtc_write(rtc, bin2bcd(year), C2K_RTC_ALMYEAR);

	c2k_rtc_alarm_irq_enable(dev, alrm->enabled);

	return 0;
}

static const struct rtc_class_ops c2k_rtc_ops = {
	.read_time = c2k_rtc_read_time,
	.set_time = c2k_rtc_set_time,
	.read_alarm = c2k_rtc_read_alarm,
	.set_alarm = c2k_rtc_set_alarm,
	.alarm_irq_enable = c2k_rtc_alarm_irq_enable,
};

static irqreturn_t c2k_rtc_alarm_irq(int irq, void *id)
{
	struct c2k_rtc *rtc = id;

	rtc_update_irq(rtc->rtc, 1, RTC_AF | RTC_IRQF);

	/* vendor ISR: disable alarm, alarm interrupt, clear pending */
	c2k_rtc_write(rtc, 0, C2K_RTC_RTCALM);
	c2k_rtc_write(rtc, 0, C2K_RTC_RTCIM);
	c2k_rtc_write(rtc, 0, C2K_RTC_RTCPEND);

	return IRQ_HANDLED;
}

static int c2k_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct c2k_rtc *rtc;
	struct rtc_device *r;
	struct rtc_time tm;
	int irq, ret;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rtc->base))
		return dev_err_probe(dev, PTR_ERR(rtc->base),
				     "cannot map RTC registers\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return dev_err_probe(dev, irq, "no alarm irq\n");

	device_init_wakeup(dev, true);

	r = devm_rtc_allocate_device(dev);
	if (IS_ERR(r))
		return PTR_ERR(r);

	rtc->rtc = r;
	r->ops = &c2k_rtc_ops;
	/* BCD year 0..99 = 2000..2099 */
	r->range_min = RTC_TIMESTAMP_BEGIN_2000;
	r->range_max = RTC_TIMESTAMP_END_2099;

	platform_set_drvdata(pdev, rtc);

	ret = devm_rtc_register_device(r);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register rtc\n");

	ret = devm_request_irq(dev, irq, c2k_rtc_alarm_irq, 0, "c2k-rtc", rtc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request alarm irq\n");

	/* vendor probe: initialize to a fixed default on an invalid date */
	if (c2k_rtc_read_time(dev, &tm)) {
		tm.tm_year = C2K_RTC_DEF_YEAR;
		tm.tm_mon = C2K_RTC_DEF_MON - 1;
		tm.tm_mday = C2K_RTC_DEF_DATE;
		tm.tm_wday = C2K_RTC_DEF_WDAY;
		tm.tm_hour = C2K_RTC_DEF_HOUR;
		tm.tm_min = C2K_RTC_DEF_MIN;
		tm.tm_sec = C2K_RTC_DEF_SEC;
		c2k_rtc_set_time(dev, &tm);
		dev_warn(dev, "Warning: Invalid RTC value so initializing it\n");
	}

	dev_info(dev, "C2000 RTC, (c) 2012 Mindspeed Technologies\n");

	return 0;
}

static const struct of_device_id c2k_rtc_of_match[] = {
	{ .compatible = "mindspeed,c2k-rtc" },
	{ },
};
MODULE_DEVICE_TABLE(of, c2k_rtc_of_match);

static struct platform_driver c2k_rtc_driver = {
	.probe = c2k_rtc_probe,
	.driver = {
		.name = "c2k-rtc",
		.of_match_table = c2k_rtc_of_match,
	},
};
module_platform_driver(c2k_rtc_driver);

MODULE_DESCRIPTION("Mindspeed RTC Driver");
MODULE_AUTHOR("Satendra Pratap <satendra.pratap@gmail.com>");
MODULE_LICENSE("GPL");
