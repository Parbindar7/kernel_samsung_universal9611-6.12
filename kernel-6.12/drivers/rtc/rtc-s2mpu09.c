// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPU09 PMIC RTC driver over the Exynos ACPM PMIC protocol.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/slab.h>

#define S2MPU09_PMIC_CHAN		2
#define S2MPU09_RTC_TYPE		2

/* RTC registers (slave/type 0x02) */
#define S2MP_RTC_REG_CTRL		0x00
#define S2MP_RTC_REG_UPDATE		0x02
#define S2MP_RTC_REG_CAPSEL		0x03
#define S2MP_RTC_REG_SEC		0x05

/* RTC_CTRL */
#define MODEL24_MASK			BIT(1)

/* RTC_UPDATE */
#define RTC_RUDR_MASK			BIT(0)
#define RTC_WUDR_MASK_REV		BIT(1)
#define RTC_FREEZE_MASK			BIT(2)
#define RTC_AUDR_MASK_REV		BIT(4)

/* RTC_HOUR */
#define HOUR_PM_MASK			BIT(6)

enum {
	RTC_SEC = 0,
	RTC_MIN,
	RTC_HOUR,
	RTC_WEEKDAY,
	RTC_DATE,
	RTC_MONTH,
	RTC_YEAR,
	NR_RTC_CNT_REGS,
};

enum s2m_rtc_op {
	S2M_RTC_READ,
	S2M_RTC_WRITE_TIME,
	S2M_RTC_WRITE_ALARM,
};

struct s2m_rtc_info {
	struct device *dev;
	struct acpm_handle *acpm;
	struct rtc_device *rtc_dev;
	struct mutex lock;
	u8 update_reg;
};

static int s2m_rtc_read_reg(struct s2m_rtc_info *info, u8 reg, u8 *val)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops.pmic_ops;

	return ops->read_reg(info->acpm, S2MPU09_PMIC_CHAN,
			     S2MPU09_RTC_TYPE, reg, 0, val);
}

static int s2m_rtc_write_reg(struct s2m_rtc_info *info, u8 reg, u8 val)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops.pmic_ops;

	return ops->write_reg(info->acpm, S2MPU09_PMIC_CHAN,
			      S2MPU09_RTC_TYPE, reg, 0, val);
}

static int s2m_rtc_bulk_read(struct s2m_rtc_info *info, u8 reg, u8 count, u8 *buf)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops.pmic_ops;

	return ops->bulk_read(info->acpm, S2MPU09_PMIC_CHAN,
			      S2MPU09_RTC_TYPE, reg, 0, count, buf);
}

static int s2m_rtc_bulk_write(struct s2m_rtc_info *info, u8 reg, u8 count,
			      const u8 *buf)
{
	const struct acpm_pmic_ops *ops = &info->acpm->ops.pmic_ops;

	return ops->bulk_write(info->acpm, S2MPU09_PMIC_CHAN,
			       S2MPU09_RTC_TYPE, reg, 0, count, buf);
}

static void s2m_data_to_tm(const u8 *data, struct rtc_time *tm)
{
	tm->tm_sec = data[RTC_SEC] & 0x7f;
	tm->tm_min = data[RTC_MIN] & 0x7f;
	tm->tm_hour = data[RTC_HOUR] & 0x1f;
	tm->tm_wday = __fls(data[RTC_WEEKDAY] & 0x7f);
	tm->tm_mday = data[RTC_DATE] & 0x1f;
	tm->tm_mon = (data[RTC_MONTH] & 0x0f) - 1;
	tm->tm_year = (data[RTC_YEAR] & 0x7f) + 100;
	tm->tm_yday = 0;
	tm->tm_isdst = 0;
}

static int s2m_tm_to_data(const struct rtc_time *tm, u8 *data)
{
	if (tm->tm_year < 100)
		return -EINVAL;

	data[RTC_SEC] = tm->tm_sec;
	data[RTC_MIN] = tm->tm_min;
	if (tm->tm_hour >= 12)
		data[RTC_HOUR] = tm->tm_hour | HOUR_PM_MASK;
	else
		data[RTC_HOUR] = tm->tm_hour;
	data[RTC_WEEKDAY] = BIT(tm->tm_wday);
	data[RTC_DATE] = tm->tm_mday;
	data[RTC_MONTH] = tm->tm_mon + 1;
	data[RTC_YEAR] = tm->tm_year - 100;

	return 0;
}

static int s2m_rtc_update(struct s2m_rtc_info *info, enum s2m_rtc_op op)
{
	u8 data = info->update_reg;
	int ret;

	switch (op) {
	case S2M_RTC_READ:
		data |= RTC_RUDR_MASK;
		break;
	case S2M_RTC_WRITE_TIME:
		data |= RTC_WUDR_MASK_REV;
		break;
	case S2M_RTC_WRITE_ALARM:
		data |= RTC_AUDR_MASK_REV;
		break;
	default:
		return -EINVAL;
	}

	ret = s2m_rtc_write_reg(info, S2MP_RTC_REG_UPDATE, data);
	if (ret < 0)
		dev_err(info->dev, "failed to write update reg(%d, %u)\n",
			ret, data);
	else
		usleep_range(1000, 1100);

	return ret;
}

static int s2m_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s2m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	int ret;

	mutex_lock(&info->lock);
	ret = s2m_rtc_update(info, S2M_RTC_READ);
	if (ret < 0)
		goto out;

	ret = s2m_rtc_bulk_read(info, S2MP_RTC_REG_SEC, NR_RTC_CNT_REGS, data);
	if (ret < 0) {
		dev_err(info->dev, "failed to read time reg(%d)\n", ret);
		goto out;
	}

	s2m_data_to_tm(data, tm);
	ret = rtc_valid_tm(tm);
out:
	mutex_unlock(&info->lock);
	return ret;
}

static int s2m_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s2m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	int ret;

	ret = s2m_tm_to_data(tm, data);
	if (ret < 0)
		return ret;

	mutex_lock(&info->lock);
	ret = s2m_rtc_bulk_write(info, S2MP_RTC_REG_SEC, NR_RTC_CNT_REGS, data);
	if (ret < 0) {
		dev_err(info->dev, "failed to write time reg(%d)\n", ret);
		goto out;
	}

	ret = s2m_rtc_update(info, S2M_RTC_WRITE_TIME);
out:
	mutex_unlock(&info->lock);
	return ret;
}

static const struct rtc_class_ops s2m_rtc_ops = {
	.read_time = s2m_rtc_read_time,
	.set_time = s2m_rtc_set_time,
};

static int s2m_rtc_init_reg(struct s2m_rtc_info *info)
{
	u8 update_val, ctrl_val, capsel_val;
	int ret;

	ret = s2m_rtc_read_reg(info, S2MP_RTC_REG_UPDATE, &update_val);
	if (ret < 0)
		return ret;

	info->update_reg = update_val & ~(RTC_WUDR_MASK_REV | RTC_FREEZE_MASK |
					  RTC_RUDR_MASK | RTC_AUDR_MASK_REV);

	ret = s2m_rtc_write_reg(info, S2MP_RTC_REG_UPDATE, info->update_reg);
	if (ret < 0)
		return ret;

	ret = s2m_rtc_update(info, S2M_RTC_READ);
	if (ret < 0)
		return ret;

	ret = s2m_rtc_read_reg(info, S2MP_RTC_REG_CTRL, &ctrl_val);
	if (ret < 0)
		return ret;

	ret = s2m_rtc_read_reg(info, S2MP_RTC_REG_CAPSEL, &capsel_val);
	if (ret < 0)
		return ret;

	if ((ctrl_val & MODEL24_MASK) && ((capsel_val & 0xf0) == 0xf0))
		return 0;

	ret = s2m_rtc_write_reg(info, S2MP_RTC_REG_CTRL, MODEL24_MASK);
	if (ret < 0)
		return ret;

	ret = s2m_rtc_update(info, S2M_RTC_WRITE_ALARM);
	if (ret < 0)
		return ret;

	capsel_val |= 0xf0;
	ret = s2m_rtc_write_reg(info, S2MP_RTC_REG_CAPSEL, capsel_val);
	if (ret < 0)
		return ret;

	{
		struct rtc_time init_tm = {
			.tm_sec = 0,
			.tm_min = 0,
			.tm_hour = 12,
			.tm_mday = 1,
			.tm_mon = 0,
			.tm_year = 119, /* 2019-01-01 */
			.tm_wday = 2,
		};

		dev_info(info->dev, "initializing cleared S2MPU09 RTC\n");
		return s2m_rtc_set_time(info->dev, &init_tm);
	}
}

static int s2m_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2m_rtc_info *info;
	struct acpm_handle *acpm;
	int ret;

	acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(acpm))
		return dev_err_probe(dev, PTR_ERR(acpm),
				     "failed to get ACPM handle\n");

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	mutex_init(&info->lock);
	info->dev = dev;
	info->acpm = acpm;
	platform_set_drvdata(pdev, info);

	ret = s2m_rtc_init_reg(info);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to init S2MPU09 RTC\n");

	info->rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(info->rtc_dev))
		return PTR_ERR(info->rtc_dev);

	info->rtc_dev->ops = &s2m_rtc_ops;
	info->rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_2000;
	info->rtc_dev->range_max = RTC_TIMESTAMP_END_2099;
	clear_bit(RTC_FEATURE_ALARM, info->rtc_dev->features);
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, info->rtc_dev->features);

	return devm_rtc_register_device(info->rtc_dev);
}

static const struct of_device_id s2m_rtc_of_match[] = {
	{ .compatible = "samsung,s2mpu09-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2m_rtc_of_match);

static struct platform_driver s2m_rtc_driver = {
	.probe = s2m_rtc_probe,
	.driver = {
		.name = "s2mpu09-rtc",
		.of_match_table = s2m_rtc_of_match,
	},
};
module_platform_driver(s2m_rtc_driver);

MODULE_DESCRIPTION("Samsung S2MPU09 PMIC RTC driver");
MODULE_LICENSE("GPL");
