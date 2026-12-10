/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TI BQ24259 power-path regulators.
 *
 * The container exposes two standard regulator children:
 *   otg    - 5 V OTG boost (enable, disable, voltage, current limit)
 *   batfet - battery FET switch (disable enters ship mode)
 */

#define DT_DRV_COMPAT ti_bq24259_regulator

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/mfd/bq24259.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/linear_range.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(bq24259_regulator, CONFIG_REGULATOR_LOG_LEVEL);

enum bq24259_rail {
	BQ24259_RAIL_OTG,
	BQ24259_RAIL_BATFET,
};

static const struct linear_range bq24259_otg_range =
	LINEAR_RANGE_INIT(BQ24259_BOOSTV_BASE_UV, BQ24259_BOOSTV_STEP_UV, 0, 15);

struct bq24259_reg_config {
	struct regulator_common_config common;
	const struct device *mfd;
	enum bq24259_rail rail;
};

static unsigned int bq24259_count_voltages(const struct device *dev)
{
	const struct bq24259_reg_config *config = dev->config;

	if (config->rail != BQ24259_RAIL_OTG) {
		return 0U;
	}

	return linear_range_values_count(&bq24259_otg_range);
}

static int bq24259_list_voltage(const struct device *dev, unsigned int idx,
				int32_t *volt_uv)
{
	const struct bq24259_reg_config *config = dev->config;

	if (config->rail != BQ24259_RAIL_OTG) {
		return -ENOSYS;
	}

	return linear_range_get_value(&bq24259_otg_range, (uint16_t)idx, volt_uv);
}

static int bq24259_get_voltage(const struct device *dev, int32_t *volt_uv)
{
	const struct bq24259_reg_config *config = dev->config;
	uint8_t value;
	int ret;

	if (config->rail != BQ24259_RAIL_OTG) {
		return -ENOSYS;
	}

	ret = bq24259_reg_read(config->mfd, BQ24259_REG_BOOST_THERM, &value);
	if (ret != 0) {
		return ret;
	}

	return linear_range_get_value(&bq24259_otg_range,
				      FIELD_GET(BQ24259_BOOSTV_MASK, value), volt_uv);
}

static int bq24259_set_voltage(const struct device *dev, int32_t min_uv,
			       int32_t max_uv)
{
	const struct bq24259_reg_config *config = dev->config;
	uint16_t idx;
	int ret;

	if (config->rail != BQ24259_RAIL_OTG) {
		return -ENOSYS;
	}

	ret = linear_range_get_win_index(&bq24259_otg_range, min_uv, max_uv, &idx);
	if (ret != 0) {
		return ret;
	}

	return bq24259_reg_update(config->mfd, BQ24259_REG_BOOST_THERM, BQ24259_BOOSTV_MASK,
				  FIELD_PREP(BQ24259_BOOSTV_MASK, idx));
}

static int bq24259_get_current_limit(const struct device *dev, int32_t *ua)
{
	const struct bq24259_reg_config *config = dev->config;
	uint8_t power;
	int ret;

	if (config->rail != BQ24259_RAIL_OTG) {
		return -ENOSYS;
	}

	ret = bq24259_reg_read(config->mfd, BQ24259_REG_PWRON_CFG, &power);
	if (ret == 0) {
		*ua = (power & BQ24259_BOOST_LIM) != 0U ? BQ24259_BOOST_LIM_HIGH_UA :
							BQ24259_BOOST_LIM_LOW_UA;
	}

	return ret;
}

static int bq24259_set_current_limit(const struct device *dev, int32_t min_ua, int32_t max_ua)
{
	const struct bq24259_reg_config *config = dev->config;
	uint8_t boost_lim;

	if (config->rail != BQ24259_RAIL_OTG) {
		return -ENOSYS;
	}

	min_ua = MAX(min_ua, config->common.min_ua);
	max_ua = MIN(max_ua, config->common.max_ua);
	if (IN_RANGE(BQ24259_BOOST_LIM_LOW_UA, min_ua, max_ua)) {
		boost_lim = 0U;
	} else if (IN_RANGE(BQ24259_BOOST_LIM_HIGH_UA, min_ua, max_ua)) {
		boost_lim = BQ24259_BOOST_LIM;
	} else {
		return -EINVAL;
	}

	return bq24259_reg_update(config->mfd, BQ24259_REG_PWRON_CFG, BQ24259_BOOST_LIM,
				  boost_lim);
}

static int bq24259_enable(const struct device *dev)
{
	const struct bq24259_reg_config *config = dev->config;

	switch (config->rail) {
	case BQ24259_RAIL_OTG:
		return bq24259_otg_enable(config->mfd);
	case BQ24259_RAIL_BATFET:
		return bq24259_batfet_enable(config->mfd);
	default:
		return -ENOTSUP;
	}
}

static int bq24259_disable(const struct device *dev)
{
	const struct bq24259_reg_config *config = dev->config;

	switch (config->rail) {
	case BQ24259_RAIL_OTG:
		return bq24259_otg_disable(config->mfd);
	case BQ24259_RAIL_BATFET:
		return bq24259_enter_ship_mode(config->mfd);
	default:
		return -ENOTSUP;
	}
}

static DEVICE_API(regulator, bq24259_regulator_api) = {
	.enable = bq24259_enable,
	.disable = bq24259_disable,
	.count_voltages = bq24259_count_voltages,
	.list_voltage = bq24259_list_voltage,
	.set_voltage = bq24259_set_voltage,
	.get_voltage = bq24259_get_voltage,
	.set_current_limit = bq24259_set_current_limit,
	.get_current_limit = bq24259_get_current_limit,
};

static int bq24259_regulator_init(const struct device *dev)
{
	const struct bq24259_reg_config *config = dev->config;
	bool enabled = true;
	int ret = 0;

	if (!device_is_ready(config->mfd)) {
		LOG_ERR("BQ24259 MFD is not ready");
		return -ENODEV;
	}

	regulator_common_data_init(dev);

	switch (config->rail) {
	case BQ24259_RAIL_OTG:
		ret = bq24259_otg_is_enabled(config->mfd, &enabled);
		break;
	case BQ24259_RAIL_BATFET:
		ret = bq24259_batfet_is_enabled(config->mfd, &enabled);
		break;
	default:
		return -ENOTSUP;
	}

	if (ret != 0) {
		LOG_ERR("cannot read initial regulator state: %d", ret);
		return ret;
	}

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		struct regulator_common_data *data = dev->data;

		data->refcnt = enabled ? 1 : 0;
		return 0;
	}

	if (config->rail == BQ24259_RAIL_OTG && config->common.init_ua == INT32_MIN &&
	    (config->common.min_ua != INT32_MIN || config->common.max_ua != INT32_MAX)) {
		int32_t limit_ua;

		ret = bq24259_get_current_limit(dev, &limit_ua);
		if (ret == 0 && !IN_RANGE(limit_ua, config->common.min_ua, config->common.max_ua)) {
			ret = bq24259_set_current_limit(dev, config->common.min_ua, config->common.max_ua);
		}
		if (ret != 0) {
			return ret;
		}
	}

	return regulator_common_init(dev, enabled);
}

#define BQ24259_REGULATOR_DEFINE(node_id, id, rail_id)					\
	static struct regulator_common_data bq24259_reg_data_##id;			\
	static const struct bq24259_reg_config bq24259_reg_config_##id = {		\
		.common = REGULATOR_DT_COMMON_CONFIG_INIT(node_id),			\
		.mfd = DEVICE_DT_GET(DT_GPARENT(node_id)),				\
		.rail = rail_id,							\
	};										\
	DEVICE_DT_DEFINE(node_id, bq24259_regulator_init, NULL,				\
			 &bq24259_reg_data_##id, &bq24259_reg_config_##id,			\
			 POST_KERNEL, CONFIG_REGULATOR_BQ24259_INIT_PRIORITY,		\
			 &bq24259_regulator_api)

#define BQ24259_REGULATOR_DEFINE_COND(inst, child, rail_id)				\
	COND_CODE_1(DT_NODE_HAS_STATUS(DT_INST_CHILD(inst, child), okay),			\
		    (BQ24259_REGULATOR_DEFINE(DT_INST_CHILD(inst, child), child##inst, rail_id)), \
		    ())

#define BQ24259_REGULATOR_DEFINE_ALL(inst)						\
	BQ24259_REGULATOR_DEFINE_COND(inst, otg, BQ24259_RAIL_OTG)			\
	BQ24259_REGULATOR_DEFINE_COND(inst, batfet, BQ24259_RAIL_BATFET)

DT_INST_FOREACH_STATUS_OKAY(BQ24259_REGULATOR_DEFINE_ALL)
