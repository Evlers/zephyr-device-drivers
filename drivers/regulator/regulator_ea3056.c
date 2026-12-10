/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Everanalog EA3056 PMIC regulator driver.
 *
 * Exposes the three buck converters and the LDO through the Zephyr
 * regulator API.  Output voltage is derived from the VREF setting and
 * the feedback divider configured in devicetree.
 *
 * The VREF registers are preserved at boot.  When I2C voltage control is
 * disabled the output follows the 0.6 V reference and the board divider,
 * and an existing setting may have been programmed by an earlier stage.
 */

#define DT_DRV_COMPAT everanalog_ea3056

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/drivers/regulator/ea3056.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(ea3056, CONFIG_REGULATOR_LOG_LEVEL);


#define EA3056_EN_CTRL 0x00U
#define EA3056_FIRST_VREF 0x01U
#define EA3056_VID_ENABLE BIT(6)
#define EA3056_VID_MASK BIT_MASK(6)
#define EA3056_DEFAULT_VREF_UV 600000U
#define EA3056_MIN_VREF_UV 580000U
#define EA3056_VREF_STEP_UV 5000U
#define EA3056_MAX_VID 44U

struct ea3056_config {
	struct regulator_common_config common;
	struct i2c_dt_spec bus;
	struct k_mutex *lock;
	uint32_t top_ohms;
	uint32_t bottom_ohms;
	uint8_t channel;
};

static int32_t ea3056_output_uv(const struct ea3056_config *cfg, uint32_t vref_uv)
{
	uint64_t output = (uint64_t)vref_uv * ((uint64_t)cfg->top_ohms + cfg->bottom_ohms);

	return (int32_t)DIV_ROUND_CLOSEST(output, cfg->bottom_ohms);
}

static unsigned int ea3056_count_voltages(const struct device *dev)
{
	ARG_UNUSED(dev);
	return EA3056_MAX_VID + 1U;
}

static int ea3056_list_voltage(const struct device *dev, unsigned int idx, int32_t *uv)
{
	const struct ea3056_config *cfg = dev->config;

	if (idx > EA3056_MAX_VID) {
		return -EINVAL;
	}
	*uv = ea3056_output_uv(cfg, EA3056_MIN_VREF_UV + idx * EA3056_VREF_STEP_UV);
	return 0;
}

static int ea3056_decode(const struct device *dev, uint8_t reg, int32_t *uv)
{
	const struct ea3056_config *cfg = dev->config;

	if (!(reg & EA3056_VID_ENABLE)) {
		*uv = ea3056_output_uv(cfg, EA3056_DEFAULT_VREF_UV);
		return 0;
	}
	return ea3056_list_voltage(dev, reg & EA3056_VID_MASK, uv);
}

static int ea3056_get_voltage_locked(const struct device *dev, int32_t *uv)
{
	const struct ea3056_config *cfg = dev->config;
	uint8_t reg;
	int ret = i2c_reg_read_byte_dt(&cfg->bus, EA3056_FIRST_VREF + cfg->channel, &reg);

	return ret ? ret : ea3056_decode(dev, reg, uv);
}

static int ea3056_get_voltage(const struct device *dev, int32_t *uv)
{
	const struct ea3056_config *cfg = dev->config;
	int ret;

	k_mutex_lock(cfg->lock, K_FOREVER);
	ret = ea3056_get_voltage_locked(dev, uv);
	k_mutex_unlock(cfg->lock);

	return ret;
}

static int ea3056_set_voltage(const struct device *dev, int32_t min_uv, int32_t max_uv)
{
	const struct ea3056_config *cfg = dev->config;
	int32_t min_supported_uv;
	int32_t max_supported_uv;
	int32_t current_uv;
	uint8_t vid;
	int ret;

	if (min_uv > max_uv) {
		return -EINVAL;
	}

	(void)ea3056_list_voltage(dev, 0U, &min_supported_uv);
	(void)ea3056_list_voltage(dev, EA3056_MAX_VID, &max_supported_uv);
	if (max_uv < min_supported_uv || min_uv > max_supported_uv) {
		LOG_WRN("no supported voltage in [%d, %d] uV", min_uv, max_uv);
		return -EINVAL;
	}

	k_mutex_lock(cfg->lock, K_FOREVER);

	ret = ea3056_get_voltage_locked(dev, &current_uv);
	if (ret == 0 && current_uv >= min_uv && current_uv <= max_uv) {
		goto unlock;
	}
	if (ret != 0 && ret != -EINVAL) {
		goto unlock;
	}

	/*
	 * Match linear_range_get_win_index(): clamp to the supported minimum or
	 * maximum when the request extends past that end, otherwise pick the
	 * lowest supported voltage inside the window.
	 */
	if (min_uv < min_supported_uv) {
		vid = 0U;
	} else if (max_uv > max_supported_uv) {
		vid = EA3056_MAX_VID;
	} else {
		ret = -EINVAL;
		for (vid = 0U; vid <= EA3056_MAX_VID; ++vid) {
			int32_t uv;

			(void)ea3056_list_voltage(dev, vid, &uv);
			if (uv >= min_uv && uv <= max_uv) {
				break;
			}
		}
		if (vid > EA3056_MAX_VID) {
			LOG_WRN("no supported voltage in [%d, %d] uV", min_uv, max_uv);
			goto unlock;
		}
	}

	ret = i2c_reg_update_byte_dt(&cfg->bus, EA3056_FIRST_VREF + cfg->channel,
				     EA3056_VID_ENABLE | EA3056_VID_MASK,
				     EA3056_VID_ENABLE | vid);
unlock:
	k_mutex_unlock(cfg->lock);
	return ret;
}

int ea3056_get_enable_gate(const struct device *dev, bool *allowed)
{
	const struct ea3056_config *cfg;
	uint8_t reg;
	int ret;

	if (dev == NULL || allowed == NULL) {
		return -EINVAL;
	}

	cfg = dev->config;
	k_mutex_lock(cfg->lock, K_FOREVER);
	ret = i2c_reg_read_byte_dt(&cfg->bus, EA3056_EN_CTRL, &reg);
	if (ret == 0) {
		*allowed = !(reg & BIT(cfg->channel));
	} else {
		LOG_ERR("failed to read enable gate: %d", ret);
	}
	k_mutex_unlock(cfg->lock);

	return ret;
}

static int ea3056_set_gate(const struct device *dev, bool enabled)
{
	const struct ea3056_config *cfg = dev->config;
	uint8_t mask = BIT(cfg->channel);
	int ret;

	k_mutex_lock(cfg->lock, K_FOREVER);
	ret = i2c_reg_update_byte_dt(&cfg->bus, EA3056_EN_CTRL, mask,
				     enabled ? 0U : mask);
	k_mutex_unlock(cfg->lock);

	if (ret != 0) {
		LOG_ERR("failed to %s channel %u: %d", enabled ? "enable" : "disable",
			cfg->channel, ret);
	}

	return ret;
}

static int ea3056_enable(const struct device *dev)
{
	return ea3056_set_gate(dev, true);
}

static int ea3056_disable(const struct device *dev)
{
	return ea3056_set_gate(dev, false);
}

static int ea3056_init(const struct device *dev)
{
	const struct ea3056_config *cfg = dev->config;
	bool enabled;
	int ret;

	if (!i2c_is_ready_dt(&cfg->bus)) {
		LOG_ERR("I2C bus is not ready");
		return -ENODEV;
	}
	ret = ea3056_get_enable_gate(dev, &enabled);
	if (ret != 0) {
		return ret;
	}
	regulator_common_data_init(dev);
	LOG_DBG("channel %u gate %s", cfg->channel, enabled ? "enabled" : "disabled");
	return regulator_common_init(dev, enabled);
}

static DEVICE_API(regulator, ea3056_api) = {
	.enable = ea3056_enable,
	.disable = ea3056_disable,
	.count_voltages = ea3056_count_voltages,
	.list_voltage = ea3056_list_voltage,
	.get_voltage = ea3056_get_voltage,
	.set_voltage = ea3056_set_voltage,
};

#define EA3056_RAIL(inst, node, child, index) \
	BUILD_ASSERT(DT_PROP(node, feedback_bottom_ohms) > 0, "EA3056 needs a lower resistor");      \
	BUILD_ASSERT(DT_PROP(node, feedback_top_ohms) > 0, "EA3056 needs an upper resistor");         \
	static const struct ea3056_config ea3056_cfg_##child##inst = {                              \
		.common = REGULATOR_DT_COMMON_CONFIG_INIT(node),                                    \
		.bus = I2C_DT_SPEC_INST_GET(inst),                                                  \
		.lock = &ea3056_lock_##inst,                                                        \
		.top_ohms = DT_PROP(node, feedback_top_ohms),                                        \
		.bottom_ohms = DT_PROP(node, feedback_bottom_ohms),                                  \
		.channel = index,                                                                  \
	};                                                                                         \
	static struct regulator_common_data ea3056_data_##child##inst;                              \
	DEVICE_DT_DEFINE(node, ea3056_init, NULL, &ea3056_data_##child##inst,                        \
			 &ea3056_cfg_##child##inst, POST_KERNEL, CONFIG_REGULATOR_EA3056_INIT_PRIORITY,    \
			 &ea3056_api);

#define EA3056_RAIL_IF(inst, child, index)                                                         \
	COND_CODE_1(DT_NODE_HAS_STATUS_OKAY(DT_INST_CHILD(inst, child)),                             \
		    (EA3056_RAIL(inst, DT_INST_CHILD(inst, child), child, index)), ())

#define EA3056_DEFINE(inst)                                                                        \
	K_MUTEX_DEFINE(ea3056_lock_##inst);                                                         \
	EA3056_RAIL_IF(inst, buck1, 0)                                                               \
	EA3056_RAIL_IF(inst, buck2, 1)                                                               \
	EA3056_RAIL_IF(inst, buck3, 2)                                                               \
	EA3056_RAIL_IF(inst, ldo, 3)

DT_INST_FOREACH_STATUS_OKAY(EA3056_DEFINE)
