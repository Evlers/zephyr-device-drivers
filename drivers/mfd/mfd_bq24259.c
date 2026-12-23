/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TI BQ24259 MFD parent.
 *
 * Owns the I2C device, the register mutex and the chip identification shared
 * by the charger and regulator children.  It also exposes the standard
 * regulator parent ship_mode operation for BATFET disconnect.
 */

#define DT_DRV_COMPAT ti_bq24259

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/mfd/bq24259.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(bq24259_mfd, CONFIG_MFD_LOG_LEVEL);

struct bq24259_mfd_config {
	struct i2c_dt_spec i2c;
	uint32_t sys_min_uv;
};

struct bq24259_setting {
	uint8_t mask;
	uint8_t value;
};

struct bq24259_mfd_data {
	struct k_mutex lock;
	struct bq24259_setting settings[BQ24259_REG_MISC_CTRL + 1U];
	int64_t watchdog_deadline_ms;
	uint32_t watchdog_ms;
	bool restore_pending;
	bool charge_enabled;
	bool charge_known;
	bool otg_requested;
	uint8_t saved_hiz;
};

static int bq24259_read_locked(const struct device *dev, uint8_t reg,
			       uint8_t *val)
{
	const struct bq24259_mfd_config *cfg = dev->config;

	return i2c_reg_read_byte_dt(&cfg->i2c, reg, val);
}

static int bq24259_write_locked(const struct device *dev, uint8_t reg,
				uint8_t val)
{
	const struct bq24259_mfd_config *cfg = dev->config;

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	return i2c_reg_write_byte_dt(&cfg->i2c, reg, val);
}

/* Do not replay a self-clearing command read during an unrelated update. */
static uint8_t bq24259_command_bits(uint8_t reg)
{
	switch (reg) {
	case BQ24259_REG_PWRON_CFG:
		return BQ24259_REG_RESET | BQ24259_WDT_RESET;
	case BQ24259_REG_MISC_CTRL:
		return BQ24259_INPUT_REDETECT;
	default:
		return 0U;
	}
}

static int bq24259_update_locked(const struct device *dev, uint8_t reg,
				 uint8_t mask, uint8_t val)
{
	uint8_t old;
	int ret;

	ret = bq24259_read_locked(dev, reg, &old);
	if (ret != 0) {
		return ret;
	}

	if (reg == BQ24259_REG_MISC_CTRL && (old & BQ24259_INPUT_REDETECT) != 0U &&
	    (mask & BQ24259_INPUT_REDETECT) == 0U) {
		return -EBUSY;
	}

	old = (old & (uint8_t)~(mask | bq24259_command_bits(reg))) | (val & mask);

	return bq24259_write_locked(dev, reg, old);
}

static void bq24259_remember_setting(struct bq24259_mfd_data *data, uint8_t reg,
				     uint8_t mask, uint8_t value)
{
	struct bq24259_setting *setting = &data->settings[reg];

	setting->mask |= mask;
	setting->value = (setting->value & (uint8_t)~mask) | (value & mask);
}

static int bq24259_watchdog_kick_locked(const struct device *dev)
{
	/* REG01[6] self-clears and consecutive resets must be at least 20 us apart. */
	k_busy_wait(30);
	return bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG,
				     BQ24259_WDT_RESET, BQ24259_WDT_RESET);
}

static int bq24259_restore_config_locked(const struct device *dev, uint8_t suppress_modes)
{
	struct bq24259_mfd_data *data = dev->data;
	const uint8_t mode_mask = BQ24259_OTG_CONFIG | BQ24259_CHG_CONFIG;
	uint8_t mode = data->charge_enabled ? BQ24259_CHG_CONFIG : 0U;
	int ret;

	/* Stop the default charge cycle before restoring any limits. */
	ret = bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG, mode_mask, 0U);
	for (uint8_t reg = 0U; ret == 0 && reg < ARRAY_SIZE(data->settings); reg++) {
		const struct bq24259_setting *setting = &data->settings[reg];

		if (setting->mask != 0U) {
			ret = bq24259_update_locked(dev, reg, setting->mask, setting->value);
		}
	}
	if (ret != 0) {
		return ret;
	}

	if (data->otg_requested) {
		uint8_t status;

		ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, &status);
		if (ret != 0) {
			return ret;
		}
		/* External VBUS may have been attached while the host was away. */
		mode = (status & BQ24259_PG_STAT) == 0U ? BQ24259_OTG_CONFIG : 0U;
		mode &= (uint8_t)~suppress_modes;
		ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, BQ24259_EN_HIZ,
					    mode != 0U ? 0U : data->saved_hiz);
		if (ret != 0) {
			return ret;
		}
	}

	ret = bq24259_watchdog_kick_locked(dev);
	if (ret == 0) {
		ret = bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG, mode_mask,
					    mode & (uint8_t)~suppress_modes);
	}
	if (ret == 0) {
		data->watchdog_deadline_ms = k_uptime_get() + data->watchdog_ms;
		data->restore_pending = false;
		LOG_WRN("restored configuration after watchdog expiry");
	}

	return ret;
}

static int bq24259_prepare_write_locked(const struct device *dev, uint8_t suppress_modes)
{
	struct bq24259_mfd_data *data = dev->data;

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	if (data->watchdog_ms != 0U &&
	    (data->restore_pending || k_uptime_get() >= data->watchdog_deadline_ms)) {
		data->restore_pending = true;
		return bq24259_restore_config_locked(dev, suppress_modes);
	}

	return 0;
}

int bq24259_reg_read(const struct device *dev, uint8_t reg, uint8_t *val)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL || val == NULL) {
		return -EINVAL;
	}

	if (reg == BQ24259_REG_NEW_FAULT && IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, reg, val);
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_reg_write(const struct device *dev, uint8_t reg, uint8_t val)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_write_locked(dev, reg, val);
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_check_termination_locked(const struct device *dev, uint8_t reg,
					     uint8_t set_bits)
{
	uint8_t check_reg;
	uint8_t check_mask;
	uint8_t current;
	int ret;

	if (reg == BQ24259_REG_TERM_TIMER && (set_bits & BQ24259_EN_TERM) != 0U) {
		check_reg = BQ24259_REG_CHG_CUR_CTRL;
		check_mask = BQ24259_FORCE_20PCT;
	} else if (reg == BQ24259_REG_CHG_CUR_CTRL && (set_bits & BQ24259_FORCE_20PCT) != 0U) {
		check_reg = BQ24259_REG_TERM_TIMER;
		check_mask = BQ24259_EN_TERM;
	} else {
		return 0;
	}

	ret = bq24259_read_locked(dev, check_reg, &current);
	if (ret == 0 && (current & check_mask) != 0U) {
		ret = -EBUSY;
	}

	return ret;
}

int bq24259_reg_update(const struct device *dev, uint8_t reg, uint8_t mask, uint8_t val)
{
	struct bq24259_mfd_data *data;
	uint8_t save_mask = mask & (uint8_t)~bq24259_command_bits(reg);
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_check_termination_locked(dev, reg, mask & val);
	}
	if (ret == 0) {
		ret = bq24259_update_locked(dev, reg, mask, val);
	}
	if (ret == 0 && reg < ARRAY_SIZE(data->settings)) {
		/* Power mode, reset commands and the watchdog have dedicated controls. */
		if (reg == BQ24259_REG_PWRON_CFG) {
			save_mask &= BQ24259_SYS_MIN_MASK | BQ24259_BOOST_LIM;
		} else if (reg == BQ24259_REG_TERM_TIMER) {
			save_mask &= (uint8_t)~BQ24259_WATCHDOG_MASK;
		}
		bq24259_remember_setting(data, reg, save_mask, val);
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_get_system_min_voltage(const struct device *dev, uint32_t *uv)
{
	uint8_t value;
	int ret;

	if (uv == NULL) {
		return -EINVAL;
	}

	ret = bq24259_reg_read(dev, BQ24259_REG_PWRON_CFG, &value);
	if (ret == 0) {
		*uv = BQ24259_SYS_MIN_BASE_UV +
		      FIELD_GET(BQ24259_SYS_MIN_MASK, value) * BQ24259_SYS_MIN_STEP_UV;
	}

	return ret;
}

int bq24259_read_fault_pair(const struct device *dev, uint8_t *first, uint8_t *second,
			  bool *first_valid)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL || first == NULL || second == NULL || first_valid == NULL) {
		return -EINVAL;
	}

	*first_valid = false;
	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_NEW_FAULT, first);
	if (ret == 0) {
		*first_valid = true;
		ret = bq24259_read_locked(dev, BQ24259_REG_NEW_FAULT, second);
		/* REG09[7] in the live result indicates default mode. */
		if (ret == 0 && (*second & BIT(7)) != 0U && data->watchdog_ms != 0U) {
			data->restore_pending = true;
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_watchdog_set(const struct device *dev, uint32_t timeout_ms)
{
	struct bq24259_mfd_data *data;
	uint8_t code;
	uint8_t power = 0U;
	int ret;

	switch (timeout_ms) {
	case 0U:
		code = 0U;
		break;
	case BQ24259_WATCHDOG_40S:
		code = 1U;
		break;
	case BQ24259_WATCHDOG_80S:
		code = 2U;
		break;
	case BQ24259_WATCHDOG_160S:
		code = 3U;
		break;
	default:
		return -EINVAL;
	}

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0 && timeout_ms != 0U) {
		ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	}
	if (ret == 0) {
		ret = bq24259_update_locked(dev, BQ24259_REG_TERM_TIMER, BQ24259_WATCHDOG_MASK,
					    0U);
	}
	if (ret == 0 && timeout_ms != 0U) {
		/* TI specifies disabling the timer before selecting a new period. */
		ret = bq24259_update_locked(dev, BQ24259_REG_TERM_TIMER, BQ24259_WATCHDOG_MASK,
					    code << BQ24259_WATCHDOG_SHIFT);
		if (ret != 0 && data->watchdog_ms != 0U) {
			data->restore_pending = true;
		}
	}
	if (ret == 0) {
		bq24259_remember_setting(data, BQ24259_REG_TERM_TIMER, BQ24259_WATCHDOG_MASK,
					 code << BQ24259_WATCHDOG_SHIFT);
		if (timeout_ms != 0U) {
			bq24259_remember_setting(data, BQ24259_REG_PWRON_CFG, BQ24259_BOOST_LIM,
						 power);
		}
		data->watchdog_ms = timeout_ms;
		data->watchdog_deadline_ms = k_uptime_get() + timeout_ms;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_watchdog_refresh(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0 && data->watchdog_ms != 0U) {
		ret = bq24259_watchdog_kick_locked(dev);
		if (ret == 0) {
			data->watchdog_deadline_ms = k_uptime_get() + data->watchdog_ms;
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_charge_set(const struct device *dev, bool enable)
{
	struct bq24259_mfd_data *data;
	uint8_t power;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, enable ? 0U : BQ24259_CHG_CONFIG);
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	}
	if (ret == 0 && enable) {
		if (data->otg_requested) {
			ret = -EBUSY;
		} else if ((power & BQ24259_OTG_CONFIG) != 0U) {
			uint8_t status;

			/*
			 * OTG_CONFIG can survive a SoC reset while an external
			 * VBUS is present.  It is not an active boost session
			 * then, but leaving the bit set blocks charging.
			 */
			ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, &status);
			if (ret == 0) {
				if (FIELD_GET(BQ24259_VBUS_STAT_MASK, status) ==
				    BQ24259_VBUS_OTG) {
					ret = -EBUSY;
				} else {
					power &= (uint8_t)~BQ24259_OTG_CONFIG;
				}
			}
		}
	}
	if (ret == 0) {
		power &= (uint8_t)~(BQ24259_CHG_CONFIG | BQ24259_REG_RESET | BQ24259_WDT_RESET);
		power |= enable ? BQ24259_CHG_CONFIG : 0U;
		ret = bq24259_write_locked(dev, BQ24259_REG_PWRON_CFG, power);
		if (ret == 0) {
			data->charge_enabled = enable;
			data->charge_known = true;
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_read_config(const struct device *dev, uint8_t reg, uint8_t *value)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL || value == NULL || reg > BQ24259_REG_MISC_CTRL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_read_locked(dev, reg, value);
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_input_set_hiz(const struct device *dev, bool enable)
{
	struct bq24259_mfd_data *data;
	uint8_t power;
	uint8_t hiz = enable ? BQ24259_EN_HIZ : 0U;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	}
	if (ret == 0 && (data->otg_requested || (power & BQ24259_OTG_CONFIG) != 0U)) {
		ret = -EBUSY;
	}
	if (ret == 0) {
		ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, BQ24259_EN_HIZ, hiz);
	}
	if (ret == 0) {
		bq24259_remember_setting(data, BQ24259_REG_INPUT_SRC_CTRL, BQ24259_EN_HIZ, hiz);
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_input_redetect(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	uint8_t status;
	uint8_t power;
	uint8_t input;
	uint8_t misc;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	}
	if (ret == 0 && (data->otg_requested || (power & BQ24259_OTG_CONFIG) != 0U)) {
		ret = -EBUSY;
	}
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, &status);
	}
	if (ret == 0 && (status & BQ24259_PG_STAT) == 0U) {
		ret = -ENOLINK;
	}
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, &input);
	}
	if (ret == 0 && (input & BQ24259_EN_HIZ) != 0U) {
		ret = -EBUSY;
	}
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_MISC_CTRL, &misc);
	}
	if (ret == 0 && (misc & BQ24259_INPUT_REDETECT) != 0U) {
		ret = -EBUSY;
	}
	if (ret == 0) {
		ret = bq24259_write_locked(dev, BQ24259_REG_MISC_CTRL, misc | BQ24259_INPUT_REDETECT);
		/* Detection replaces the prior runtime or boot IINLIM request. */
		if (ret == 0) {
			data->settings[BQ24259_REG_INPUT_SRC_CTRL].mask &= (uint8_t)~BQ24259_IINLIM_MASK;
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_otg_enable(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	uint8_t status;
	uint8_t input;
	uint8_t power;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret != 0) {
		goto unlock;
	}

	ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, &status);
	if (ret != 0) {
		goto unlock;
	}
	if ((status & BQ24259_PG_STAT) != 0U) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	if (ret != 0) {
		goto unlock;
	}
	if ((power & BQ24259_OTG_CONFIG) != 0U) {
		ret = 0;
		goto unlock;
	}

	ret = bq24259_read_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, &input);
	if (ret != 0) {
		goto unlock;
	}
	if ((input & BQ24259_EN_HIZ) != 0U) {
		ret = bq24259_write_locked(dev, BQ24259_REG_INPUT_SRC_CTRL,
					    input & (uint8_t)~BQ24259_EN_HIZ);
		if (ret != 0) {
			goto unlock;
		}
	}

	ret = bq24259_write_locked(dev, BQ24259_REG_PWRON_CFG,
				    (power & (uint8_t)~(BQ24259_CHG_CONFIG | BQ24259_REG_RESET |
							BQ24259_WDT_RESET)) | BQ24259_OTG_CONFIG);
	if (ret == 0) {
		data->otg_requested = true;
		data->saved_hiz = input & BQ24259_EN_HIZ;
		data->charge_enabled = (power & BQ24259_CHG_CONFIG) != 0U;
		data->charge_known = true;
		bq24259_remember_setting(data, BQ24259_REG_PWRON_CFG, BQ24259_BOOST_LIM, power);
	} else if ((input & BQ24259_EN_HIZ) != 0U) {
		int restore_ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL,
							 BQ24259_EN_HIZ, input);

		if (restore_ret != 0) {
			LOG_ERR("OTG enable failed to restore HIZ: %d", restore_ret);
		}
	}

unlock:
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_otg_disable(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, BQ24259_CHG_CONFIG | BQ24259_OTG_CONFIG);
	if (ret != 0) {
		goto unlock;
	}

	if (data->otg_requested) {
		ret = bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG,
					    BQ24259_OTG_CONFIG | BQ24259_CHG_CONFIG, 0U);
		if (ret == 0) {
			ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, BQ24259_EN_HIZ,
						    data->saved_hiz);
		}
	}
	if (ret == 0) {
		uint8_t mask = BQ24259_OTG_CONFIG;

		if (data->charge_known) {
			mask |= BQ24259_CHG_CONFIG;
		}
		ret = bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG, mask,
					    data->charge_enabled ? BQ24259_CHG_CONFIG : 0U);
		if (ret == 0) {
			data->otg_requested = false;
		}
	}

unlock:
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_otg_is_enabled(const struct device *dev, bool *enabled)
{
	struct bq24259_mfd_data *data;
	uint8_t power;
	uint8_t status;
	int ret;

	if (dev == NULL || enabled == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_PWRON_CFG, &power);
	if (ret == 0 && (power & BQ24259_OTG_CONFIG) == 0U) {
		*enabled = false;
	} else if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS,
					  &status);
		if (ret == 0) {
			*enabled = FIELD_GET(BQ24259_VBUS_STAT_MASK, status) ==
				   BQ24259_VBUS_OTG;
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_batfet_enable(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_prepare_write_locked(dev, 0U);
	if (ret == 0) {
		ret = bq24259_update_locked(dev, BQ24259_REG_MISC_CTRL, BQ24259_BATFET_DIS, 0U);
		if (ret == 0) {
			bq24259_remember_setting(data, BQ24259_REG_MISC_CTRL,
						 BQ24259_BATFET_DIS, 0U);
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_batfet_is_enabled(const struct device *dev, bool *enabled)
{
	struct bq24259_mfd_data *data;
	uint8_t value;
	int ret;

	if (dev == NULL || enabled == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_MISC_CTRL, &value);
	if (ret == 0) {
		*enabled = (value & BQ24259_BATFET_DIS) == 0U;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_enter_ship_mode(const struct device *dev)
{
	struct bq24259_mfd_data *data;
	int ret;

	if (dev == NULL) {
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	/* Ship mode takes precedence over any pending watchdog recovery. */
	ret = bq24259_update_locked(dev, BQ24259_REG_PWRON_CFG,
				    BQ24259_OTG_CONFIG | BQ24259_CHG_CONFIG, 0U);
	if (ret == 0) {
		data->otg_requested = false;
		data->charge_enabled = false;
		data->charge_known = true;
		ret = bq24259_update_locked(dev, BQ24259_REG_TERM_TIMER, BQ24259_WATCHDOG_MASK, 0U);
	}
	if (ret == 0) {
		data->watchdog_ms = 0U;
		data->restore_pending = false;
		bq24259_remember_setting(data, BQ24259_REG_TERM_TIMER, BQ24259_WATCHDOG_MASK, 0U);
		ret = bq24259_update_locked(dev, BQ24259_REG_MISC_CTRL,
					    BQ24259_BATFET_DIS, BQ24259_BATFET_DIS);
		if (ret == 0) {
			bq24259_remember_setting(data, BQ24259_REG_MISC_CTRL,
						 BQ24259_BATFET_DIS, BQ24259_BATFET_DIS);
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_mfd_ship_mode(const struct device *dev)
{
	return bq24259_enter_ship_mode(dev);
}

static DEVICE_API(regulator_parent, bq24259_mfd_api) = {
	.ship_mode = bq24259_mfd_ship_mode,
};

static int bq24259_mfd_init(const struct device *dev)
{
	const struct bq24259_mfd_config *cfg = dev->config;
	struct bq24259_mfd_data *data = dev->data;
	uint8_t value;
	uint8_t part;
	int ret = -ENODEV;

	k_mutex_init(&data->lock);

	if (!i2c_is_ready_dt(&cfg->i2c)) {
		LOG_ERR("I2C device is not ready");
		return -ENODEV;
	}

	for (int attempt = 0; attempt < CONFIG_MFD_BQ24259_INIT_RETRIES;
	     ++attempt) {
		ret = bq24259_read_locked(dev, BQ24259_REG_VENDOR_REV, &value);
		if (ret == 0) {
			part = FIELD_GET(BQ24259_PN_MASK, value);
			if (part == BQ24259_PN_BQ24259) {
				LOG_INF("BQ24259 detected, revision %u", value & 0x07U);
				if (cfg->sys_min_uv == 0U ||
				    IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
					return 0;
				}

				uint32_t sel = (cfg->sys_min_uv - BQ24259_SYS_MIN_BASE_UV) /
					       BQ24259_SYS_MIN_STEP_UV;

				return bq24259_reg_update(dev, BQ24259_REG_PWRON_CFG,
							  BQ24259_SYS_MIN_MASK,
							  FIELD_PREP(BQ24259_SYS_MIN_MASK, sel));
			}

			LOG_ERR("unexpected part number 0x%02x (REG0A=0x%02x)",
				part, value);
			ret = -ENODEV;
		}

		k_msleep(1);
	}

	LOG_ERR("BQ24259 identification failed: %d", ret);

	return ret;
}

#define BQ24259_MFD_DEFINE(inst)						\
	static struct bq24259_mfd_data bq24259_mfd_data_##inst;			\
	static const struct bq24259_mfd_config bq24259_mfd_config_##inst = {	\
		.i2c = I2C_DT_SPEC_INST_GET(inst),				\
		.sys_min_uv = DT_INST_PROP_OR(inst, system_min_microvolt, 0),	\
	};									\
	DEVICE_DT_INST_DEFINE(inst, bq24259_mfd_init, NULL,			\
			      &bq24259_mfd_data_##inst,				\
			      &bq24259_mfd_config_##inst, POST_KERNEL,		\
			      CONFIG_MFD_INIT_PRIORITY, &bq24259_mfd_api);

DT_INST_FOREACH_STATUS_OKAY(BQ24259_MFD_DEFINE)
