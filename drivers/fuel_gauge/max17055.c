/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Maxim MAX17055 ModelGauge m5 EZ fuel gauge.
 *
 * The driver exposes the standard Zephyr fuel_gauge API.  Register access is
 * serialized by a per-instance mutex; every public entry point validates the
 * device pointer before touching it.
 *
 * Initialization policy:
 *   - Status.POR set: the model and learned values were lost.  The EZ model is
 *     written (DesignCap, dQAcc, dPAcc, IChgTerm, FullSOCThr, VEmpty and
 *     ModelCfg.Refresh), the refresh is awaited and POR is cleared.
 *   - Status.POR clear: learned values are retained.  The model registers are
 *     never rewritten; only Config/Config2 are applied when runtime
 *     configuration is enabled.
 *
 * Current is positive while charging and negative while discharging, in
 * microamperes.  Capacity is reported in microampere-hours.  Both use the
 * shunt resistor configured in devicetree.
 */

#define DT_DRV_COMPAT maxim_max17055_fuel_gauge

#include "max17055.h"

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/drivers/fuel_gauge/max17055.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(max17055, CONFIG_FUEL_GAUGE_LOG_LEVEL);

struct max17055_profile {
	uint16_t model_id;
	uint16_t design_capacity_mah;
	uint16_t empty_voltage_mv;
	uint16_t recovery_voltage_mv;
	uint16_t charge_voltage_mv;
	uint16_t full_soc_threshold_percent;
	uint32_t charge_term_current_ua;
	uint32_t sense_resistor_uohm;
} __packed;

struct max17055_config {
	struct i2c_dt_spec i2c;
	struct gpio_dt_spec alert_gpio;
	uint32_t sense_resistor_uohm;
	uint32_t charge_term_current_ua;
	uint16_t design_capacity_mah;
	uint16_t design_voltage_mv;
	uint16_t empty_voltage_mv;
	uint16_t recovery_voltage_mv;
	uint16_t charge_voltage_mv;
	uint8_t full_soc_threshold_percent;
	uint8_t model_id;
	bool external_thermistor;
};

struct max17055_data {
	const struct device *dev;
	struct k_mutex io_lock;
	struct k_work_delayable alert_work;
	struct gpio_callback alert_gpio_cb;
	max17055_alert_callback_t alert_cb;
	void *alert_user_data;
	uint32_t profile_crc;
	uint16_t devname;
	uint16_t last_alert;
	bool last_alert_valid;
	bool alert_enabled;
	bool model_configured;
	bool model_valid;
	bool por_at_boot;
};

static int max17055_read_word_locked(const struct device *dev, uint8_t reg,
				     uint16_t *value)
{
	const struct max17055_config *cfg = dev->config;
	uint8_t buf[2];
	int ret;

	ret = i2c_burst_read_dt(&cfg->i2c, reg, buf, sizeof(buf));
	if (ret < 0) {
		return ret;
	}

	*value = sys_get_le16(buf);
	return 0;
}

static int max17055_write_word_locked(const struct device *dev, uint8_t reg,
				      uint16_t value)
{
	const struct max17055_config *cfg = dev->config;
	uint8_t buf[3];

	buf[0] = reg;
	sys_put_le16(value, &buf[1]);

	return i2c_write_dt(&cfg->i2c, buf, sizeof(buf));
}

static int max17055_write_verify_locked(const struct device *dev, uint8_t reg,
					uint16_t value)
{
	uint16_t check;
	int ret = -EIO;

	for (int attempt = 0; attempt < MAX17055_IO_RETRIES; attempt++) {
		ret = max17055_write_word_locked(dev, reg, value);
		if (ret < 0) {
			continue;
		}
		k_msleep(1);
		ret = max17055_read_word_locked(dev, reg, &check);
		if (ret == 0 && check == value) {
			return 0;
		}
		ret = -EIO;
	}

	return ret;
}

static int max17055_wait_clear_locked(const struct device *dev, uint8_t reg,
				      uint16_t mask, int timeout_ms)
{
	uint16_t value;
	int elapsed;

	for (elapsed = 0; elapsed < timeout_ms; elapsed += 10) {
		if (max17055_read_word_locked(dev, reg, &value) == 0 &&
		    (value & mask) == 0) {
			return 0;
		}
		k_msleep(10);
	}

	return -ETIMEDOUT;
}

static int32_t max17055_round_div_s64(int64_t numerator, int64_t denominator)
{
	if (numerator >= 0) {
		numerator += denominator / 2;
	} else {
		numerator -= denominator / 2;
	}

	return (int32_t)(numerator / denominator);
}

static int32_t max17055_voltage_to_uv(uint16_t raw)
{
	return (int32_t)(((uint64_t)raw * MAX17055_VOLTAGE_LSB_NUM +
			  MAX17055_VOLTAGE_LSB_DEN / 2) /
			 MAX17055_VOLTAGE_LSB_DEN);
}

static int32_t max17055_current_to_ua(uint16_t raw,
				      const struct max17055_config *cfg)
{
	return max17055_round_div_s64((int64_t)(int16_t)raw *
					      MAX17055_CURRENT_LSB_UV,
				      cfg->sense_resistor_uohm);
}

static uint32_t max17055_capacity_to_uah(uint16_t raw,
					 const struct max17055_config *cfg)
{
	return (uint32_t)(((uint64_t)raw * MAX17055_CAPACITY_LSB_UV +
			   cfg->sense_resistor_uohm / 2) /
			  cfg->sense_resistor_uohm);
}

static uint16_t max17055_capacity_to_mah(uint16_t raw,
					 const struct max17055_config *cfg)
{
	uint64_t value = ((uint64_t)raw * MAX17055_CAPACITY_LSB_UV +
			  cfg->sense_resistor_uohm * 500U) /
			 (cfg->sense_resistor_uohm * 1000U);

	return (uint16_t)MIN(value, UINT16_MAX);
}

static int32_t max17055_temperature_to_mc(uint16_t raw)
{
	return max17055_round_div_s64((int64_t)(int16_t)raw * 1000,
				      MAX17055_TEMP_LSB_BITS);
}

static uint16_t max17055_temperature_to_dk(uint16_t raw)
{
	int32_t millicelsius = max17055_temperature_to_mc(raw);
	int64_t deci_kelvin = ((int64_t)millicelsius + 273150 + 50) / 100;

	return (uint16_t)CLAMP(deci_kelvin, 0, UINT16_MAX);
}

static uint32_t max17055_time_to_mins(uint16_t raw)
{
	/* One LSB is 5.625 s = 3/32 minute. */
	return (uint32_t)(((uint32_t)raw * 3U + 16U) / 32U);
}

static uint8_t max17055_percent(uint32_t numerator, uint32_t denominator)
{
	if (denominator == 0U) {
		return 0U;
	}

	return (uint8_t)MIN((numerator * 100U) / denominator, 100U);
}

static uint16_t max17055_design_capacity_raw(
	const struct max17055_config *cfg)
{
	return (uint16_t)(((uint64_t)cfg->design_capacity_mah *
			   cfg->sense_resistor_uohm +
			   2500U) /
			  5000U);
}

static uint16_t max17055_charge_term_raw(const struct max17055_config *cfg)
{
	return (uint16_t)(((uint64_t)cfg->charge_term_current_ua *
			   cfg->sense_resistor_uohm +
			   781250U) /
			  1562500U);
}

static uint16_t max17055_vempty_raw(const struct max17055_config *cfg)
{
	return (uint16_t)(((cfg->empty_voltage_mv / 10U) << 7) |
			  (cfg->recovery_voltage_mv / 40U));
}

static uint16_t max17055_fullsoc_thr_raw(const struct max17055_config *cfg)
{
	return (uint16_t)(((uint16_t)cfg->full_soc_threshold_percent << 8) |
			  0x0005U);
}

static uint32_t max17055_profile_crc_compute(
	const struct max17055_config *cfg)
{
	struct max17055_profile profile = {
		.model_id = cfg->model_id,
		.design_capacity_mah = cfg->design_capacity_mah,
		.empty_voltage_mv = cfg->empty_voltage_mv,
		.recovery_voltage_mv = cfg->recovery_voltage_mv,
		.charge_voltage_mv = cfg->charge_voltage_mv,
		.full_soc_threshold_percent = cfg->full_soc_threshold_percent,
		.charge_term_current_ua = cfg->charge_term_current_ua,
		.sense_resistor_uohm = cfg->sense_resistor_uohm,
	};

	return crc32_ieee((const uint8_t *)&profile, sizeof(profile));
}

static uint32_t max17055_learned_crc(
	const struct max17055_learned_params *params)
{
	struct max17055_learned_params copy = *params;

	copy.crc = 0;

	return crc32_ieee((const uint8_t *)&copy, sizeof(copy));
}

static int max17055_read_status_locked(const struct device *dev,
				       uint16_t *status)
{
	return max17055_read_word_locked(dev, MAX17055_REG_STATUS, status);
}

/*
 * Model values are read regardless of Status.Bst.  Bst is the AIN-based
 * battery-detection indication and can remain set when the board routes no
 * thermistor/AIN signal; presence is reported separately by the standard
 * FUEL_GAUGE_PRESENT_STATE property.  A real absence leaves the model values
 * stale, which the caller can reject based on PRESENT_STATE.
 */
static int max17055_read_measurement_locked(const struct device *dev,
					    uint8_t reg, uint16_t *raw)
{
	return max17055_read_word_locked(dev, reg, raw);
}

static int max17055_apply_runtime_locked(const struct device *dev)
{
	const struct max17055_config *cfg = dev->config;
	struct max17055_data *data = dev->data;
	uint16_t config;
	uint16_t config2;
	uint16_t new_config;
	uint16_t new_config2;
	int ret;

	ret = max17055_read_word_locked(dev, MAX17055_REG_CONFIG, &config);
	if (ret < 0) {
		return ret;
	}
	ret = max17055_read_word_locked(dev, MAX17055_REG_CONFIG2, &config2);
	if (ret < 0) {
		return ret;
	}

	new_config = config;
	if (cfg->external_thermistor) {
		new_config |= MAX17055_CONFIG_TSEL | MAX17055_CONFIG_TEN |
			      MAX17055_CONFIG_ETHRM;
	} else {
		/*
		 * Ten must stay set and ETHRM/FTHRM must be 1 for temperature
		 * measurements; TSel=0 selects the internal die temperature.
		 */
		new_config &= ~MAX17055_CONFIG_TSEL;
		new_config |= MAX17055_CONFIG_TEN | MAX17055_CONFIG_ETHRM;
	}

	if (data->alert_enabled) {
		new_config |= MAX17055_CONFIG_BEI | MAX17055_CONFIG_BER;
	} else {
		new_config &= ~(MAX17055_CONFIG_BEI | MAX17055_CONFIG_BER);
	}

	new_config2 = config2;
	if (data->alert_enabled) {
		new_config2 |= MAX17055_CONFIG2_DSOCEN;
	} else {
		new_config2 &= ~MAX17055_CONFIG2_DSOCEN;
	}

	if (new_config != config) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_CONFIG,
						   new_config);
		if (ret < 0) {
			return ret;
		}
	}
	if (new_config2 != config2) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_CONFIG2,
						   new_config2);
		if (ret < 0) {
			return ret;
		}
	}

	/*
	 * Enforce the devicetree profile parameters on every boot.  These are
	 * static cell parameters, not learned state; ModelCfg.Refresh resets
	 * VEmpty to its built-in default, and a boot that retained the model
	 * must still match the current profile.
	 */
	uint16_t check;

	ret = max17055_read_word_locked(dev, MAX17055_REG_ICHGTERM, &check);
	if (ret == 0 && check != max17055_charge_term_raw(cfg)) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_ICHGTERM,
						   max17055_charge_term_raw(cfg));
	}
	if (ret == 0) {
		ret = max17055_read_word_locked(dev, MAX17055_REG_FULLSOC_THR, &check);
		if (ret == 0 && check != max17055_fullsoc_thr_raw(cfg)) {
			ret = max17055_write_verify_locked(dev,
							   MAX17055_REG_FULLSOC_THR,
							   max17055_fullsoc_thr_raw(cfg));
		}
	}
	if (ret == 0) {
		ret = max17055_read_word_locked(dev, MAX17055_REG_VEMPTY, &check);
		if (ret == 0 && check != max17055_vempty_raw(cfg)) {
			ret = max17055_write_verify_locked(dev, MAX17055_REG_VEMPTY,
							   max17055_vempty_raw(cfg));
		}
	}

	return ret;
}

static int max17055_configure_model_locked(const struct device *dev, bool force)
{
	const struct max17055_config *cfg = dev->config;
	struct max17055_data *data = dev->data;
	uint16_t status;
	uint16_t fstat;
	uint16_t hibcfg;
	uint16_t design_raw;
	uint16_t dqacc;
	uint16_t dpacc;
	uint16_t ichgterm;
	uint16_t vempty;
	uint16_t fullsoc_thr;
	uint16_t modelcfg;
	uint16_t high_voltage;
	int ret;
	int restore_ret;

	ret = max17055_read_status_locked(dev, &status);
	if (ret < 0) {
		return ret;
	}
	if ((status & MAX17055_STATUS_POR) == 0U && !force) {
		return -EALREADY;
	}

	ret = max17055_read_word_locked(dev, MAX17055_REG_FSTAT, &fstat);
	if (ret < 0) {
		return ret;
	}
	ret = max17055_wait_clear_locked(dev, MAX17055_REG_FSTAT,
					 MAX17055_FSTAT_DNR,
					 MAX17055_DNR_TIMEOUT_MS);
	if (ret < 0) {
		LOG_ERR("model refresh did not become ready");
		return ret;
	}

	ret = max17055_read_word_locked(dev, MAX17055_REG_HIBCFG, &hibcfg);
	if (ret < 0) {
		return ret;
	}

	ret = max17055_write_word_locked(dev, MAX17055_REG_COMMAND,
					 MAX17055_COMMAND_WAKEUP);
	if (ret < 0) {
		goto restore_hibernate;
	}
	ret = max17055_write_word_locked(dev, MAX17055_REG_HIBCFG, 0x0000);
	if (ret < 0) {
		goto restore_hibernate;
	}
	ret = max17055_write_word_locked(dev, MAX17055_REG_COMMAND,
					 MAX17055_COMMAND_CLEAR);
	if (ret < 0) {
		goto restore_hibernate;
	}

	high_voltage = cfg->charge_voltage_mv > 4250U;
	design_raw = max17055_design_capacity_raw(cfg);
	if (design_raw == 0U) {
		LOG_ERR("design capacity converts to zero");
		ret = -EINVAL;
		goto restore_hibernate;
	}
	dqacc = design_raw / 32U;
	dpacc = (uint16_t)(((uint32_t)dqacc *
			    (high_voltage != 0U ? 51200U : 44138U)) /
			   design_raw);
	ichgterm = max17055_charge_term_raw(cfg);
	vempty = max17055_vempty_raw(cfg);
	fullsoc_thr = max17055_fullsoc_thr_raw(cfg);
	modelcfg = MAX17055_MODELCFG_REFRESH |
		   ((uint16_t)(cfg->model_id << MAX17055_MODELCFG_MODEL_SHIFT) &
		    MAX17055_MODELCFG_MODEL_MASK);
	if (high_voltage != 0U) {
		modelcfg |= MAX17055_MODELCFG_VCHG;
	}

	ret = max17055_write_verify_locked(dev, MAX17055_REG_DESIGNCAP,
					   design_raw);
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_DQACC,
						   dqacc);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_DPACC,
						   dpacc);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_ICHGTERM,
						   ichgterm);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev,
						   MAX17055_REG_FULLSOC_THR,
						   fullsoc_thr);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_VEMPTY,
						   vempty);
	}
	if (ret == 0) {
		ret = max17055_write_word_locked(dev, MAX17055_REG_MODELCFG,
						 modelcfg);
	}
	if (ret == 0) {
		ret = max17055_wait_clear_locked(dev, MAX17055_REG_MODELCFG,
						 MAX17055_MODELCFG_REFRESH,
						 MAX17055_MODEL_TIMEOUT_MS);
		if (ret < 0) {
			LOG_ERR("model refresh timed out");
		}
	}
	if (ret == 0) {
		/*
		 * ModelCfg.Refresh reloads profile parameters from the built-in
		 * model, including VEmpty.  Restore the devicetree values after the
		 * refresh so they are what the gauge uses.
		 */
		ret = max17055_write_verify_locked(dev, MAX17055_REG_ICHGTERM,
						   ichgterm);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_FULLSOC_THR,
						   fullsoc_thr);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_VEMPTY, vempty);
	}

restore_hibernate:
	restore_ret = max17055_write_verify_locked(dev, MAX17055_REG_HIBCFG,
						   hibcfg);
	if (ret == 0 && restore_ret < 0) {
		ret = restore_ret;
	}
	if (ret < 0) {
		return ret;
	}

	/*
	 * Runtime config is applied by the caller so a read-only test build can
	 * skip it.  Clear POR only after the model refresh completed, so a
	 * failed configuration is retried on the next boot.
	 */
	ret = max17055_read_status_locked(dev, &status);
	if (ret < 0) {
		return ret;
	}
	status &= ~MAX17055_STATUS_POR;
	ret = max17055_write_verify_locked(dev, MAX17055_REG_STATUS, status);
	if (ret < 0) {
		return ret;
	}

	data->model_configured = true;
	data->model_valid = true;
	k_msleep(MAX17055_OUTPUT_SETTLE_MS);

	LOG_INF("ModelGauge m5 EZ configured: %u mAh, %u mV empty, "
		"%u uA term, model %u",
		cfg->design_capacity_mah, cfg->empty_voltage_mv,
		cfg->charge_term_current_ua, cfg->model_id);

	return 0;
}

static int max17055_configure_model(const struct device *dev, bool force)
{
	struct max17055_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->io_lock, K_FOREVER);
	ret = max17055_configure_model_locked(dev, force);
	k_mutex_unlock(&data->io_lock);

	return ret;
}

static int max17055_get_property(const struct device *dev,
				 fuel_gauge_prop_t prop,
				 union fuel_gauge_prop_val *val)
{
	const struct max17055_config *cfg = dev->config;
	struct max17055_data *data = dev->data;
	uint16_t raw;
	uint16_t raw2;
	uint16_t status;
	int ret = 0;

	if (val == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->io_lock, K_FOREVER);

	switch (prop) {
	case FUEL_GAUGE_AVG_CURRENT_UA:
		ret = max17055_read_word_locked(dev, MAX17055_REG_AVG_CURRENT,
						&raw);
		if (ret == 0) {
			val->avg_current_ua = max17055_current_to_ua(raw, cfg);
		}
		break;
	case FUEL_GAUGE_CURRENT_UA:
		ret = max17055_read_word_locked(dev, MAX17055_REG_CURRENT, &raw);
		if (ret == 0) {
			val->current_ua = max17055_current_to_ua(raw, cfg);
		}
		break;
	case FUEL_GAUGE_CYCLE_COUNT:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_CYCLES,
						       &raw);
		if (ret == 0) {
			val->cycle_count = raw / 100U;
		}
		break;
	case FUEL_GAUGE_FLAGS:
		ret = max17055_read_word_locked(dev, MAX17055_REG_FSTAT, &raw);
		if (ret == 0) {
			val->flags = raw;
		}
		break;
	case FUEL_GAUGE_FULL_CHARGE_CAPACITY_UAH:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_FULLCAP_REP,
						       &raw);
		if (ret == 0) {
			val->full_charge_capacity_uah =
				max17055_capacity_to_uah(raw, cfg);
		}
		break;
	case FUEL_GAUGE_PRESENT_STATE:
		ret = max17055_read_status_locked(dev, &status);
		if (ret == 0) {
			/*
			 * Bst is the gauge's AIN-based battery-detection
			 * indication.  It can mean the pack is not connected
			 * or not recognized; it does not prove a physical
			 * absence on its own.
			 */
			val->present_state =
				(status & MAX17055_STATUS_BST) == 0U;
		}
		break;
	case FUEL_GAUGE_REMAINING_CAPACITY_UAH:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_REP_CAP,
						       &raw);
		if (ret == 0) {
			val->remaining_capacity_uah =
				max17055_capacity_to_uah(raw, cfg);
		}
		break;
	case FUEL_GAUGE_RUNTIME_TO_EMPTY_MINS:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev, MAX17055_REG_TTE,
						       &raw);
		if (ret == 0) {
			if (raw == UINT16_MAX) {
				ret = -ENODATA;
			} else {
				val->runtime_to_empty_mins =
					max17055_time_to_mins(raw);
			}
		}
		break;
	case FUEL_GAUGE_RUNTIME_TO_FULL_MINS:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev, MAX17055_REG_TTF,
						       &raw);
		if (ret == 0) {
			if (raw == UINT16_MAX) {
				ret = -ENODATA;
			} else {
				val->runtime_to_full_mins =
					max17055_time_to_mins(raw);
			}
		}
		break;
	case FUEL_GAUGE_ABSOLUTE_STATE_OF_CHARGE_PCT:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_REP_CAP,
						       &raw);
		if (ret == 0) {
			ret = max17055_read_word_locked(dev,
							MAX17055_REG_DESIGNCAP,
							&raw2);
		}
		if (ret == 0) {
			val->absolute_state_of_charge_pct =
				max17055_percent(raw, raw2);
		}
		break;
	case FUEL_GAUGE_RELATIVE_STATE_OF_CHARGE_PCT:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_REP_SOC,
						       &raw);
		if (ret == 0) {
			val->relative_state_of_charge_pct =
				(uint8_t)MIN(raw >> 8, 100U);
		}
		break;
	case FUEL_GAUGE_TEMPERATURE_DK:
		ret = max17055_read_word_locked(dev, MAX17055_REG_TEMP, &raw);
		if (ret == 0) {
			val->temperature_dk = max17055_temperature_to_dk(raw);
		}
		break;
	case FUEL_GAUGE_VOLTAGE_UV:
		ret = max17055_read_word_locked(dev, MAX17055_REG_VCELL, &raw);
		if (ret == 0) {
			val->voltage_uv = max17055_voltage_to_uv(raw);
		}
		break;
	case FUEL_GAUGE_STATUS:
		ret = max17055_read_status_locked(dev, &status);
		if (ret == 0) {
			val->fg_status = status;
		}
		break;
	case FUEL_GAUGE_DESIGN_CAPACITY:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_word_locked(dev, MAX17055_REG_DESIGNCAP,
						&raw);
		if (ret == 0) {
			val->design_cap = max17055_capacity_to_mah(raw, cfg);
		}
		break;
	case FUEL_GAUGE_DESIGN_VOLTAGE_MV:
		val->design_volt_mv = cfg->design_voltage_mv;
		break;
	case FUEL_GAUGE_STATE_OF_HEALTH:
		if (!data->model_valid) {
			ret = -ENODATA;
			break;
		}
		ret = max17055_read_measurement_locked(dev,
						       MAX17055_REG_FULLCAP_REP,
						       &raw);
		if (ret == 0) {
			ret = max17055_read_word_locked(dev,
							MAX17055_REG_DESIGNCAP,
							&raw2);
		}
		if (ret == 0) {
			val->state_of_health = max17055_percent(raw, raw2);
		}
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	k_mutex_unlock(&data->io_lock);

	return ret;
}

static int max17055_set_property(const struct device *dev,
				 fuel_gauge_prop_t prop,
				 union fuel_gauge_prop_val val)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(prop);
	ARG_UNUSED(val);

	return -ENOTSUP;
}

static bool max17055_is_valid(const struct device *dev);

static int max17055_get_buffer_property(const struct device *dev,
					fuel_gauge_prop_t prop, void *dst,
					size_t dst_len)
{
	if (!max17055_is_valid(dev) || dst == NULL) {
		return -EINVAL;
	}

	switch (prop) {
	case FUEL_GAUGE_DEVICE_NAME: {
		struct sbs_gauge_device_name *name = dst;
		static const char text[] = "MAX17055";

		if (dst_len < sizeof(*name)) {
			return -EINVAL;
		}
		memset(name, 0, sizeof(*name));
		name->device_name_length = sizeof(text) - 1U;
		memcpy(name->device_name, text, sizeof(text) - 1U);
		return 0;
	}
	case FUEL_GAUGE_MANUFACTURER_NAME: {
		struct sbs_gauge_manufacturer_name *name = dst;
		static const char text[] = "Maxim Integrated";

		if (dst_len < sizeof(*name)) {
			return -EINVAL;
		}
		memset(name, 0, sizeof(*name));
		name->manufacturer_name_length = sizeof(text) - 1U;
		memcpy(name->manufacturer_name, text, sizeof(text) - 1U);
		return 0;
	}
	case FUEL_GAUGE_DEVICE_CHEMISTRY: {
		struct sbs_gauge_device_chemistry *chem = dst;
		static const char text[] = "Li+";

		if (dst_len < sizeof(*chem)) {
			return -EINVAL;
		}
		memset(chem, 0, sizeof(*chem));
		chem->device_chemistry_length = sizeof(text) - 1U;
		memcpy(chem->device_chemistry, text, sizeof(text) - 1U);
		return 0;
	}
	default:
		return -ENOTSUP;
	}
}

static int max17055_battery_cutoff(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static DEVICE_API(fuel_gauge, max17055_driver_api) = {
	.get_property = max17055_get_property,
	.set_property = max17055_set_property,
	.get_buffer_property = max17055_get_buffer_property,
	.battery_cutoff = max17055_battery_cutoff,
};

static bool max17055_is_valid(const struct device *dev)
{
	return dev != NULL && dev->api == &max17055_driver_api;
}

int max17055_set_alert_callback(const struct device *dev,
				max17055_alert_callback_t callback,
				void *user_data)
{
	struct max17055_data *data;

	if (!max17055_is_valid(dev)) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->io_lock, K_FOREVER);
	data->alert_cb = callback;
	data->alert_user_data = user_data;
	k_mutex_unlock(&data->io_lock);

	return 0;
}

int max17055_get_last_alert(const struct device *dev, uint16_t *status)
{
	struct max17055_data *data;
	int ret = 0;

	if (!max17055_is_valid(dev) || status == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->io_lock, K_FOREVER);
	if (data->last_alert_valid) {
		*status = data->last_alert;
	} else {
		ret = -ENODATA;
	}
	k_mutex_unlock(&data->io_lock);

	return ret;
}

int max17055_configure(const struct device *dev, bool force)
{
	struct max17055_data *data;
	int ret;

	if (!max17055_is_valid(dev)) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->io_lock, K_FOREVER);
	ret = max17055_configure_model_locked(dev, force);
	if (ret == 0) {
		ret = max17055_apply_runtime_locked(dev);
	}
	k_mutex_unlock(&data->io_lock);

	return ret;
}

int max17055_apply_runtime_config(const struct device *dev)
{
	struct max17055_data *data;
	int ret;

	if (!max17055_is_valid(dev)) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->io_lock, K_FOREVER);
	ret = max17055_apply_runtime_locked(dev);
	k_mutex_unlock(&data->io_lock);

	return ret;
}

int max17055_learned_capture(const struct device *dev,
			     struct max17055_learned_params *params)
{
	const struct max17055_config *cfg;
	struct max17055_data *data;
	struct max17055_learned_params local = {
		.magic = MAX17055_LEARNED_MAGIC,
	};
	uint16_t values[6];
	static const uint8_t regs[] = {
		MAX17055_REG_RCOMP0,      MAX17055_REG_TEMPCO,
		MAX17055_REG_FULLCAP_NOM, MAX17055_REG_FULLCAP_REP,
		MAX17055_REG_CYCLES,      MAX17055_REG_REP_SOC,
	};
	int ret = 0;

	if (!max17055_is_valid(dev) || params == NULL) {
		return -EINVAL;
	}

	cfg = dev->config;
	data = dev->data;

	k_mutex_lock(&data->io_lock, K_FOREVER);
	for (size_t i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = max17055_read_word_locked(dev, regs[i], &values[i]);
		if (ret < 0) {
			break;
		}
	}
	k_mutex_unlock(&data->io_lock);

	if (ret < 0) {
		return ret;
	}

	local.rcomp0 = values[0];
	local.tempco = values[1];
	local.fullcap_nom = values[2];
	local.fullcap_rep = values[3];
	local.cycles = values[4];
	local.repsoc = values[5];
	local.profile_crc = data->profile_crc != 0U
				    ? data->profile_crc
				    : max17055_profile_crc_compute(cfg);
	local.crc = max17055_learned_crc(&local);
	memcpy(params, &local, sizeof(local));

	return 0;
}

bool max17055_learned_params_valid(const struct device *dev,
				   const struct max17055_learned_params *params)
{
	const struct max17055_config *cfg;
	struct max17055_learned_params copy;
	struct max17055_data *data;
	uint16_t design_raw;

	if (!max17055_is_valid(dev) || params == NULL) {
		return false;
	}

	memcpy(&copy, params, sizeof(copy));
	if (copy.magic != MAX17055_LEARNED_MAGIC) {
		return false;
	}

	cfg = dev->config;
	data = dev->data;
	if (copy.profile_crc != (data->profile_crc != 0U
					 ? data->profile_crc
					 : max17055_profile_crc_compute(cfg))) {
		return false;
	}
	if (copy.crc != max17055_learned_crc(&copy)) {
		return false;
	}

	design_raw = max17055_design_capacity_raw(cfg);
	if (design_raw == 0U || copy.rcomp0 == 0U || copy.tempco == 0U ||
	    copy.fullcap_nom == 0U || copy.fullcap_nom < design_raw / 10U ||
	    copy.fullcap_nom > design_raw * 2U || copy.fullcap_rep == 0U ||
	    copy.fullcap_rep > design_raw * 2U) {
		return false;
	}

	return true;
}

int max17055_learned_restore(const struct device *dev,
			     const struct max17055_learned_params *params,
			     bool force)
{
	struct max17055_data *data;
	struct max17055_learned_params copy;
	uint16_t mixsoc;
	uint16_t fullcap_nom;
	uint16_t mixcap;
	uint16_t dqacc;
	int ret;

	if (!max17055_is_valid(dev) || params == NULL) {
		return -EINVAL;
	}
	if (!max17055_learned_params_valid(dev, params)) {
		return -EINVAL;
	}

	memcpy(&copy, params, sizeof(copy));
	data = dev->data;

	k_mutex_lock(&data->io_lock, K_FOREVER);
	if (!force && !data->model_configured) {
		ret = -EALREADY;
		goto out;
	}

	ret = max17055_write_verify_locked(dev, MAX17055_REG_RCOMP0,
					   copy.rcomp0);
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_TEMPCO,
						   copy.tempco);
	}
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev,
						   MAX17055_REG_FULLCAP_NOM,
						   copy.fullcap_nom);
	}
	if (ret < 0) {
		goto out;
	}

	k_msleep(MAX17055_LEARNED_SETTLE_MS);

	ret = max17055_read_word_locked(dev, MAX17055_REG_MIXSOC, &mixsoc);
	if (ret == 0) {
		ret = max17055_read_word_locked(dev, MAX17055_REG_FULLCAP_NOM,
						&fullcap_nom);
	}
	if (ret < 0) {
		goto out;
	}

	mixcap = (uint16_t)(((uint64_t)mixsoc * fullcap_nom) / 25600U);
	if (mixcap == 0U) {
		mixcap = 1U;
	}
	ret = max17055_write_verify_locked(dev, MAX17055_REG_MIXCAP, mixcap);
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev,
						   MAX17055_REG_FULLCAP_REP,
						   copy.fullcap_rep);
	}
	if (ret < 0) {
		goto out;
	}

	dqacc = fullcap_nom / 16U;
	if (dqacc == 0U) {
		dqacc = 1U;
	}
	ret = max17055_write_verify_locked(dev, MAX17055_REG_DPACC,
					   MAX17055_LEARNED_DPACC);
	if (ret == 0) {
		ret = max17055_write_verify_locked(dev, MAX17055_REG_DQACC,
						   dqacc);
	}
	if (ret < 0) {
		goto out;
	}

	k_msleep(MAX17055_LEARNED_SETTLE_MS);

	ret = max17055_write_verify_locked(dev, MAX17055_REG_CYCLES,
					   copy.cycles);

out:
	k_mutex_unlock(&data->io_lock);

	return ret;
}

uint32_t max17055_profile_crc(const struct device *dev)
{
	const struct max17055_config *cfg;
	struct max17055_data *data;

	if (!max17055_is_valid(dev)) {
		return 0U;
	}

	cfg = dev->config;
	data = dev->data;

	return data->profile_crc != 0U ? data->profile_crc
				       : max17055_profile_crc_compute(cfg);
}

static void max17055_alert_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct max17055_data *data = CONTAINER_OF(dwork, struct max17055_data,
						  alert_work);
	const struct device *dev = data->dev;
	const struct max17055_config *cfg = dev->config;
	max17055_alert_callback_t callback;
	void *callback_data;
	uint16_t status;
	int ret;

	k_mutex_lock(&data->io_lock, K_FOREVER);
	ret = max17055_read_status_locked(dev, &status);
	if (ret < 0) {
		k_mutex_unlock(&data->io_lock);
		goto retry;
	}
	if ((status & MAX17055_STATUS_ALERT_MASK) == 0U) {
		k_mutex_unlock(&data->io_lock);
		return;
	}

	data->last_alert = status;
	data->last_alert_valid = true;
	ret = max17055_write_word_locked(dev, MAX17055_REG_STATUS,
					 status & ~MAX17055_STATUS_ALERT_MASK);
	if (ret < 0) {
		LOG_WRN("failed to clear Status alerts: %d", ret);
		goto retry;
	}

	callback = data->alert_cb;
	callback_data = data->alert_user_data;
	k_mutex_unlock(&data->io_lock);

	if (callback != NULL) {
		callback(dev, status, callback_data);
	}
	return;

retry:
	/*
	 * ALRT is level-held until Status is cleared.  If the read or clear
	 * failed, the line is still low and no new falling edge will arrive;
	 * retry from the work item instead of losing the alert.
	 */
	if (cfg->alert_gpio.port != NULL &&
	    gpio_pin_get_dt(&cfg->alert_gpio) > 0) {
		(void)k_work_reschedule(&data->alert_work, K_MSEC(10));
	}
}

static void max17055_alert_isr(const struct device *port,
			       struct gpio_callback *cb, gpio_port_pins_t pins)
{
	struct max17055_data *data = CONTAINER_OF(cb, struct max17055_data,
						  alert_gpio_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	(void)k_work_reschedule(&data->alert_work, K_NO_WAIT);
}

static int max17055_init(const struct device *dev)
{
	const struct max17055_config *cfg = dev->config;
	struct max17055_data *data = dev->data;
	uint16_t status;
	int ret;

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("I2C bus is not ready");
		return -ENODEV;
	}

	data->dev = dev;
	k_mutex_init(&data->io_lock);
	k_work_init_delayable(&data->alert_work, max17055_alert_work_handler);
	data->profile_crc = max17055_profile_crc_compute(cfg);
	data->alert_enabled = false;

	ret = max17055_read_word_locked(dev, MAX17055_REG_DEVNAME,
					&data->devname);
	if (ret < 0) {
		LOG_ERR("DevName read failed: %d", ret);
		return ret;
	}
	if (data->devname != MAX17055_DEVNAME_VALUE) {
		LOG_ERR("unexpected DevName 0x%04x", data->devname);
		return -ENODEV;
	}

	ret = max17055_read_status_locked(dev, &status);
	if (ret < 0) {
		LOG_ERR("Status read failed: %d", ret);
		return ret;
	}
	data->por_at_boot = (status & MAX17055_STATUS_POR) != 0U;
	data->model_valid = !data->por_at_boot;

	if (!data->por_at_boot) {
		ret = max17055_wait_clear_locked(dev, MAX17055_REG_FSTAT,
						 MAX17055_FSTAT_DNR,
						 MAX17055_DNR_TIMEOUT_MS);
		if (ret < 0) {
			LOG_WRN("model refresh not complete: %d", ret);
		}
	}

	if (data->por_at_boot) {
		if (IS_ENABLED(CONFIG_FUEL_GAUGE_MAX17055_INIT_MODEL)) {
			ret = max17055_configure_model(dev, false);
			if (ret < 0) {
				LOG_ERR("model configuration failed: %d", ret);
				goto out;
			}
		} else {
			LOG_WRN("POR set and model init disabled; "
				"fuel-gauge outputs are not valid");
		}
	} else {
		LOG_INF("POR clear; learned values retained");
	}

	if (cfg->alert_gpio.port != NULL) {
		bool callback_added = false;

		if (!gpio_is_ready_dt(&cfg->alert_gpio)) {
			LOG_WRN("alert GPIO is not ready; alerts disabled");
		} else {
			ret = gpio_pin_configure_dt(&cfg->alert_gpio, GPIO_INPUT);
			if (ret == 0) {
				gpio_init_callback(&data->alert_gpio_cb,
						   max17055_alert_isr,
						   BIT(cfg->alert_gpio.pin));
				ret = gpio_add_callback(cfg->alert_gpio.port,
							&data->alert_gpio_cb);
				callback_added = (ret == 0);
			}
			if (ret == 0) {
				ret = gpio_pin_interrupt_configure_dt(
					&cfg->alert_gpio,
					GPIO_INT_EDGE_FALLING);
			}
			if (ret == 0) {
				data->alert_enabled = true;
			} else {
				if (callback_added) {
					(void)gpio_pin_interrupt_configure_dt(
						&cfg->alert_gpio,
						GPIO_INT_DISABLE);
					(void)gpio_remove_callback(
						cfg->alert_gpio.port,
						&data->alert_gpio_cb);
				}
				LOG_WRN("alert GPIO setup failed: %d", ret);
			}
		}
	}

	if (data->alert_enabled &&
	    gpio_pin_get_dt(&cfg->alert_gpio) > 0) {
		/* Service an alert that was already asserted at boot. */
		(void)k_work_reschedule(&data->alert_work, K_NO_WAIT);
	}

	if (IS_ENABLED(CONFIG_FUEL_GAUGE_MAX17055_INIT_RUNTIME)) {
		/* Enable chip alerts only after the GPIO callback is installed. */
		ret = max17055_apply_runtime_config(dev);
		if (ret < 0) {
			if (data->alert_enabled) {
				(void)gpio_pin_interrupt_configure_dt(
					&cfg->alert_gpio, GPIO_INT_DISABLE);
				(void)gpio_remove_callback(
					cfg->alert_gpio.port,
					&data->alert_gpio_cb);
				data->alert_enabled = false;
			}
			LOG_ERR("runtime configuration failed: %d", ret);
			goto out;
		}
	}

	k_mutex_lock(&data->io_lock, K_FOREVER);
	(void)max17055_read_status_locked(dev, &status);
	k_mutex_unlock(&data->io_lock);

	LOG_INF("MAX17055 ready: DevName 0x%04x, status 0x%04x, "
		"model %s, alerts %s",
		data->devname, status,
		data->model_configured ? "configured" : "retained",
		data->alert_enabled ? "on" : "off");

	return 0;

out:
	return ret;
}

#define MAX17055_DEFINE(inst)                                                    \
	BUILD_ASSERT(DT_INST_PROP(inst, sense_resistor_micro_ohms) > 0,          \
		     "sense resistor must be non-zero");                         \
	BUILD_ASSERT(DT_INST_PROP(inst, design_capacity_mah) > 0,                \
		     "design capacity must be non-zero");                        \
	BUILD_ASSERT(DT_INST_PROP(inst, charge_term_current_ua) > 0,             \
		     "charge termination current must be non-zero");             \
	BUILD_ASSERT(DT_INST_PROP(inst, empty_voltage_mv) <                     \
			     DT_INST_PROP(inst, recovery_voltage_mv),            \
		     "empty voltage must be below recovery voltage");            \
	BUILD_ASSERT(DT_INST_PROP(inst, empty_voltage_mv) % 10 == 0,             \
		     "empty voltage must be a multiple of 10 mV");               \
	BUILD_ASSERT(DT_INST_PROP(inst, recovery_voltage_mv) % 40 == 0,          \
		     "recovery voltage must be a multiple of 40 mV");            \
	BUILD_ASSERT(DT_INST_PROP(inst, model_id) == 0 ||                        \
			     DT_INST_PROP(inst, model_id) == 2 ||                \
			     DT_INST_PROP(inst, model_id) == 6,                  \
		     "model-id must be 0, 2 or 6");                              \
	BUILD_ASSERT(((uint64_t)DT_INST_PROP(inst, design_capacity_mah) *        \
		      DT_INST_PROP(inst, sense_resistor_micro_ohms) / 5000U) <=   \
			     0xffffU,                                            \
		     "design capacity does not fit DesignCap");                  \
	BUILD_ASSERT(((uint64_t)DT_INST_PROP(inst, charge_term_current_ua) *     \
		      DT_INST_PROP(inst, sense_resistor_micro_ohms) +             \
		      781250U) /                                                 \
			     1562500U <=                                          \
			 0xffffU,                                                \
		     "charge termination current does not fit IChgTerm");        \
	BUILD_ASSERT(DT_INST_PROP(inst, empty_voltage_mv) / 10 <= 0x1ff,         \
		     "empty voltage does not fit VEmpty");                       \
	BUILD_ASSERT(DT_INST_PROP(inst, recovery_voltage_mv) / 40 <= 0x7f,       \
		     "recovery voltage does not fit VEmpty");                    \
	BUILD_ASSERT(DT_INST_PROP(inst, full_soc_threshold_percent) <= 100,      \
		     "full SOC threshold must be 0-100");                        \
	BUILD_ASSERT(DT_INST_PROP(inst, charge_voltage_mv) >= 2500 &&            \
			     DT_INST_PROP(inst, charge_voltage_mv) <= 4500,      \
		     "charge voltage must be 2500-4500 mV");                     \
	BUILD_ASSERT(DT_INST_PROP(inst, design_voltage_mv) >= 2500 &&            \
			     DT_INST_PROP(inst, design_voltage_mv) <= 4500,      \
		     "design voltage must be 2500-4500 mV");                     \
	static struct max17055_data max17055_data_##inst;                        \
	static const struct max17055_config max17055_config_##inst = {           \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                              \
		.alert_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, alert_gpios, {0}), \
		.sense_resistor_uohm =                                           \
			DT_INST_PROP(inst, sense_resistor_micro_ohms),           \
		.charge_term_current_ua =                                        \
			DT_INST_PROP(inst, charge_term_current_ua),              \
		.design_capacity_mah = DT_INST_PROP(inst, design_capacity_mah),  \
		.design_voltage_mv = DT_INST_PROP(inst, design_voltage_mv),      \
		.empty_voltage_mv = DT_INST_PROP(inst, empty_voltage_mv),        \
		.recovery_voltage_mv = DT_INST_PROP(inst, recovery_voltage_mv),  \
		.charge_voltage_mv = DT_INST_PROP(inst, charge_voltage_mv),      \
		.full_soc_threshold_percent =                                    \
			DT_INST_PROP(inst, full_soc_threshold_percent),          \
		.model_id = DT_INST_PROP(inst, model_id),                        \
		.external_thermistor = DT_INST_PROP(inst, external_thermistor),  \
	};                                                                       \
	DEVICE_DT_INST_DEFINE(inst, max17055_init, NULL, &max17055_data_##inst,  \
			      &max17055_config_##inst, POST_KERNEL,               \
			      CONFIG_FUEL_GAUGE_INIT_PRIORITY,                    \
			      &max17055_driver_api);

DT_INST_FOREACH_STATUS_OKAY(MAX17055_DEFINE)
