/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TI BQ24259 I2C-controlled 2 A single-cell battery charger.
 *
 * The driver exposes the standard Zephyr charger API for input/charge limits,
 * status, health and charge enable.  OTG boost and BATFET are regulator
 * children of the same parent; only the latched/current fault pair and
 * watchdog controls use the device-specific properties in
 * <zephyr/drivers/charger/bq24259.h>.
 *
 * Register access is serialized by the parent MFD mutex; the charger's own
 * mutex protects the cached fault state and notifier registration.  The
 * BQ24259 has several read-modify-write registers and the charger API may be
 * called from application threads while the INT work and the poll work access
 * the same device.  Register 09h has a two-read protocol; the MFD pair-read
 * keeps those reads adjacent with respect to every child driver.
 *
 * The BQ24259 INT pin is an open-drain, active-low 256 us pulse.  An optional
 * int-gpios property schedules a poll pass on the falling edge; without it,
 * status and faults are polled at a configurable interval.  If the line is
 * shared with another device, periodic polling remains the fallback for
 * pulses swallowed while the line is held low.
 */

#define DT_DRV_COMPAT ti_bq24259_charger

#include <zephyr/device.h>
#include <zephyr/drivers/charger.h>
#include <zephyr/drivers/charger/bq24259.h>
#include <zephyr/drivers/mfd/bq24259.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(bq24259_charger, CONFIG_CHARGER_LOG_LEVEL);

struct bq24259_boot_option {
	enum bq24259_charger_property property;
	int32_t value;
};

struct bq24259_config {
	const struct device *mfd;
	struct gpio_dt_spec int_gpio;
	const struct bq24259_boot_option *boot_options;
	size_t boot_option_count;
	uint32_t ichg_ua;
	uint32_t vreg_uv;
	uint32_t iprechg_ua;
	uint32_t iterm_ua;
	uint32_t iinlim_ua;
	uint32_t vindpm_uv;
	uint32_t watchdog_ms;
	uint32_t poll_ms;
	bool iinlim_set;
	bool vindpm_set;
	bool disable_hiz;
	bool fault_interrupts;
	bool charge_enable;
	bool force_20_percent;
};

struct bq24259_data {
	const struct device *dev;
	struct k_mutex lock;
	struct k_work_delayable poll_work;
	struct k_work_delayable wdog_work;
	struct gpio_callback int_cb;
	bq24259_fault_callback_t fault_cb;
	void *fault_user_data;
	charger_status_notifier_t status_cb;
	charger_online_notifier_t online_cb;
	uint32_t watchdog_ms;
	uint32_t poll_errors;
	uint8_t latched_faults;
	uint8_t current_faults;
	uint8_t normal_iprechg_sel;
	bool latched_fault_valid;
	bool current_fault_valid;
	bool fault_retry;
	bool last_valid;
	bool int_enabled;
	enum charger_status last_status;
	enum charger_online last_online;
};

static const uint32_t bq24259_iinlim_table[] = {
	100000, 150000, 500000, 900000, 1000000, 1500000, 2000000, 3000000,
};

/* Rev B Table 9, IPRECHG 0000..1111. */
static const uint16_t bq24259_iprechg_table_ma[] = {
	128, 128, 256, 384, 512, 768, 896, 1024,
	1152, 1280, 1408, 1536, 1664, 1792, 1920, 2048,
};

static int bq24259_read_locked(const struct device *dev, uint8_t reg, uint8_t *value)
{
	const struct bq24259_config *cfg = dev->config;

	return bq24259_reg_read(cfg->mfd, reg, value);
}

static int bq24259_update_locked(const struct device *dev, uint8_t reg, uint8_t mask,
				 uint8_t value)
{
	const struct bq24259_config *cfg = dev->config;

	return bq24259_reg_update(cfg->mfd, reg, mask, value);
}

static uint32_t bq24259_nearest_sel(uint32_t value, uint32_t base, uint32_t step,
				    uint32_t max_sel)
{
	uint32_t sel = (value - base + step / 2U) / step;

	return MIN(sel, max_sel);
}

/*
 * Input current limit is a ceiling: never program a value above the request.
 * 501 mA therefore selects the 500 mA step, not 900 mA.
 */
static uint32_t bq24259_iinlim_sel(uint32_t ua)
{
	uint32_t sel = 0U;

	for (uint32_t i = 1U; i < ARRAY_SIZE(bq24259_iinlim_table); i++) {
		if (bq24259_iinlim_table[i] > ua) {
			break;
		}
		sel = i;
	}

	return sel;
}

/*
 * Precharge current is also a ceiling.  The table has duplicate 128 mA
 * entries (0000 and 0001); selecting from the top keeps 128 mA on 0001, which
 * is the reset value; selecting from the top keeps 128 mA on 0001.
 */
static uint32_t bq24259_iprechg_sel(uint32_t ua)
{
	uint32_t sel = BQ24259_IPRECHG_MAX_SEL;

	while (sel > 0U && (uint32_t)bq24259_iprechg_table_ma[sel] * 1000U > ua) {
		sel--;
	}

	return sel;
}

static uint32_t bq24259_iprechg_ua(uint32_t sel)
{
	return (uint32_t)bq24259_iprechg_table_ma[sel] * 1000U;
}

static bool bq24259_is_online(uint8_t status)
{
	uint8_t vbus = FIELD_GET(BQ24259_VBUS_STAT_MASK, status);

	return (vbus == BQ24259_VBUS_HOST || vbus == BQ24259_VBUS_ADAPTER) &&
	       (status & BQ24259_PG_STAT) != 0U;
}

static enum charger_online bq24259_online_from_status(uint8_t status)
{
	return bq24259_is_online(status) ? CHARGER_ONLINE_FIXED : CHARGER_ONLINE_OFFLINE;
}

static enum charger_status bq24259_status_from_status(uint8_t status)
{
	uint8_t vbus = FIELD_GET(BQ24259_VBUS_STAT_MASK, status);
	uint8_t chrg = FIELD_GET(BQ24259_CHRG_STAT_MASK, status);

	if (vbus == BQ24259_VBUS_OTG) {
		return CHARGER_STATUS_DISCHARGING;
	}

	switch (chrg) {
	case 1U:
	case 2U:
		return CHARGER_STATUS_CHARGING;
	case 3U:
		return CHARGER_STATUS_FULL;
	default:
		return bq24259_is_online(status) ? CHARGER_STATUS_NOT_CHARGING
						 : CHARGER_STATUS_DISCHARGING;
	}
}

static enum charger_charge_type bq24259_charge_type_from_status(uint8_t status)
{
	uint8_t chrg = FIELD_GET(BQ24259_CHRG_STAT_MASK, status);

	switch (chrg) {
	case 1U:
		return CHARGER_CHARGE_TYPE_TRICKLE;
	case 2U:
		return CHARGER_CHARGE_TYPE_FAST;
	default:
		return CHARGER_CHARGE_TYPE_NONE;
	}
}

static enum charger_health bq24259_health_from_faults(uint8_t faults)
{
	uint8_t chrg = FIELD_GET(BQ24259_FAULT_CHRG_MASK, faults);
	uint8_t ntc = faults & BQ24259_FAULT_NTC_MASK;

	if ((faults & BQ24259_FAULT_BAT) != 0U) {
		return CHARGER_HEALTH_OVERVOLTAGE;
	}

	if (chrg == BQ24259_CHRG_FAULT_THERMAL) {
		return CHARGER_HEALTH_OVERHEAT;
	}

	if (chrg == BQ24259_CHRG_FAULT_TIMER) {
		return CHARGER_HEALTH_SAFETY_TIMER_EXPIRE;
	}

	if (ntc == BQ24259_NTC_FAULT_COLD) {
		return CHARGER_HEALTH_COLD;
	}

	if (ntc == BQ24259_NTC_FAULT_HOT) {
		return CHARGER_HEALTH_HOT;
	}

	if (ntc == BQ24259_NTC_FAULT_RSVD) {
		return CHARGER_HEALTH_UNSPEC_FAILURE;
	}

	if ((faults & BQ24259_FAULT_WATCHDOG) != 0U) {
		return CHARGER_HEALTH_WATCHDOG_TIMER_EXPIRE;
	}

	if ((faults & BQ24259_FAULT_OTG) != 0U) {
		return CHARGER_HEALTH_UNSPEC_FAILURE;
	}

	if (chrg == BQ24259_CHRG_FAULT_INPUT) {
		return CHARGER_HEALTH_UNSPEC_FAILURE;
	}

	return CHARGER_HEALTH_GOOD;
}

static bool bq24259_fault_event(uint8_t latched, uint8_t current, uint8_t previous,
				bool previous_valid)
{
	/*
	 * The NTC bits describe the temperature condition at read time, not a
	 * latched event.  Only the other bits can represent a new latch.
	 */
	if ((latched & (uint8_t)~BQ24259_FAULT_NTC_MASK) != 0U) {
		return true;
	}

	/*
	 * The first read after boot is not an event by itself; only report it
	 * when it actually contains a current fault.
	 */
	if (!previous_valid) {
		return current != 0U;
	}

	return current != previous;
}

/*
 * The BQ24259 raises CHRG_FAULT=input while VBUS or PG changes state.  This
 * happens on every OTG boost on/off transition and is not a charger failure.
 * Keep the debug line only when no other fault is latched or currently active.
 */
static bool bq24259_fault_is_input_transient(uint8_t latched, uint8_t current)
{
	uint8_t event = (latched | current) & (uint8_t)~BQ24259_FAULT_NTC_MASK;

	return event == FIELD_PREP(BQ24259_FAULT_CHRG_MASK, BQ24259_CHRG_FAULT_INPUT);
}

static int bq24259_read_faults_locked(const struct device *dev, uint8_t *latched,
				      uint8_t *current)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint8_t first;
	uint8_t second;
	bool first_valid;
	int ret;

	ret = bq24259_read_fault_pair(cfg->mfd, &first, &second, &first_valid);
	if (first_valid) {
		if (data->fault_retry) {
			uint8_t pending = data->latched_faults;
			uint8_t charge_fault = pending & BQ24259_FAULT_CHRG_MASK;

			/* The charge fault is an encoded field, not a set of flags. */
			if (charge_fault != 0U) {
				first = (first & (uint8_t)~BQ24259_FAULT_CHRG_MASK) | charge_fault;
			}
			first |= pending & (uint8_t)~(BQ24259_FAULT_CHRG_MASK |
						       BQ24259_FAULT_NTC_MASK);
		}
		data->latched_faults = first;
		data->latched_fault_valid = true;
		data->fault_retry = ret != 0;
	}
	data->current_fault_valid = ret == 0;
	if (ret == 0) {
		data->current_faults = second;
		*latched = first;
		*current = second;
		if ((second & BQ24259_FAULT_WATCHDOG) != 0U && data->watchdog_ms != 0U) {
			(void)k_work_reschedule(&data->wdog_work, K_NO_WAIT);
		}
	}

	return ret;
}

static int bq24259_refresh_faults(const struct device *dev, uint8_t *latched,
				  uint8_t *current, bool notify)
{
	struct bq24259_data *data = dev->data;
	bq24259_fault_callback_t callback;
	void *user_data;
	uint8_t new_latched = 0U;
	uint8_t new_current = 0U;
	uint8_t previous;
	bool previous_valid;
	bool event;
	int ret;

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	previous = data->current_faults;
	previous_valid = data->current_fault_valid;
	ret = bq24259_read_faults_locked(dev, &new_latched, &new_current);
	event = ret == 0 &&
		bq24259_fault_event(new_latched, new_current, previous,
				    previous_valid);
	callback = data->fault_cb;
	user_data = data->fault_user_data;
	k_mutex_unlock(&data->lock);

	if (ret < 0) {
		return ret;
	}

	if (latched != NULL) {
		*latched = new_latched;
	}
	if (current != NULL) {
		*current = new_current;
	}

	if (notify && event && callback != NULL) {
		callback(dev, new_latched, new_current, user_data);
	}

	return 0;
}

/* Each option maps the API value to the hardware selector index. */
struct bq24259_option {
	enum bq24259_charger_property property;
	uint8_t reg;
	uint8_t mask;
	uint8_t count;
	bool boolean;
	int32_t values[4];
};

static const struct bq24259_option bq24259_options[] = {
	{ BQ24259_PROP_TERMINATION_ENABLED, BQ24259_REG_TERM_TIMER, BQ24259_EN_TERM,
	  2, true, { 0, 1 } },
	{ BQ24259_PROP_SAFETY_TIMER_SLOWDOWN, BQ24259_REG_MISC_CTRL, BQ24259_TMR2X_EN,
	  2, true, { 0, 1 } },
	{ BQ24259_PROP_PRECHARGE_THRESHOLD_UV, BQ24259_REG_CHG_VOLT_CTRL, BQ24259_BATLOWV,
	  2, false, { 2800000, 3000000 } },
	{ BQ24259_PROP_RECHARGE_OFFSET_UV, BQ24259_REG_CHG_VOLT_CTRL, BQ24259_VRECHG,
	  2, false, { 100000, 300000 } },
	{ BQ24259_PROP_SAFETY_TIMER_HOURS, BQ24259_REG_TERM_TIMER, BQ24259_CHG_TIMER_MASK,
	  4, false, { 5, 8, 12, 20 } },
	{ BQ24259_PROP_THERMAL_REGULATION_C, BQ24259_REG_BOOST_THERM, BQ24259_TREG_MASK,
	  4, false, { 60, 80, 100, 120 } },
	{ BQ24259_PROP_BOOST_HOT_C, BQ24259_REG_BOOST_THERM, BQ24259_BHOT_MASK,
	  4, false, { 55, 60, 65, 0 } },
	{ BQ24259_PROP_BOOST_COLD_C, BQ24259_REG_CHG_CUR_CTRL, BQ24259_BCOLD,
	  2, false, { -10, -20 } },
	{ BQ24259_PROP_HIZ_ENABLED, BQ24259_REG_INPUT_SRC_CTRL, BQ24259_EN_HIZ,
	  2, true, { 0, 1 } },
	{ BQ24259_PROP_INPUT_REDETECT, BQ24259_REG_MISC_CTRL, BQ24259_INPUT_REDETECT,
	  2, true, { 0, 1 } },
	{ BQ24259_PROP_FORCE_20_PERCENT, BQ24259_REG_CHG_CUR_CTRL, BQ24259_FORCE_20PCT,
	  2, true, { 0, 1 } },
};

static const struct bq24259_option *bq24259_find_option(charger_prop_t property)
{
	for (size_t i = 0; i < ARRAY_SIZE(bq24259_options); i++) {
		if (bq24259_options[i].property == property) {
			return &bq24259_options[i];
		}
	}

	return NULL;
}

static int bq24259_set_force_20_locked(const struct device *dev, bool enable)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint8_t current;
	uint8_t precharge;
	uint32_t max_sel;
	int ret;

	ret = bq24259_read_config(cfg->mfd, BQ24259_REG_CHG_CUR_CTRL, &current);
	if (ret < 0 || ((current & BQ24259_FORCE_20PCT) != 0U) == enable) {
		return ret;
	}

	if (enable) {
		return bq24259_update_locked(dev, BQ24259_REG_CHG_CUR_CTRL,
					      BQ24259_FORCE_20PCT, BQ24259_FORCE_20PCT);
	}

	if (cfg->ichg_ua < BQ24259_ICHG_BASE_UA || cfg->iprechg_ua < BQ24259_IPRECHG_MIN_UA) {
		return -ERANGE;
	}

	/* A low-current request may have programmed a larger unscaled value. */
	ret = bq24259_read_locked(dev, BQ24259_REG_PRECHG_TERM, &precharge);
	if (ret != 0) {
		return ret;
	}
	if (bq24259_iprechg_ua(FIELD_GET(BQ24259_IPRECHG_MASK, precharge)) >
	    bq24259_iprechg_ua(data->normal_iprechg_sel)) {
		ret = bq24259_update_locked(dev, BQ24259_REG_PRECHG_TERM, BQ24259_IPRECHG_MASK,
					    FIELD_PREP(BQ24259_IPRECHG_MASK,
						       data->normal_iprechg_sel));
		if (ret != 0) {
			return ret;
		}
	}

	max_sel = (cfg->ichg_ua - BQ24259_ICHG_BASE_UA) / BQ24259_ICHG_STEP_UA;
	return bq24259_update_locked(dev, BQ24259_REG_CHG_CUR_CTRL,
				      BQ24259_ICHG_MASK | BQ24259_FORCE_20PCT,
				      FIELD_PREP(BQ24259_ICHG_MASK,
						 MIN(max_sel, FIELD_GET(BQ24259_ICHG_MASK, current))));
}

static int bq24259_write_option_locked(const struct device *dev,
					const struct bq24259_option *option, int32_t value)
{
	const struct bq24259_config *cfg = dev->config;
	uint8_t mask = option->mask;
	uint8_t bits;
	size_t sel = 0U;

	switch (option->property) {
	case BQ24259_PROP_FORCE_20_PERCENT:
		return bq24259_set_force_20_locked(dev, value != 0);
	case BQ24259_PROP_HIZ_ENABLED:
		return bq24259_input_set_hiz(cfg->mfd, value != 0);
	case BQ24259_PROP_INPUT_REDETECT:
		return value != 0 ? bq24259_input_redetect(cfg->mfd) : 0;
	case BQ24259_PROP_SAFETY_TIMER_HOURS:
		if (value == 0) {
			return bq24259_update_locked(dev, option->reg, BQ24259_EN_TIMER, 0U);
		}
		break;
	default:
		break;
	}

	while (sel < option->count && option->values[sel] != value) {
		sel++;
	}
	if (sel == option->count) {
		return -EINVAL;
	}

	bits = sel << (find_lsb_set(mask) - 1U);
	if (option->property == BQ24259_PROP_SAFETY_TIMER_HOURS) {
		mask |= BQ24259_EN_TIMER;
		bits |= BQ24259_EN_TIMER;
	}

	return bq24259_update_locked(dev, option->reg, mask, bits);
}

static int bq24259_get_option(const struct device *dev, charger_prop_t prop,
			      union charger_propval *val)
{
	const struct bq24259_option *option = bq24259_find_option(prop);
	uint8_t value;
	uint8_t sel;
	int ret;

	if (option == NULL) {
		return -ENOTSUP;
	}

	ret = bq24259_read_locked(dev, option->reg, &value);
	if (ret != 0) {
		return ret;
	}

	sel = (value & option->mask) >> (find_lsb_set(option->mask) - 1U);
	if (option->boolean) {
		val->custom_bool = sel != 0U;
	} else if (prop == BQ24259_PROP_SAFETY_TIMER_HOURS && (value & BQ24259_EN_TIMER) == 0U) {
		val->custom_int = 0;
	} else {
		val->custom_int = option->values[sel];
	}

	return 0;
}

static int bq24259_set_option(const struct device *dev, charger_prop_t prop,
			      const union charger_propval *val)
{
	const struct bq24259_option *option = bq24259_find_option(prop);
	struct bq24259_data *data = dev->data;
	int ret;

	if (option == NULL) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_write_option_locked(dev, option,
					   option->boolean ? val->custom_bool : val->custom_int);
	k_mutex_unlock(&data->lock);

	return ret;
}

int bq24259_get_system_status(const struct device *dev, struct bq24259_system_status *status)
{
	uint8_t value;
	int ret;

	if (dev == NULL || status == NULL) {
		return -EINVAL;
	}

	ret = bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, &value);
	if (ret == 0) {
		*status = (struct bq24259_system_status){
			.input_source = FIELD_GET(BQ24259_VBUS_STAT_MASK, value),
			.power_good = (value & BQ24259_PG_STAT) != 0U,
			.in_dpm = (value & BQ24259_DPM_STAT) != 0U,
			.thermal_regulation = (value & BQ24259_THERM_STAT) != 0U,
			.system_min_regulation = (value & BQ24259_VSYS_STAT) != 0U,
		};
	}

	return ret;
}

static int bq24259_apply_config_locked(const struct device *dev)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint32_t fast_scale = cfg->force_20_percent ? 5U : 1U;
	uint32_t precharge_scale = cfg->force_20_percent ? 2U : 1U;
	uint32_t vindpm_sel;
	uint32_t iinlim_sel;
	uint32_t ichg_sel;
	uint32_t iprechg_sel;
	uint32_t iterm_sel;
	uint32_t vreg_sel;
	int ret;

	if (cfg->vindpm_set &&
	    (cfg->vindpm_uv < BQ24259_VINDPM_BASE_UV ||
	     cfg->vindpm_uv > BQ24259_VINDPM_MAX_UV)) {
		LOG_ERR("input voltage limit %u uV is out of range", cfg->vindpm_uv);
		return -EINVAL;
	}
	if (cfg->iinlim_set &&
	    (cfg->iinlim_ua < bq24259_iinlim_table[0] ||
	     cfg->iinlim_ua > bq24259_iinlim_table[ARRAY_SIZE(bq24259_iinlim_table) - 1U])) {
		LOG_ERR("input current limit %u uA is out of range", cfg->iinlim_ua);
		return -EINVAL;
	}
	if (cfg->ichg_ua < BQ24259_ICHG_BASE_UA / fast_scale ||
	    cfg->ichg_ua > BQ24259_ICHG_MAX_UA) {
		LOG_ERR("charge current %u uA is out of range", cfg->ichg_ua);
		return -EINVAL;
	}
	if (cfg->iprechg_ua < BQ24259_IPRECHG_MIN_UA / precharge_scale ||
	    cfg->iprechg_ua > BQ24259_IPRECHG_MAX_UA / precharge_scale) {
		LOG_ERR("precharge current %u uA is out of range", cfg->iprechg_ua);
		return -EINVAL;
	}
	if (cfg->iterm_ua < BQ24259_ITERM_BASE_UA ||
	    cfg->iterm_ua > BQ24259_ITERM_BASE_UA +
			   BQ24259_ITERM_MAX_SEL * BQ24259_ITERM_STEP_UA) {
		LOG_ERR("termination current %u uA is out of range", cfg->iterm_ua);
		return -EINVAL;
	}
	if (cfg->vreg_uv < BQ24259_VREG_BASE_UV || cfg->vreg_uv > BQ24259_VREG_MAX_UV) {
		LOG_ERR("charge voltage %u uV is out of range", cfg->vreg_uv);
		return -EINVAL;
	}

	ret = bq24259_charge_set(cfg->mfd, false);
	if (ret < 0) {
		return ret;
	}

	ret = bq24259_watchdog_set(cfg->mfd, 0U);
	if (ret < 0) {
		return ret;
	}

	vindpm_sel = cfg->vindpm_set ?
			     bq24259_nearest_sel(cfg->vindpm_uv,
						 BQ24259_VINDPM_BASE_UV,
						 BQ24259_VINDPM_STEP_UV, 15U) :
			     0U;
	iinlim_sel = cfg->iinlim_set ? bq24259_iinlim_sel(cfg->iinlim_ua) : 0U;
	ichg_sel = (MIN(cfg->ichg_ua * fast_scale, BQ24259_ICHG_MAX_UA) - BQ24259_ICHG_BASE_UA) /
		   BQ24259_ICHG_STEP_UA;
	iprechg_sel = bq24259_iprechg_sel(cfg->iprechg_ua * precharge_scale);
	data->normal_iprechg_sel =
		bq24259_iprechg_sel(MAX(cfg->iprechg_ua, BQ24259_IPRECHG_MIN_UA));

	iterm_sel = bq24259_nearest_sel(cfg->iterm_ua, BQ24259_ITERM_BASE_UA,
					BQ24259_ITERM_STEP_UA,
					BQ24259_ITERM_MAX_SEL);
	vreg_sel = (cfg->vreg_uv - BQ24259_VREG_BASE_UV) / BQ24259_VREG_STEP_UV;

	/*
	 * REG00 is left untouched unless devicetree explicitly asks for an
	 * input limit or for HIZ to be cleared.  The BQ24259 uses HIZ and the
	 * PSEL/OTG source detection to choose the input current limit; a blind
	 * 3 A write at boot would override that decision.
	 */
	if (cfg->iinlim_set || cfg->vindpm_set || cfg->disable_hiz) {
		uint8_t mask = 0U;
		uint8_t value = 0U;

		if (cfg->iinlim_set) {
			mask |= BQ24259_IINLIM_MASK;
			value |= (uint8_t)iinlim_sel;
		}
		if (cfg->vindpm_set) {
			mask |= BQ24259_VINDPM_MASK;
			value |= (uint8_t)(vindpm_sel << BQ24259_VINDPM_SHIFT);
		}
		if (cfg->disable_hiz) {
			mask |= BQ24259_EN_HIZ;
			value &= (uint8_t)~BQ24259_EN_HIZ;
		}

		ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL,
					    mask, value);
		if (ret < 0) {
			return ret;
		}
	}

	if (cfg->force_20_percent) {
		ret = bq24259_update_locked(dev, BQ24259_REG_TERM_TIMER, BQ24259_EN_TERM, 0U);
		if (ret < 0) {
			return ret;
		}
	}

	ret = bq24259_update_locked(dev, BQ24259_REG_CHG_CUR_CTRL,
				    BQ24259_ICHG_MASK | BQ24259_FORCE_20PCT,
				    FIELD_PREP(BQ24259_ICHG_MASK, ichg_sel) |
						    (cfg->force_20_percent ? BQ24259_FORCE_20PCT : 0U));
	if (ret < 0) {
		return ret;
	}

	ret = bq24259_update_locked(dev, BQ24259_REG_PRECHG_TERM,
				    BQ24259_IPRECHG_MASK | BQ24259_ITERM_MASK,
				    (uint8_t)((iprechg_sel << BQ24259_IPRECHG_SHIFT) |
					      iterm_sel));
	if (ret < 0) {
		return ret;
	}

	ret = bq24259_update_locked(dev, BQ24259_REG_CHG_VOLT_CTRL,
				    BQ24259_VREG_MASK,
				    (uint8_t)(vreg_sel << BQ24259_VREG_SHIFT));
	if (ret < 0) {
		return ret;
	}

	for (size_t i = 0; i < cfg->boot_option_count; i++) {
		const struct bq24259_boot_option *setting = &cfg->boot_options[i];

		if (setting->value != INT32_MIN) {
			ret = bq24259_write_option_locked(dev, bq24259_find_option(setting->property),
							  setting->value);
			if (ret != 0) {
				return ret;
			}
		}
	}

	if (cfg->fault_interrupts) {
		ret = bq24259_update_locked(dev, BQ24259_REG_MISC_CTRL,
					    BQ24259_FAULT_INT_EN, BQ24259_FAULT_INT_EN);
		if (ret != 0) {
			return ret;
		}
	}

	if (cfg->watchdog_ms != 0U) {
		ret = bq24259_watchdog_set(cfg->mfd, cfg->watchdog_ms);
		if (ret < 0) {
			return ret;
		}
	}
	if (!cfg->charge_enable) {
		return 0;
	}

	ret = bq24259_charge_set(cfg->mfd, true);
	if (ret == -EBUSY) {
		/* Preserve a boost session configured before charger initialization. */
		LOG_WRN("charging remains disabled while OTG is active at startup");
		return 0;
	}
	if (ret < 0 && cfg->watchdog_ms != 0U) {
		/* A failed init leaves no worker to service the watchdog. */
		int disable_ret = bq24259_watchdog_set(cfg->mfd, 0U);

		if (disable_ret < 0) {
			LOG_ERR("failed to disable watchdog after init failure: %d", disable_ret);
		}
	}

	return ret;
}

static int bq24259_read_status_locked(const struct device *dev, uint8_t *status)
{
	return bq24259_read_locked(dev, BQ24259_REG_SYSTEM_STATUS, status);
}

static int bq24259_program_watchdog_locked(const struct device *dev, uint32_t timeout_ms)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	int ret;

	ret = bq24259_watchdog_set(cfg->mfd, timeout_ms);
	if (ret < 0) {
		return ret;
	}

	data->watchdog_ms = timeout_ms;
	if (timeout_ms == 0U) {
		(void)k_work_cancel_delayable(&data->wdog_work);
	} else {
		(void)k_work_reschedule(&data->wdog_work,
					K_MSEC(MAX(timeout_ms / 2U, 20U)));
	}

	return 0;
}

static void bq24259_wdog_work(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct bq24259_data *data = CONTAINER_OF(dwork, struct bq24259_data,
						 wdog_work);
	const struct device *dev = data->dev;
	const struct bq24259_config *cfg = dev->config;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->watchdog_ms == 0U) {
		k_mutex_unlock(&data->lock);
		return;
	}

	ret = bq24259_watchdog_refresh(cfg->mfd);
	(void)k_work_reschedule(&data->wdog_work,
				ret < 0 ? K_SECONDS(1) : K_MSEC(data->watchdog_ms / 2U));
	k_mutex_unlock(&data->lock);

	if (ret < 0) {
		LOG_WRN_RATELIMIT("watchdog refresh failed: %d", ret);
	}
}

static void bq24259_notify_state(const struct device *dev, uint8_t status,
				 uint8_t latched, uint8_t current,
				 uint8_t previous_current, bool previous_valid,
				 bool fault_notify)
{
	struct bq24259_data *data = dev->data;
	bq24259_fault_callback_t fault_cb;
	charger_status_notifier_t status_cb;
	charger_online_notifier_t online_cb;
	void *fault_user_data;
	enum charger_status new_status;
	enum charger_status previous_status;
	enum charger_online new_online;
	enum charger_online previous_online;
	bool previous_state_valid;

	new_status = bq24259_status_from_status(status);
	new_online = bq24259_online_from_status(status);

	k_mutex_lock(&data->lock, K_FOREVER);
	fault_cb = data->fault_cb;
	fault_user_data = data->fault_user_data;
	status_cb = data->status_cb;
	online_cb = data->online_cb;
	previous_status = data->last_status;
	previous_online = data->last_online;
	previous_state_valid = data->last_valid;
	k_mutex_unlock(&data->lock);

	if (fault_notify &&
	    bq24259_fault_event(latched, current, previous_current,
				previous_valid)) {
		if (bq24259_fault_is_input_transient(latched, current)) {
			LOG_DBG("input source changed (fault 0x%02x)", latched);
		} else if ((latched & (uint8_t)~BQ24259_FAULT_NTC_MASK) != 0U) {
			LOG_WRN("fault latched 0x%02x, current 0x%02x", latched,
				current);
		} else if (!previous_valid || current != previous_current) {
			LOG_WRN("fault state 0x%02x", current);
		}
		if (fault_cb != NULL) {
			fault_cb(dev, latched, current, fault_user_data);
		}
	}

	if (!previous_state_valid || new_status != previous_status) {
		if (status_cb != NULL) {
			status_cb(new_status);
		}
	}
	if (!previous_state_valid || new_online != previous_online) {
		if (online_cb != NULL) {
			online_cb(new_online);
		}
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->last_status = new_status;
	data->last_online = new_online;
	data->last_valid = true;
	k_mutex_unlock(&data->lock);
}

static void bq24259_poll_once(const struct device *dev)
{
	struct bq24259_data *data = dev->data;
	uint8_t status = 0U;
	uint8_t latched = 0U;
	uint8_t current = 0U;
	uint8_t previous_current;
	bool previous_valid;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	previous_current = data->current_faults;
	previous_valid = data->current_fault_valid;

	/*
	 * Read status before the fault pair.  A failed status read must not
	 * consume the latched fault, or the event would be lost.
	 */
	ret = bq24259_read_status_locked(dev, &status);
	if (ret == 0) {
		ret = bq24259_read_faults_locked(dev, &latched, &current);
	}
	k_mutex_unlock(&data->lock);

	if (ret < 0) {
		data->poll_errors++;
		if (data->poll_errors == 1U || (data->poll_errors % 60U) == 0U) {
			LOG_WRN("poll failed (%u errors): %d", data->poll_errors,
				ret);
		}
		return;
	}

	data->poll_errors = 0U;
	bq24259_notify_state(dev, status, latched, current, previous_current,
			     previous_valid, true);
}

static void bq24259_poll_work(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct bq24259_data *data = CONTAINER_OF(dwork, struct bq24259_data,
						 poll_work);
	const struct bq24259_config *cfg = data->dev->config;

	bq24259_poll_once(data->dev);
	if (cfg->poll_ms != 0U) {
		(void)k_work_reschedule(&data->poll_work, K_MSEC(cfg->poll_ms));
	}
}

static void bq24259_int_isr(const struct device *port,
			    struct gpio_callback *cb, gpio_port_pins_t pins)
{
	struct bq24259_data *data = CONTAINER_OF(cb, struct bq24259_data,
						 int_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	/* Coalesce edges into one poll pass on the system workqueue. */
	(void)k_work_reschedule(&data->poll_work, K_NO_WAIT);
}

static int bq24259_get_online(const struct device *dev, enum charger_online *online)
{
	struct bq24259_data *data = dev->data;
	uint8_t status;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_status_locked(dev, &status);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	*online = bq24259_online_from_status(status);

	return 0;
}

static int bq24259_get_status(const struct device *dev, enum charger_status *status)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_status_locked(dev, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	*status = bq24259_status_from_status(value);

	return 0;
}

static int bq24259_get_charge_type(const struct device *dev,
				   enum charger_charge_type *type)
{
	struct bq24259_data *data = dev->data;
	uint8_t status;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_status_locked(dev, &status);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	*type = bq24259_charge_type_from_status(status);

	return 0;
}

static int bq24259_get_health(const struct device *dev, enum charger_health *health)
{
	uint8_t current;
	int ret;

	ret = bq24259_refresh_faults(dev, NULL, &current, true);
	if (ret < 0) {
		return ret;
	}

	*health = bq24259_health_from_faults(current);

	return 0;
}

static int bq24259_get_ichg(const struct device *dev, uint32_t *ua)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_CHG_CUR_CTRL, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_ICHG_MASK, value);
	sel = MIN(sel, BQ24259_ICHG_MAX_SEL);
	*ua = BQ24259_ICHG_BASE_UA + sel * BQ24259_ICHG_STEP_UA;
	if ((value & BQ24259_FORCE_20PCT) != 0U) {
		*ua = (*ua * 20U) / 100U;
	}

	return 0;
}

static int bq24259_get_iprechg(const struct device *dev, uint32_t *ua)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint8_t cur_ctrl;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_PRECHG_TERM, &value);
	if (ret == 0) {
		ret = bq24259_read_locked(dev, BQ24259_REG_CHG_CUR_CTRL,
					  &cur_ctrl);
	}
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_IPRECHG_MASK, value);
	*ua = bq24259_iprechg_ua(sel);
	if ((cur_ctrl & BQ24259_FORCE_20PCT) != 0U) {
		*ua /= 2U;
	}

	return 0;
}

static int bq24259_get_iterm(const struct device *dev, uint32_t *ua)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_PRECHG_TERM, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_ITERM_MASK, value);
	*ua = BQ24259_ITERM_BASE_UA + sel * BQ24259_ITERM_STEP_UA;

	return 0;
}

static int bq24259_get_vreg(const struct device *dev, uint32_t *uv)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_CHG_VOLT_CTRL, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_VREG_MASK, value);
	sel = MIN(sel, BQ24259_VREG_MAX_SEL);
	*uv = BQ24259_VREG_BASE_UV + sel * BQ24259_VREG_STEP_UV;

	return 0;
}

static int bq24259_get_iinlim(const struct device *dev, uint32_t *ua)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_IINLIM_MASK, value);
	*ua = bq24259_iinlim_table[sel];

	return 0;
}

static int bq24259_get_vindpm(const struct device *dev, uint32_t *uv)
{
	struct bq24259_data *data = dev->data;
	uint8_t value;
	uint32_t sel;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_locked(dev, BQ24259_REG_INPUT_SRC_CTRL, &value);
	k_mutex_unlock(&data->lock);
	if (ret < 0) {
		return ret;
	}

	sel = FIELD_GET(BQ24259_VINDPM_MASK, value);
	*uv = BQ24259_VINDPM_BASE_UV + sel * BQ24259_VINDPM_STEP_UV;

	return 0;
}

static int bq24259_set_ichg(const struct device *dev, uint32_t ua)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint32_t scale;
	uint32_t sel;
	uint8_t current;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_config(cfg->mfd, BQ24259_REG_CHG_CUR_CTRL, &current);
	if (ret == 0) {
		scale = (current & BQ24259_FORCE_20PCT) != 0U ? 5U : 1U;
		if (ua > cfg->ichg_ua ||
		    !IN_RANGE(ua, BQ24259_ICHG_BASE_UA / scale, BQ24259_ICHG_MAX_UA / scale)) {
			ret = -EINVAL;
		} else {
			sel = (ua * scale - BQ24259_ICHG_BASE_UA) / BQ24259_ICHG_STEP_UA;
			ret = bq24259_update_locked(dev, BQ24259_REG_CHG_CUR_CTRL, BQ24259_ICHG_MASK,
						    FIELD_PREP(BQ24259_ICHG_MASK, sel));
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_set_iprechg(const struct device *dev, uint32_t ua)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint32_t scale;
	uint32_t sel;
	uint8_t current;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_read_config(cfg->mfd, BQ24259_REG_CHG_CUR_CTRL, &current);
	if (ret == 0) {
		scale = (current & BQ24259_FORCE_20PCT) != 0U ? 2U : 1U;
		if (ua < BQ24259_IPRECHG_MIN_UA / scale) {
			ret = -EINVAL;
		} else {
			sel = bq24259_iprechg_sel(MIN(ua, BQ24259_IPRECHG_MAX_UA / scale) * scale);
			ret = bq24259_update_locked(dev, BQ24259_REG_PRECHG_TERM,
						    BQ24259_IPRECHG_MASK,
						    FIELD_PREP(BQ24259_IPRECHG_MASK, sel));
			if (ret == 0 && scale == 1U) {
				data->normal_iprechg_sel = sel;
			}
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_set_iterm(const struct device *dev, uint32_t ua)
{
	struct bq24259_data *data = dev->data;
	uint32_t sel;
	int ret;

	if (ua < BQ24259_ITERM_BASE_UA) {
		LOG_WRN("termination current %u uA is below the 128 mA minimum", ua);
		return -EINVAL;
	}
	if (ua > BQ24259_ITERM_BASE_UA +
			 BQ24259_ITERM_MAX_SEL * BQ24259_ITERM_STEP_UA) {
		LOG_WRN("termination current %u uA exceeds the 1024 mA maximum", ua);
		ua = BQ24259_ITERM_BASE_UA +
		     BQ24259_ITERM_MAX_SEL * BQ24259_ITERM_STEP_UA;
	}

	sel = bq24259_nearest_sel(ua, BQ24259_ITERM_BASE_UA,
				  BQ24259_ITERM_STEP_UA,
				  BQ24259_ITERM_MAX_SEL);

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_update_locked(dev, BQ24259_REG_PRECHG_TERM,
				    BQ24259_ITERM_MASK, (uint8_t)sel);
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_set_vreg(const struct device *dev, uint32_t uv)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint32_t sel;
	int ret;

	if (uv < BQ24259_VREG_BASE_UV || uv > cfg->vreg_uv) {
		return -EINVAL;
	}

	sel = (uv - BQ24259_VREG_BASE_UV) / BQ24259_VREG_STEP_UV;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_update_locked(dev, BQ24259_REG_CHG_VOLT_CTRL,
				    BQ24259_VREG_MASK,
				    (uint8_t)(sel << BQ24259_VREG_SHIFT));
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_set_iinlim(const struct device *dev, uint32_t ua)
{
	struct bq24259_data *data = dev->data;
	uint32_t sel;
	int ret;

	if (ua < bq24259_iinlim_table[0]) {
		LOG_WRN("input current limit %u uA is below the 100 mA minimum",
			ua);
		return -EINVAL;
	}
	if (ua > bq24259_iinlim_table[ARRAY_SIZE(bq24259_iinlim_table) - 1U]) {
		LOG_WRN("input current limit %u uA exceeds the 3000 mA maximum",
			ua);
		ua = bq24259_iinlim_table[ARRAY_SIZE(bq24259_iinlim_table) - 1U];
	}

	sel = bq24259_iinlim_sel(ua);

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL,
				    BQ24259_IINLIM_MASK, (uint8_t)sel);
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_set_vindpm(const struct device *dev, uint32_t uv)
{
	struct bq24259_data *data = dev->data;
	uint32_t sel;
	int ret;

	if (uv < BQ24259_VINDPM_BASE_UV) {
		LOG_WRN("input voltage limit %u uV is below the 3.88 V minimum",
			uv);
		return -EINVAL;
	}
	if (uv > BQ24259_VINDPM_MAX_UV) {
		LOG_WRN("input voltage limit %u uV exceeds the 5.08 V maximum",
			uv);
		uv = BQ24259_VINDPM_MAX_UV;
	}

	sel = bq24259_nearest_sel(uv, BQ24259_VINDPM_BASE_UV,
				  BQ24259_VINDPM_STEP_UV, 15U);

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = bq24259_update_locked(dev, BQ24259_REG_INPUT_SRC_CTRL,
				    BQ24259_VINDPM_MASK,
				    (uint8_t)(sel << BQ24259_VINDPM_SHIFT));
	k_mutex_unlock(&data->lock);

	return ret;
}

static int bq24259_get_property(const struct device *dev, const charger_prop_t prop,
				union charger_propval *val)
{
	struct bq24259_data *data = dev->data;

	switch (prop) {
	case CHARGER_PROP_ONLINE:
		return bq24259_get_online(dev, &val->online);
	case CHARGER_PROP_PRESENT:
		/*
		 * The BQ24259 has no battery-presence detector; a fuel gauge or
		 * another board component owns that information.
		 */
		return -ENOTSUP;
	case CHARGER_PROP_STATUS:
		return bq24259_get_status(dev, &val->status);
	case CHARGER_PROP_CHARGE_TYPE:
		return bq24259_get_charge_type(dev, &val->charge_type);
	case CHARGER_PROP_HEALTH:
		return bq24259_get_health(dev, &val->health);
	case CHARGER_PROP_CONSTANT_CHARGE_CURRENT_UA:
		return bq24259_get_ichg(dev, &val->const_charge_current_ua);
	case CHARGER_PROP_PRECHARGE_CURRENT_UA:
		return bq24259_get_iprechg(dev, &val->precharge_current_ua);
	case CHARGER_PROP_CHARGE_TERM_CURRENT_UA:
		return bq24259_get_iterm(dev, &val->charge_term_current_ua);
	case CHARGER_PROP_CONSTANT_CHARGE_VOLTAGE_UV:
		return bq24259_get_vreg(dev, &val->const_charge_voltage_uv);
	case CHARGER_PROP_INPUT_REGULATION_CURRENT_UA:
		return bq24259_get_iinlim(dev,
					  &val->input_current_regulation_current_ua);
	case CHARGER_PROP_INPUT_REGULATION_VOLTAGE_UV:
		return bq24259_get_vindpm(
			dev, &val->input_voltage_regulation_voltage_uv);
	case CHARGER_PROP_STATUS_NOTIFICATION:
	case CHARGER_PROP_ONLINE_NOTIFICATION:
		return -ENOTSUP;
	case BQ24259_PROP_FAULT_LATCHED:
		if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
			return -EROFS;
		}
		k_mutex_lock(&data->lock, K_FOREVER);
		if (!data->latched_fault_valid) {
			k_mutex_unlock(&data->lock);
			return -ENODATA;
		}
		val->custom_uint = data->latched_faults;
		k_mutex_unlock(&data->lock);
		return 0;
	case BQ24259_PROP_FAULT_CURRENT:
		if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
			return -EROFS;
		}
		k_mutex_lock(&data->lock, K_FOREVER);
		if (!data->current_fault_valid) {
			k_mutex_unlock(&data->lock);
			return -ENODATA;
		}
		val->custom_uint = data->current_faults;
		k_mutex_unlock(&data->lock);
		return 0;
	case BQ24259_PROP_WATCHDOG_TIMEOUT_MS: {
		uint8_t value;
		int ret;

		k_mutex_lock(&data->lock, K_FOREVER);
		ret = bq24259_read_locked(dev, BQ24259_REG_TERM_TIMER, &value);
		k_mutex_unlock(&data->lock);
		if (ret < 0) {
			return ret;
		}
		switch ((value & BQ24259_WATCHDOG_MASK) >>
			BQ24259_WATCHDOG_SHIFT) {
		case 1U:
			val->custom_uint = BQ24259_WATCHDOG_40S;
			break;
		case 2U:
			val->custom_uint = BQ24259_WATCHDOG_80S;
			break;
		case 3U:
			val->custom_uint = BQ24259_WATCHDOG_160S;
			break;
		default:
			val->custom_uint = 0U;
			break;
		}
		return 0;
	}
	case BQ24259_PROP_WATCHDOG_REFRESH:
		return -ENOTSUP;
	default:
		return bq24259_get_option(dev, prop, val);
	}
}

static int bq24259_set_property(const struct device *dev, const charger_prop_t prop,
				const union charger_propval *val)
{
	struct bq24259_data *data = dev->data;
	int ret;

	if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		return -EROFS;
	}

	switch (prop) {
	case CHARGER_PROP_CONSTANT_CHARGE_CURRENT_UA:
		return bq24259_set_ichg(dev, val->const_charge_current_ua);
	case CHARGER_PROP_PRECHARGE_CURRENT_UA:
		return bq24259_set_iprechg(dev, val->precharge_current_ua);
	case CHARGER_PROP_CHARGE_TERM_CURRENT_UA:
		return bq24259_set_iterm(dev, val->charge_term_current_ua);
	case CHARGER_PROP_CONSTANT_CHARGE_VOLTAGE_UV:
		return bq24259_set_vreg(dev, val->const_charge_voltage_uv);
	case CHARGER_PROP_INPUT_REGULATION_CURRENT_UA:
		return bq24259_set_iinlim(
			dev, val->input_current_regulation_current_ua);
	case CHARGER_PROP_INPUT_REGULATION_VOLTAGE_UV:
		return bq24259_set_vindpm(
			dev, val->input_voltage_regulation_voltage_uv);
	case CHARGER_PROP_STATUS_NOTIFICATION:
		k_mutex_lock(&data->lock, K_FOREVER);
		data->status_cb = val->status_notification;
		k_mutex_unlock(&data->lock);
		return 0;
	case CHARGER_PROP_ONLINE_NOTIFICATION:
		k_mutex_lock(&data->lock, K_FOREVER);
		data->online_cb = val->online_notification;
		k_mutex_unlock(&data->lock);
		return 0;
	case BQ24259_PROP_WATCHDOG_TIMEOUT_MS:
		k_mutex_lock(&data->lock, K_FOREVER);
		ret = bq24259_program_watchdog_locked(dev, val->custom_uint);
		k_mutex_unlock(&data->lock);
		return ret;
	case BQ24259_PROP_WATCHDOG_REFRESH:
		if (!val->custom_bool) {
			return 0;
		}
		return bq24259_refresh_watchdog(dev);
	default:
		return bq24259_set_option(dev, prop, val);
	}
}

static int bq24259_charge_enable(const struct device *dev, const bool enable)
{
	const struct bq24259_config *cfg = dev->config;

	return bq24259_charge_set(cfg->mfd, enable);
}

static DEVICE_API(charger, bq24259_api) = {
	.get_property = bq24259_get_property,
	.set_property = bq24259_set_property,
	.charge_enable = bq24259_charge_enable,
};

int bq24259_set_fault_callback(const struct device *dev,
			       bq24259_fault_callback_t callback,
			       void *user_data)
{
	struct bq24259_data *data;

	if (dev == NULL || dev->data == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	data->fault_cb = callback;
	data->fault_user_data = user_data;
	k_mutex_unlock(&data->lock);

	return 0;
}

int bq24259_read_faults(const struct device *dev, uint8_t *latched,
			uint8_t *current)
{
	if (dev == NULL || dev->data == NULL) {
		return -EINVAL;
	}

	return bq24259_refresh_faults(dev, latched, current, true);
}

int bq24259_get_last_fault(const struct device *dev, uint8_t *latched,
			   uint8_t *current)
{
	struct bq24259_data *data;

	if (dev == NULL || dev->data == NULL) {
		return -EINVAL;
	}

	data = dev->data;
	k_mutex_lock(&data->lock, K_FOREVER);
	if ((latched != NULL && !data->latched_fault_valid) ||
	    (current != NULL && !data->current_fault_valid) ||
	    (latched == NULL && current == NULL && !data->latched_fault_valid)) {
		k_mutex_unlock(&data->lock);
		return -ENODATA;
	}
	if (latched != NULL) {
		*latched = data->latched_faults;
	}
	if (current != NULL) {
		*current = data->current_faults;
	}
	k_mutex_unlock(&data->lock);

	return 0;
}

int bq24259_refresh_watchdog(const struct device *dev)
{
	const struct bq24259_config *cfg;

	if (dev == NULL || dev->config == NULL) {
		return -EINVAL;
	}

	cfg = dev->config;
	return bq24259_watchdog_refresh(cfg->mfd);
}

static int bq24259_init(const struct device *dev)
{
	const struct bq24259_config *cfg = dev->config;
	struct bq24259_data *data = dev->data;
	uint8_t status;
	int ret;

	if (!device_is_ready(cfg->mfd)) {
		LOG_ERR("BQ24259 MFD is not ready");
		return -ENODEV;
	}

	data->dev = dev;
	data->watchdog_ms = IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY) ?
				    0U : cfg->watchdog_ms;
	k_mutex_init(&data->lock);
	k_work_init_delayable(&data->poll_work, bq24259_poll_work);
	k_work_init_delayable(&data->wdog_work, bq24259_wdog_work);

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = 0;
	if (!IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		ret = bq24259_apply_config_locked(dev);
	}
	if (ret == 0) {
		int status_ret = bq24259_read_status_locked(dev, &status);

		if (status_ret == 0) {
			data->last_status = bq24259_status_from_status(status);
			data->last_online = bq24259_online_from_status(status);
			data->last_valid = true;
		} else if (IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
			ret = status_ret;
		} else {
			LOG_WRN("initial status read failed: %d", status_ret);
		}
	}
	k_mutex_unlock(&data->lock);

	if (ret < 0) {
		LOG_ERR("initialization failed: %d", ret);
		return ret;
	}

	if (!IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY) &&
	    cfg->int_gpio.port != NULL) {
		bool callback_added = false;

		if (!gpio_is_ready_dt(&cfg->int_gpio)) {
			LOG_WRN("INT GPIO is not ready; polling only");
		} else {
			ret = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
			if (ret == 0) {
				gpio_init_callback(&data->int_cb,
						   bq24259_int_isr,
						   BIT(cfg->int_gpio.pin));
				ret = gpio_add_callback(cfg->int_gpio.port,
							&data->int_cb);
				callback_added = (ret == 0);
			}
			if (ret == 0) {
				ret = gpio_pin_interrupt_configure_dt(
					&cfg->int_gpio, GPIO_INT_EDGE_FALLING);
			}
			if (ret == 0) {
				data->int_enabled = true;
			} else {
				if (callback_added) {
					(void)gpio_remove_callback(
						cfg->int_gpio.port,
						&data->int_cb);
				}
				LOG_WRN("INT GPIO setup failed: %d; polling only",
					ret);
			}
		}
	}

	if (!IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY)) {
		if (data->watchdog_ms != 0U) {
			(void)k_work_reschedule(
				&data->wdog_work,
				K_MSEC(MAX(data->watchdog_ms / 2U, 20U)));
		}
		if (cfg->poll_ms != 0U) {
			(void)k_work_reschedule(&data->poll_work,
						K_MSEC(cfg->poll_ms));
		}
	}

	LOG_INF("%s: ICHG %u uA, VREG %u uV, watchdog %u ms, INT %s",
		IS_ENABLED(CONFIG_CHARGER_BQ24259_READ_ONLY) ?
			"read-only diagnostics ready" : "ready",
		cfg->ichg_ua, cfg->vreg_uv, data->watchdog_ms,
		data->int_enabled ? "on" : "off");

	return 0;
}

#define BQ24259_BOOT_OPTION(inst, property, dt_property)					 \
	{ property, DT_INST_PROP_OR(inst, dt_property, INT32_MIN) }

#define BQ24259_BOOT_OPTIONS(inst)								 \
	static const struct bq24259_boot_option bq24259_boot_##inst[] = {			 \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_TERMINATION_ENABLED, charge_termination), \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_SAFETY_TIMER_HOURS, safety_timer_hours),	 \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_SAFETY_TIMER_SLOWDOWN, safety_timer_slowdown), \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_PRECHARGE_THRESHOLD_UV, precharge_threshold_microvolt), \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_RECHARGE_OFFSET_UV, recharge_offset_microvolt), \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_THERMAL_REGULATION_C, thermal_regulation_celsius), \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_BOOST_HOT_C, boost_hot_celsius),		 \
		BQ24259_BOOT_OPTION(inst, BQ24259_PROP_BOOST_COLD_C, boost_cold_celsius),		 \
	}

#define BQ24259_DEFINE(inst)                                                     \
	BUILD_ASSERT(DT_INST_PROP(inst, constant_charge_current_max_microamp) >=		\
			     (DT_INST_PROP(inst, force_20_percent) ? 102400 : 512000),	\
		     "charge current is below the minimum for the selected mode");		\
	BUILD_ASSERT(DT_INST_PROP(inst, constant_charge_current_max_microamp) <= \
			     2048000,                                            \
		     "charge current must not exceed 2048 mA");                 \
	BUILD_ASSERT(DT_INST_PROP(inst, constant_charge_voltage_max_microvolt) >= \
			     3504000,                                            \
		     "charge voltage must be at least 3.504 V");                \
	BUILD_ASSERT(DT_INST_PROP(inst, constant_charge_voltage_max_microvolt) <= \
			     4400000,                                            \
		     "charge voltage must not exceed 4.4 V");                   \
	BUILD_ASSERT(IN_RANGE(DT_INST_PROP(inst, precharge_current_microamp),          \
			     DT_INST_PROP(inst, force_20_percent) ? 64000 : 128000,  \
			     DT_INST_PROP(inst, force_20_percent) ? 1024000 : 2048000), \
		     "precharge current is out of range for the selected mode");               \
	BUILD_ASSERT(DT_INST_PROP(inst, charge_term_current_microamp) >= 128000,\
		     "termination current must be at least 128 mA");             \
	BUILD_ASSERT(DT_INST_PROP(inst, charge_term_current_microamp) <=        \
			     1024000,                                            \
		     "termination current must not exceed 1024 mA");             \
	BUILD_ASSERT(!DT_INST_PROP(inst, force_20_percent) ||				\
		     DT_INST_PROP_OR(inst, charge_termination, 0) == 0,				\
		     "automatic termination must be off in FORCE_20PCT mode");			\
	BUILD_ASSERT(DT_INST_PROP_OR(inst, boost_cold_celsius, -10) == -10 ||		\
		     DT_INST_PROP_OR(inst, boost_cold_celsius, -10) == -20,		\
		     "boost cold threshold must be -10 or -20 degrees Celsius");	\
	BQ24259_BOOT_OPTIONS(inst);								\
	static struct bq24259_data bq24259_data_##inst;                          \
	static const struct bq24259_config bq24259_config_##inst = {             \
		.boot_options = bq24259_boot_##inst,					\
		.boot_option_count = ARRAY_SIZE(bq24259_boot_##inst),			\
		.force_20_percent = DT_INST_PROP(inst, force_20_percent),			\
		.mfd = DEVICE_DT_GET(DT_INST_PARENT(inst)),                     \
		.int_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, int_gpios, {0}),      \
		.ichg_ua = DT_INST_PROP(inst,                                    \
					constant_charge_current_max_microamp),    \
		.vreg_uv = DT_INST_PROP(inst,                                    \
					constant_charge_voltage_max_microvolt),   \
		.iprechg_ua = DT_INST_PROP(inst, precharge_current_microamp),    \
		.iterm_ua = DT_INST_PROP(inst, charge_term_current_microamp),    \
		.iinlim_ua = DT_INST_PROP_OR(inst,                               \
					     input_current_limit_microamp, 0),    \
		.vindpm_uv = DT_INST_PROP_OR(inst,                               \
					     input_voltage_limit_microvolt, 0),   \
		.watchdog_ms = DT_INST_PROP(inst, watchdog_timeout_ms),          \
		.poll_ms = DT_INST_PROP(inst, poll_interval_ms),                 \
		.iinlim_set = DT_INST_NODE_HAS_PROP(                             \
			inst, input_current_limit_microamp),                     \
		.vindpm_set = DT_INST_NODE_HAS_PROP(                             \
			inst, input_voltage_limit_microvolt),                    \
		.disable_hiz = DT_INST_PROP_OR(inst, disable_hiz, false),        \
		.fault_interrupts = !DT_INST_PROP_OR(inst, keep_fault_masks,    \
						     false),                    \
		.charge_enable = !DT_INST_PROP_OR(inst, charge_disable, false),  \
	};                                                                       \
	DEVICE_DT_INST_DEFINE(inst, bq24259_init, NULL, &bq24259_data_##inst,    \
			      &bq24259_config_##inst, POST_KERNEL,                \
			      CONFIG_CHARGER_BQ24259_INIT_PRIORITY, &bq24259_api)

DT_INST_FOREACH_STATUS_OKAY(BQ24259_DEFINE)
