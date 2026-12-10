/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TI BQ24259 battery charger, device-specific extensions to the standard
 * Zephyr charger API.
 *
 * The standard charger API covers the input/charge limits, status, health and
 * charge enable.  OTG boost and BATFET are exposed as regulator children of
 * the same parent; this header adds fault, status and charge policy controls
 * specific to the chip.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_CHARGER_BQ24259_H_
#define ZEPHYR_INCLUDE_DRIVERS_CHARGER_BQ24259_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/charger.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** New Fault Register (09h) bits. */
#define BQ24259_FAULT_WATCHDOG   BIT(7) /**< I2C watchdog timer expired */
#define BQ24259_FAULT_OTG        BIT(6) /**< OTG boost fault */
#define BQ24259_FAULT_CHRG_MASK  GENMASK(5, 4)
#define BQ24259_FAULT_BAT        BIT(3) /**< Battery overvoltage */
#define BQ24259_FAULT_NTC_MASK   GENMASK(1, 0)

/** CHRG_FAULT field values. */
#define BQ24259_CHRG_FAULT_NORMAL  0U
#define BQ24259_CHRG_FAULT_INPUT   1U
#define BQ24259_CHRG_FAULT_THERMAL 2U
#define BQ24259_CHRG_FAULT_TIMER   3U

/** NTC_FAULT field values. */
#define BQ24259_NTC_FAULT_NORMAL 0U
#define BQ24259_NTC_FAULT_COLD   BIT(1)
#define BQ24259_NTC_FAULT_HOT    BIT(0)
#define BQ24259_NTC_FAULT_RSVD   3U

/**
 * @brief Device-specific charger properties.
 *
 * These values start at CHARGER_PROP_CUSTOM_BEGIN and are passed through
 * charger_get_prop() / charger_set_prop().
 */
enum bq24259_charger_property {
	/** Latched fault byte captured by the last fault read (uint32_t). */
	BQ24259_PROP_FAULT_LATCHED = CHARGER_PROP_CUSTOM_BEGIN,
	/** Current fault byte captured by the last fault read (uint32_t). */
	BQ24259_PROP_FAULT_CURRENT,
	/** I2C watchdog timeout in milliseconds (uint32_t, 0/40000/80000/160000). */
	BQ24259_PROP_WATCHDOG_TIMEOUT_MS,
	/** Write true to reset the I2C watchdog timer (bool, set only). */
	BQ24259_PROP_WATCHDOG_REFRESH,
	/** Enable automatic charge termination (bool). */
	BQ24259_PROP_TERMINATION_ENABLED,
	/** Fast-charge safety timer in hours (int, 0/5/8/12/20; 0 disables). */
	BQ24259_PROP_SAFETY_TIMER_HOURS,
	/** Slow the safety timer in DPM, thermal regulation or low-current mode (bool). */
	BQ24259_PROP_SAFETY_TIMER_SLOWDOWN,
	/** Precharge-to-fast-charge threshold (int, 2800000 or 3000000 uV). */
	BQ24259_PROP_PRECHARGE_THRESHOLD_UV,
	/** Recharge threshold below VREG (int, 100000 or 300000 uV). */
	BQ24259_PROP_RECHARGE_OFFSET_UV,
	/** Input high impedance (bool). Changes are blocked while OTG owns VBUS. */
	BQ24259_PROP_HIZ_ENABLED,
	/** Read detection busy or write true to re-detect the external input (bool). */
	BQ24259_PROP_INPUT_REDETECT,
	/**
	 * Scale fast charge to 20% and precharge to 50% (bool).
	 * First disable automatic termination. The host must supervise charging
	 * and explicitly stop it when the battery is full in this mode.
	 */
	BQ24259_PROP_FORCE_20_PERCENT,
	/** Die temperature regulation threshold (int, 60/80/100/120 degrees C). */
	BQ24259_PROP_THERMAL_REGULATION_C,
	/** Boost hot threshold with a 103AT thermistor (int, 55/60/65; 0 disables). */
	BQ24259_PROP_BOOST_HOT_C,
	/** Boost cold threshold with a 103AT thermistor (int, -10/-20 degrees C). */
	BQ24259_PROP_BOOST_COLD_C,
};

/** Source reported by REG08. UNKNOWN includes ongoing source detection. */
enum bq24259_input_source {
	BQ24259_INPUT_UNKNOWN,
	BQ24259_INPUT_USB_HOST,
	BQ24259_INPUT_ADAPTER,
	BQ24259_INPUT_OTG,
};

/** Power path state from a single REG08 read. */
struct bq24259_system_status {
	enum bq24259_input_source input_source;
	bool power_good;
	bool in_dpm;
	bool thermal_regulation;
	bool system_min_regulation;
};

/** @brief Read the current input and power path state. */
int bq24259_get_system_status(const struct device *dev, struct bq24259_system_status *status);

/**
 * @brief Fault callback.
 *
 * @param dev Charger device.
 * @param latched Fault byte returned by the first read of register 09h.  The
 *                non-NTC bits are latched since the previous read; the NTC
 *                bits always describe the current temperature condition.
 * @param current Fault byte returned by the second, immediately following
 *                read of register 09h.  All bits describe the current state.
 * @param user_data Opaque pointer registered with the callback.
 *
 * The callback runs in the driver alert work item, the system workqueue when
 * polling, or the caller's thread when HEALTH or
 * bq24259_read_faults() performs the read.  It must not call back into the
 * charger API.
 */
typedef void (*bq24259_fault_callback_t)(const struct device *dev,
					 uint8_t latched, uint8_t current,
					 void *user_data);

/**
 * @brief Register or clear the fault callback.
 *
 * @param dev Charger device.
 * @param callback Callback, or NULL to clear.
 * @param user_data Opaque pointer passed to the callback.
 *
 * @retval 0 Callback updated.
 * @retval -EINVAL Invalid device.
 */
int bq24259_set_fault_callback(const struct device *dev,
			       bq24259_fault_callback_t callback,
			       void *user_data);

/**
 * @brief Read the latched/current fault pair now.
 *
 * Performs the two consecutive reads of register 09h required by the
 * datasheet: the first returns the fault latched since the previous read and
 * clears it, the second returns the faults that are still present.  The NTC
 * bits are current in both reads.  The cached fault values and the registered
 * fault callback are updated.
 *
 * @param dev Charger device.
 * @param latched Optional output for the first read.
 * @param current Optional output for the second read.
 *
 * @retval 0 Fault pair read.
 * @retval -EINVAL Invalid device.
 * @retval -EIO I2C transfer failed.
 */
int bq24259_read_faults(const struct device *dev, uint8_t *latched,
			uint8_t *current);

/**
 * @brief Copy the fault bytes captured by the last read.
 *
 * This does not touch the device. The latched byte remains available when
 * the second I2C read fails. Request it separately if the current byte is invalid.
 *
 * @param dev Charger device.
 * @param latched Optional output.
 * @param current Optional output.
 *
 * @retval 0 Values copied.
 * @retval -EINVAL Invalid device.
 * @retval -ENODATA A requested fault byte is unavailable.
 */
int bq24259_get_last_fault(const struct device *dev, uint8_t *latched,
			   uint8_t *current);

/**
 * @brief Reset the I2C watchdog timer.
 *
 * The driver does this automatically at half the configured timeout when the
 * watchdog is enabled.  Consecutive resets are spaced by the datasheet's
 * 20 us minimum.
 *
 * @param dev Charger device.
 *
 * @retval 0 Watchdog reset.
 * @retval -EINVAL Invalid device.
 * @retval -EIO I2C transfer failed.
 */
int bq24259_refresh_watchdog(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_CHARGER_BQ24259_H_ */
