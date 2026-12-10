/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TI BQ24259 MFD register access and shared controls.
 *
 * The charger and regulator child drivers share the parent I2C device and
 * its mutex through these helpers.  Register definitions live here so the
 * children do not duplicate the chip layout.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MFD_BQ24259_H_
#define ZEPHYR_INCLUDE_DRIVERS_MFD_BQ24259_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Register map. */
#define BQ24259_REG_INPUT_SRC_CTRL 0x00U
#define BQ24259_REG_PWRON_CFG      0x01U
#define BQ24259_REG_CHG_CUR_CTRL   0x02U
#define BQ24259_REG_PRECHG_TERM    0x03U
#define BQ24259_REG_CHG_VOLT_CTRL  0x04U
#define BQ24259_REG_TERM_TIMER     0x05U
#define BQ24259_REG_BOOST_THERM    0x06U
#define BQ24259_REG_MISC_CTRL      0x07U
#define BQ24259_REG_SYSTEM_STATUS  0x08U
#define BQ24259_REG_NEW_FAULT      0x09U
#define BQ24259_REG_VENDOR_REV     0x0AU

/* REG00: Input Source Control. */
#define BQ24259_EN_HIZ        BIT(7)
#define BQ24259_VINDPM_MASK   0x78U
#define BQ24259_VINDPM_SHIFT  3
#define BQ24259_IINLIM_MASK   0x07U
#define BQ24259_IINLIM_SHIFT  0
#define BQ24259_VINDPM_BASE_UV 3880000U
#define BQ24259_VINDPM_STEP_UV 80000U
#define BQ24259_VINDPM_MAX_UV  5080000U

/* REG01: Power-On Configuration. */
#define BQ24259_REG_RESET     BIT(7)
#define BQ24259_WDT_RESET     BIT(6)
#define BQ24259_OTG_CONFIG    BIT(5)
#define BQ24259_CHG_CONFIG    BIT(4)
#define BQ24259_SYS_MIN_MASK  0x0EU
#define BQ24259_SYS_MIN_SHIFT 1
#define BQ24259_BOOST_LIM     BIT(0)
#define BQ24259_BOOST_LIM_LOW_UA  1000000
#define BQ24259_BOOST_LIM_HIGH_UA 1500000
#define BQ24259_SYS_MIN_BASE_UV 3000000U
#define BQ24259_SYS_MIN_STEP_UV 100000U
#define BQ24259_SYS_MIN_MAX_UV  3700000U

/* REG02: Charge Current Control. */
#define BQ24259_ICHG_MASK      0x7CU
#define BQ24259_ICHG_SHIFT     2
#define BQ24259_BCOLD          BIT(1)
#define BQ24259_FORCE_20PCT    BIT(0)
#define BQ24259_ICHG_BASE_UA   512000U
#define BQ24259_ICHG_STEP_UA   64000U
#define BQ24259_ICHG_MAX_SEL   24U
#define BQ24259_ICHG_MAX_UA    2048000U

/* REG03: Pre-Charge and Termination Current Control. */
#define BQ24259_IPRECHG_MASK   0xF0U
#define BQ24259_IPRECHG_SHIFT  4
#define BQ24259_ITERM_MASK     0x07U
#define BQ24259_ITERM_SHIFT    0
#define BQ24259_IPRECHG_MIN_UA 128000U
#define BQ24259_IPRECHG_MAX_UA 2048000U
#define BQ24259_IPRECHG_MAX_SEL 15U
#define BQ24259_ITERM_BASE_UA  128000U
#define BQ24259_ITERM_STEP_UA  128000U
#define BQ24259_ITERM_MAX_SEL  7U

/* REG04: Charge Voltage Control. */
#define BQ24259_VREG_MASK      0xFCU
#define BQ24259_VREG_SHIFT     2
#define BQ24259_VREG_BASE_UV   3504000U
#define BQ24259_VREG_STEP_UV   16000U
#define BQ24259_VREG_MAX_UV    4400000U
#define BQ24259_VREG_MAX_SEL   56U
#define BQ24259_BATLOWV        BIT(1)
#define BQ24259_VRECHG         BIT(0)

/* REG05: Charge Termination/Timer Control. */
#define BQ24259_EN_TERM        BIT(7)
#define BQ24259_WATCHDOG_MASK   0x30U
#define BQ24259_WATCHDOG_SHIFT 4
#define BQ24259_EN_TIMER       BIT(3)
#define BQ24259_CHG_TIMER_MASK GENMASK(2, 1)

/* REG06: Boost Voltage/Thermal Regulation Control. */
#define BQ24259_BOOSTV_MASK    0xF0U
#define BQ24259_BOOSTV_SHIFT   4
#define BQ24259_BOOSTV_BASE_UV 4550000U
#define BQ24259_BOOSTV_STEP_UV 64000U
#define BQ24259_BOOSTV_MAX_UV  5510000U
#define BQ24259_BHOT_MASK      GENMASK(3, 2)
#define BQ24259_TREG_MASK      GENMASK(1, 0)

/* REG07: Misc Operation Control. */
#define BQ24259_INPUT_REDETECT BIT(7)
#define BQ24259_TMR2X_EN       BIT(6)
#define BQ24259_FAULT_INT_EN   GENMASK(1, 0)
#define BQ24259_BATFET_DIS    BIT(5)

/* REG08: System Status. */
#define BQ24259_VBUS_STAT_MASK 0xC0U
#define BQ24259_VBUS_STAT_SHIFT 6
#define BQ24259_CHRG_STAT_MASK 0x30U
#define BQ24259_CHRG_STAT_SHIFT 4
#define BQ24259_DPM_STAT       BIT(3)
#define BQ24259_PG_STAT        BIT(2)
#define BQ24259_THERM_STAT     BIT(1)
#define BQ24259_VSYS_STAT      BIT(0)
#define BQ24259_VBUS_HOST      1U
#define BQ24259_VBUS_ADAPTER   2U
#define BQ24259_VBUS_OTG       3U

/* REG0A: Vendor/Part/Revision Status. */
#define BQ24259_PN_MASK        0xE0U
#define BQ24259_PN_SHIFT       5
#define BQ24259_PN_BQ24259     1U

#define BQ24259_WATCHDOG_40S   40000U
#define BQ24259_WATCHDOG_80S   80000U
#define BQ24259_WATCHDOG_160S  160000U

/**
 * @brief Read one BQ24259 register.
 *
 * @param dev Parent MFD device.
 * @param reg Register address.
 * @param val Destination.
 *
 * @retval 0 Read completed.
 * @retval -errno I2C transfer failed.
 */
int bq24259_reg_read(const struct device *dev, uint8_t reg, uint8_t *val);

/**
 * @brief Write one BQ24259 register.
 *
 * @param dev Parent MFD device.
 * @param reg Register address.
 * @param val Value to write.
 *
 * @retval 0 Write completed.
 * @retval -errno I2C transfer failed.
 */
int bq24259_reg_write(const struct device *dev, uint8_t reg, uint8_t val);

/**
 * @brief Read-modify-write one BQ24259 register.
 *
 * @param dev Parent MFD device.
 * @param reg Register address.
 * @param mask Bits to change.
 * @param val New value for the masked bits.
 *
 * @retval 0 Update completed.
 * @retval -errno I2C transfer failed.
 */
int bq24259_reg_update(const struct device *dev, uint8_t reg, uint8_t mask,
		       uint8_t val);

/**
 * @brief Read the programmed SYS_MIN threshold in microvolts.
 *
 * The actual SYS output voltage also depends on the battery voltage and load.
 */
int bq24259_get_system_min_voltage(const struct device *dev, uint32_t *uv);

/**
 * @brief Read the latched and current REG09 fault bytes under one lock.
 *
 * first_valid indicates whether the first read cleared the hardware latch,
 * including when the second read fails and the function returns an error.
 * Non-NTC faults are latched. NTC bits describe live conditions in both bytes.
 */
int bq24259_read_fault_pair(const struct device *dev, uint8_t *first, uint8_t *second,
			  bool *first_valid);

/** @brief Set the host watchdog timeout in milliseconds. Zero disables it. */
int bq24259_watchdog_set(const struct device *dev, uint32_t timeout_ms);

/** @brief Recover expired configuration or reset the active host watchdog. */
int bq24259_watchdog_refresh(const struct device *dev);

/** @brief Apply the charge request. Enabling while OTG owns VBUS returns -EBUSY. */
int bq24259_charge_set(const struct device *dev, bool enable);

/** @brief Read configuration after checking for a pending watchdog recovery. */
int bq24259_read_config(const struct device *dev, uint8_t reg, uint8_t *value);

/** @brief Change input high impedance. Returns -EBUSY while OTG owns VBUS. */
int bq24259_input_set_hiz(const struct device *dev, bool enable);

/** @brief Start input current detection with external VBUS present. */
int bq24259_input_redetect(const struct device *dev);

/** @brief Enable OTG when external input power is absent. */
int bq24259_otg_enable(const struct device *dev);

/** @brief Stop OTG, restore HIZ and apply the latest charge request. */
int bq24259_otg_disable(const struct device *dev);

/**
 * @brief Read the live OTG boost state.
 *
 * @param dev Parent MFD device.
 * @param enabled True when OTG_CONFIG is set and VBUS_STAT reports OTG.
 *
 * @retval 0 State read.
 * @retval -errno I2C transfer failed.
 */
int bq24259_otg_is_enabled(const struct device *dev, bool *enabled);

/**
 * @brief Close the battery FET.
 *
 * @param dev Parent MFD device.
 *
 * @retval 0 BATFET enabled.
 * @retval -errno I2C transfer failed.
 */
int bq24259_batfet_enable(const struct device *dev);

/**
 * @brief Read the live BATFET state.
 *
 * @param dev Parent MFD device.
 * @param enabled True when BATFET_DIS is clear.
 *
 * @retval 0 State read.
 * @retval -errno I2C transfer failed.
 */
int bq24259_batfet_is_enabled(const struct device *dev, bool *enabled);

/**
 * @brief Enter BATFET ship mode.
 *
 * Disables charging and OTG first, stops the I2C watchdog, then opens the
 * battery FET.  The system remains powered only while external VBUS is
 * present; callers must ensure that is safe.
 *
 * @param dev Parent MFD device.
 *
 * @retval 0 Ship mode sequence completed.
 * @retval -errno I2C transfer failed.
 */
int bq24259_enter_ship_mode(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MFD_BQ24259_H_ */
