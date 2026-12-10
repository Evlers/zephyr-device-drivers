/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MAX17055 ModelGauge m5 EZ fuel gauge, standard fuel_gauge API plus the
 * device-specific alert and learned-parameter helpers.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_MAX17055_H_
#define ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_MAX17055_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Status (00h) bits. */
#define MAX17055_STATUS_BR    BIT(15) /**< Battery removal */
#define MAX17055_STATUS_SMX   BIT(14) /**< SOC above SAlrtTh */
#define MAX17055_STATUS_TMX   BIT(13) /**< Temperature above TAlrtTh */
#define MAX17055_STATUS_VMX   BIT(12) /**< Voltage above VAlrtTh */
#define MAX17055_STATUS_BI    BIT(11) /**< Battery insertion */
#define MAX17055_STATUS_SMN   BIT(10) /**< SOC below SAlrtTh */
#define MAX17055_STATUS_TMN   BIT(9)  /**< Temperature below TAlrtTh */
#define MAX17055_STATUS_VMN   BIT(8)  /**< Voltage below VAlrtTh */
#define MAX17055_STATUS_DSOCI BIT(7)  /**< 1% SOC change */
#define MAX17055_STATUS_IMX   BIT(6)  /**< Current above IAlrtTh */
#define MAX17055_STATUS_BST   BIT(3)  /**< Battery absent */
#define MAX17055_STATUS_IMN   BIT(2)  /**< Current below IAlrtTh */
#define MAX17055_STATUS_POR   BIT(1)  /**< Power-on reset occurred */

/** Latched alert bits; POR and the battery-status bit are not included. */
#define MAX17055_STATUS_ALERT_MASK                                                \
	(MAX17055_STATUS_BR | MAX17055_STATUS_SMX | MAX17055_STATUS_TMX |         \
	 MAX17055_STATUS_VMX | MAX17055_STATUS_BI | MAX17055_STATUS_SMN |         \
	 MAX17055_STATUS_TMN | MAX17055_STATUS_VMN | MAX17055_STATUS_DSOCI |      \
	 MAX17055_STATUS_IMX | MAX17055_STATUS_IMN)

/** FStat (3Dh) bits. */
#define MAX17055_FSTAT_DNR BIT(0) /**< Model refresh not complete */
#define MAX17055_FSTAT_FQ  BIT(7) /**< End-of-charge qualification */

/** Register addresses. */
#define MAX17055_REG_STATUS       0x00
#define MAX17055_REG_VALRT_TH     0x01
#define MAX17055_REG_TALRT_TH     0x02
#define MAX17055_REG_SALRT_TH     0x03
#define MAX17055_REG_AT_RATE      0x04
#define MAX17055_REG_REP_CAP      0x05
#define MAX17055_REG_REP_SOC      0x06
#define MAX17055_REG_AGE          0x07
#define MAX17055_REG_TEMP         0x08
#define MAX17055_REG_VCELL        0x09
#define MAX17055_REG_CURRENT      0x0a
#define MAX17055_REG_AVG_CURRENT  0x0b
#define MAX17055_REG_QRESIDUAL    0x0c
#define MAX17055_REG_MIXSOC       0x0d
#define MAX17055_REG_AVSOC        0x0e
#define MAX17055_REG_MIXCAP       0x0f
#define MAX17055_REG_FULLCAP_REP  0x10
#define MAX17055_REG_TTE          0x11
#define MAX17055_REG_FULLSOC_THR  0x13
#define MAX17055_REG_AVG_TA       0x16
#define MAX17055_REG_CYCLES       0x17
#define MAX17055_REG_DESIGNCAP    0x18
#define MAX17055_REG_AVG_VCELL    0x19
#define MAX17055_REG_MAXMIN_TEMP  0x1a
#define MAX17055_REG_MAXMIN_VOLT  0x1b
#define MAX17055_REG_MAXMIN_CURR  0x1c
#define MAX17055_REG_CONFIG       0x1d
#define MAX17055_REG_ICHGTERM     0x1e
#define MAX17055_REG_AVCAP        0x1f
#define MAX17055_REG_TTF          0x20
#define MAX17055_REG_DEVNAME      0x21
#define MAX17055_REG_FULLCAP_NOM  0x23
#define MAX17055_REG_RCOMP0       0x38
#define MAX17055_REG_TEMPCO       0x39
#define MAX17055_REG_DIE_TEMP     0x34
#define MAX17055_REG_VEMPTY       0x3a
#define MAX17055_REG_FSTAT        0x3d
#define MAX17055_REG_DQACC        0x45
#define MAX17055_REG_DPACC        0x46
#define MAX17055_REG_COMMAND      0x60
#define MAX17055_REG_HIBCFG       0xba
#define MAX17055_REG_CONFIG2      0xbb
#define MAX17055_REG_MODELCFG     0xdb
#define MAX17055_REG_VFSOC        0xff

/** ModelCfg (DBh). */
#define MAX17055_MODELCFG_REFRESH BIT(15)
#define MAX17055_MODELCFG_VCHG    BIT(10)
#define MAX17055_MODELCFG_MODEL_MASK  0x00f0U
#define MAX17055_MODELCFG_MODEL_SHIFT 4

/** Config (1Dh). */
#define MAX17055_CONFIG_TSEL  BIT(15)
#define MAX17055_CONFIG_SS    BIT(14)
#define MAX17055_CONFIG_TS    BIT(13)
#define MAX17055_CONFIG_VS    BIT(12)
#define MAX17055_CONFIG_IS    BIT(11)
#define MAX17055_CONFIG_AINSH BIT(10)
#define MAX17055_CONFIG_TEN   BIT(9)
#define MAX17055_CONFIG_TEX   BIT(8)
#define MAX17055_CONFIG_SHDN  BIT(7)
#define MAX17055_CONFIG_ETHRM BIT(4)
#define MAX17055_CONFIG_FTHRM BIT(3)
#define MAX17055_CONFIG_AEN   BIT(2)
#define MAX17055_CONFIG_BEI   BIT(1)
#define MAX17055_CONFIG_BER   BIT(0)

/** Config2 (BBh). */
#define MAX17055_CONFIG2_DSOCEN BIT(7)

/** Command (60h) values used to leave hibernate mode. */
#define MAX17055_COMMAND_WAKEUP 0x0090
#define MAX17055_COMMAND_CLEAR  0x0000

/** Expected DevName (21h). */
#define MAX17055_DEVNAME_VALUE 0x4010

/**
 * @brief Learned battery parameters.
 *
 * Capture this structure after the gauge has learned the cell and restore it
 * after a POR event.  The structure is packed so it may be stored as an
 * opaque blob by the application (for example in Zephyr settings).  The
 * driver never writes flash by itself.
 */
struct max17055_learned_params {
	uint32_t magic;
	uint16_t rcomp0;
	uint16_t tempco;
	uint16_t fullcap_nom;
	uint16_t fullcap_rep;
	uint16_t cycles;
	uint16_t repsoc;
	uint32_t profile_crc;
	uint32_t crc;
};

/** Alert callback, called from the driver alert work item. */
typedef void (*max17055_alert_callback_t)(const struct device *dev,
					  uint16_t status, void *user_data);

/**
 * @brief Register an application alert callback.
 *
 * The driver reads and clears its own Status alert bits before invoking the
 * callback.  The callback runs in the driver alert work item and must not
 * call back into the fuel gauge API.
 *
 * @retval 0 Callback registered.
 * @retval -EINVAL Invalid device.
 */
int max17055_set_alert_callback(const struct device *dev,
				max17055_alert_callback_t callback,
				void *user_data);

/**
 * @brief Read the Status value captured by the last alert dispatch.
 *
 * @retval 0 Status copied.
 * @retval -EINVAL Invalid device.
 * @retval -ENODATA No alert has been dispatched since boot.
 */
int max17055_get_last_alert(const struct device *dev, uint16_t *status);

/**
 * @brief Run the ModelGauge m5 EZ model configuration.
 *
 * The write sequence is performed only when Status.POR is set, unless
 * @p force is true.  With POR clear the learned values are retained and the
 * function returns -EALREADY without writing the model registers.
 *
 * @retval 0 Model configured.
 * @retval -EALREADY POR is clear and @p force is false.
 * @retval -EIO Register write or model-refresh timeout.
 */
int max17055_configure(const struct device *dev, bool force);

/**
 * @brief Apply non-learning runtime configuration (Config/Config2).
 *
 * This enables the thermistor path and shared-alert bits, and enforces the
 * devicetree profile parameters IChgTerm, FullSOCThr and VEmpty.  It does not
 * touch DesignCap, dQAcc, dPAcc or ModelCfg, so learned values and the EZ
 * model are preserved.  Safe to call repeatedly.
 *
 * @retval 0 Configuration applied and verified.
 * @retval Negative I2C error.
 */
int max17055_apply_runtime_config(const struct device *dev);

/**
 * @brief Capture the current learned parameters.
 *
 * @retval 0 Captured.
 * @retval -EIO Register read failed.
 */
int max17055_learned_capture(const struct device *dev,
			     struct max17055_learned_params *params);

/**
 * @brief Restore learned parameters captured by max17055_learned_capture().
 *
 * The profile CRC must match this devicetree instance.  The caller is
 * responsible for deciding when to restore; the typical policy is to restore
 * only after a POR was observed.  Restore is allowed when this boot ran the
 * model configuration, or when @p force is true; it is refused otherwise so
 * live learned state is not overwritten accidentally.
 *
 * @retval 0 Restored and verified.
 * @retval -EALREADY The model was not configured in this boot and @p force is
 *         false.
 * @retval -EINVAL Invalid or mismatched parameters.
 * @retval -EIO Register write failed.
 */
int max17055_learned_restore(const struct device *dev,
			     const struct max17055_learned_params *params,
			     bool force);

/**
 * @brief Validate a learned-parameter blob against this device profile.
 *
 * @retval true Blob magic, CRC and profile match.
 * @retval false Blob is invalid or belongs to another battery/profile.
 */
bool max17055_learned_params_valid(const struct device *dev,
				   const struct max17055_learned_params *params);

/**
 * @brief Return the CRC of the compile-time battery profile.
 *
 * Applications can use this to tag their own persistent storage.
 */
uint32_t max17055_profile_crc(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_MAX17055_H_ */
