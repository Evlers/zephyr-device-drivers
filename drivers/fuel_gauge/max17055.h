/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Private MAX17055 driver constants.  Register and bit definitions are in
 * the public <zephyr/drivers/fuel_gauge/max17055.h> header.
 */

#ifndef ZEPHYR_DRIVERS_FUEL_GAUGE_MAX17055_H_
#define ZEPHYR_DRIVERS_FUEL_GAUGE_MAX17055_H_

#include <stdint.h>

#include <zephyr/drivers/fuel_gauge/max17055.h>
#include <zephyr/sys/util.h>

/* Conversion constants. */
#define MAX17055_VOLTAGE_LSB_NUM 78125U
#define MAX17055_VOLTAGE_LSB_DEN 1000U
#define MAX17055_CURRENT_LSB_UV  1562500U
#define MAX17055_CAPACITY_LSB_UV 5000000U
#define MAX17055_TEMP_LSB_BITS   256

/* Model refresh timing, from the Maxim software implementation guide. */
#define MAX17055_DNR_TIMEOUT_MS    1000
#define MAX17055_MODEL_TIMEOUT_MS  1000
#define MAX17055_OUTPUT_SETTLE_MS  351
#define MAX17055_IO_RETRIES        3
#define MAX17055_LEARNED_SETTLE_MS 350
#define MAX17055_LEARNED_MAGIC     0x4d35354cU
#define MAX17055_LEARNED_DPACC     0x0c80

#endif /* ZEPHYR_DRIVERS_FUEL_GAUGE_MAX17055_H_ */
