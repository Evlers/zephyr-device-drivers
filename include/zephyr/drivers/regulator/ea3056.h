/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Everanalog EA3056 regulator extensions.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_REGULATOR_EA3056_H_
#define ZEPHYR_INCLUDE_DRIVERS_REGULATOR_EA3056_H_

#include <stdbool.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Read the EA3056 output gate state
 *
 * @param dev EA3056 device
 * @param allowed True when the I2C output gate allows the channel to run.
 *                An external EN pin can still inhibit the output.
 *
 * @retval 0 Gate state read
 * @retval -EINVAL Invalid device or output pointer
 * @retval -errno I2C transfer failed
 */
int ea3056_get_enable_gate(const struct device *dev, bool *allowed);

#ifdef __cplusplus
}
#endif

#endif
