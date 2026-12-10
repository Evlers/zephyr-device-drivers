# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

zephyr_library_amend()
zephyr_library_sources_ifdef(CONFIG_REGULATOR_EA3056 regulator_ea3056.c)
zephyr_library_sources_ifdef(CONFIG_REGULATOR_BQ24259 regulator_bq24259.c)
