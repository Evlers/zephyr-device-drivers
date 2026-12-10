# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources_ifdef(CONFIG_REGULATOR_BQ24259 regulator_bq24259.c)
