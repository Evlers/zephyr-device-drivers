# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

zephyr_library_amend()
zephyr_library_sources_ifdef(CONFIG_CHARGER_BQ24259 charger_bq24259.c)
