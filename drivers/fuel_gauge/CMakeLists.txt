# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

zephyr_library_amend()
zephyr_library_sources_ifdef(CONFIG_FUEL_GAUGE_MAX17055 max17055.c)
