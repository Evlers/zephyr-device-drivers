# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

zephyr_library_amend()
zephyr_library_sources_ifdef(CONFIG_MFD_BQ24259 mfd_bq24259.c)
