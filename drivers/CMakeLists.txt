# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_DISPLAY_POLCD_P0397BR009 display)
add_subdirectory_ifdef(CONFIG_MFD_BQ24259 mfd)
add_subdirectory_ifdef(CONFIG_CHARGER_BQ24259 charger)
add_subdirectory_ifdef(CONFIG_FUEL_GAUGE_MAX17055 fuel_gauge)
if(CONFIG_REGULATOR_EA3056 OR CONFIG_REGULATOR_BQ24259)
  add_subdirectory(regulator)
endif()
