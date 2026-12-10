# Copyright (c) 2026 Evlers
# SPDX-License-Identifier: Apache-2.0

#
# Reusable drivers for components external to the SoC.
#
# Bindings are discovered through the module's dts_root.  Drivers amend the
# matching upstream driver library instead of creating a new one.

zephyr_include_directories(include)

add_subdirectory(drivers)
