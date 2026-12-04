# SPDX-License-Identifier: Apache-2.0

zephyr_library_amend()
zephyr_library_sources_ifdef(CONFIG_DISPLAY_POLCD_P0397BR009 panel_p0397br009.c)
