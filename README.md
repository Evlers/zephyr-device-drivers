# zephyr-components

[简体中文](README.zh-CN.md) | English

A Zephyr module of reusable drivers for off-SoC components: RGB panels,
touch controllers, PMICs, audio amplifiers and sensors.

This module is independent of any SoC, board or product.  It provides no
SoC, board or application code; the drivers use standard Zephyr device
APIs and devicetree bindings.

## Layout

```text
zephyr-components/
├── zephyr/module.yml          # module name, build entry and dts_root
├── CMakeLists.txt             # module build entry
├── Kconfig                    # module Kconfig entry
├── drivers/
│   └── display/               # display component drivers
│       ├── CMakeLists.txt
│       ├── Kconfig            # CONFIG_DISPLAY_POLCD_P0397BR009
│       └── panel_p0397br009.c # Polcd P0397BR009 panel control
└── dts/bindings/
    ├── display/polcd,p0397br009.yaml  # panel binding
    └── vendor-prefixes.txt            # polcd vendor prefix
```

## Drivers

| Driver | Binding | Kconfig |
| --- | --- | --- |
| Polcd P0397BR009-V5-CTP panel control | `polcd,p0397br009` | `CONFIG_DISPLAY_POLCD_P0397BR009` |

The panel device initializes itself at `POST_KERNEL`; a display controller
does not need to reference it with a `panel` phandle.

## Integration

Add the module to the build before `find_package(Zephyr)`, for example:

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "/path/to/zephyr-components")
```

The module exposes its bindings through `dts_root`, so no extra devicetree
configuration is required.
