# zephyr-device-drivers

[简体中文](README.zh-CN.md) | English

A Zephyr module of reusable drivers for off-SoC components such as RGB
panels, battery chargers, fuel gauges and PMIC regulators.

This module is independent of any SoC, board or product.  It provides no
SoC, board or application code; the drivers use standard Zephyr device
APIs and devicetree bindings.

## Layout

```text
zephyr-device-drivers/
├── zephyr/module.yml          # module name, build entry and dts_root
├── CMakeLists.txt             # module build entry
├── Kconfig                    # module Kconfig entry
├── include/                   # driver-specific public headers
├── drivers/
│   ├── charger/               # TI BQ24259 charger child
│   ├── display/               # Polcd P0397BR009 panel control
│   ├── fuel_gauge/            # Maxim MAX17055 fuel gauge
│   ├── mfd/                   # TI BQ24259 MFD parent
│   └── regulator/             # EA3056 and BQ24259 regulators
└── dts/bindings/
    ├── charger/ti,bq24259-charger.yaml
    ├── display/polcd,p0397br009.yaml
    ├── fuel-gauge/maxim,max17055-fuel-gauge.yaml
    ├── mfd/ti,bq24259.yaml
    ├── regulator/everanalog,ea3056.yaml
    ├── regulator/ti,bq24259-regulator.yaml
    └── vendor-prefixes.txt
```

## Drivers

| Driver | Binding | Kconfig |
| --- | --- | --- |
| Polcd P0397BR009-V5-CTP panel control | `polcd,p0397br009` | `CONFIG_DISPLAY_POLCD_P0397BR009` |
| TI BQ24259 power path and SYS_MIN threshold | `ti,bq24259` | `CONFIG_MFD_BQ24259` |
| TI BQ24259 charger | `ti,bq24259-charger` | `CONFIG_CHARGER_BQ24259` |
| TI BQ24259 OTG/BATFET regulators | `ti,bq24259-regulator` | `CONFIG_REGULATOR_BQ24259` |
| Maxim MAX17055 ModelGauge m5 EZ fuel gauge | `maxim,max17055-fuel-gauge` | `CONFIG_FUEL_GAUGE_MAX17055` |
| Everanalog EA3056 PMIC regulators | `everanalog,ea3056` | `CONFIG_REGULATOR_EA3056` |

The panel device initializes itself at `POST_KERNEL`; a display controller
does not need to reference it with a `panel` phandle.

## Integration

Add the module to the build before `find_package(Zephyr)`, for example:

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "/path/to/zephyr-device-drivers")
```

The module exposes its bindings through `dts_root`, so no extra devicetree
configuration is required.
