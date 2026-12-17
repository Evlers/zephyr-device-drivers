# zephyr-device-drivers

[English](README.md) | 简体中文

面向 SoC 外部器件的可复用 Zephyr 驱动模块，例如 RGB 面板、电池充电器、
电量计和 PMIC 稳压器。

本模块不绑定任何 SoC、板级或产品，不提供 SoC、board 或应用代码；驱动只使用
标准 Zephyr 设备 API 和 devicetree binding。

## 目录

```text
zephyr-device-drivers/
├── zephyr/module.yml          # 模块名、构建入口和 dts_root
├── CMakeLists.txt             # 模块构建入口
├── Kconfig                    # 模块 Kconfig 入口
├── include/                   # 驱动专用公共头文件
├── drivers/
│   ├── charger/               # TI BQ24259 充电器子设备
│   ├── display/               # Polcd P0397BR009 panel 控制
│   ├── fuel_gauge/            # Maxim MAX17055 电量计
│   ├── mfd/                   # TI BQ24259 MFD 父设备
│   └── regulator/             # EA3056 与 BQ24259 稳压器
└── dts/bindings/
    ├── charger/ti,bq24259-charger.yaml
    ├── display/polcd,p0397br009.yaml
    ├── fuel-gauge/maxim,max17055-fuel-gauge.yaml
    ├── mfd/ti,bq24259.yaml
    ├── regulator/everanalog,ea3056.yaml
    ├── regulator/ti,bq24259-regulator.yaml
    └── vendor-prefixes.txt
```

## 驱动

| 驱动 | Binding | Kconfig |
| --- | --- | --- |
| Polcd P0397BR009-V5-CTP panel 控制 | `polcd,p0397br009` | `CONFIG_DISPLAY_POLCD_P0397BR009` |
| TI BQ24259 电源路径与 SYS_MIN 门限 | `ti,bq24259` | `CONFIG_MFD_BQ24259` |
| TI BQ24259 充电器 | `ti,bq24259-charger` | `CONFIG_CHARGER_BQ24259` |
| TI BQ24259 OTG/BATFET 稳压器 | `ti,bq24259-regulator` | `CONFIG_REGULATOR_BQ24259` |
| Maxim MAX17055 ModelGauge m5 EZ 电量计 | `maxim,max17055-fuel-gauge` | `CONFIG_FUEL_GAUGE_MAX17055` |
| Everanalog EA3056 PMIC 稳压器 | `everanalog,ea3056` | `CONFIG_REGULATOR_EA3056` |

panel 设备在 `POST_KERNEL` 自行初始化；display 控制器不需要通过 `panel`
phandle 引用它。

## 集成

在 `find_package(Zephyr)` 之前把模块加入构建，例如：

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "/path/to/zephyr-device-drivers")
```

模块通过 `dts_root` 暴露 binding，不需要额外的 devicetree 配置。
