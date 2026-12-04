# zephyr-components

面向 SoC 外部器件的可复用 Zephyr 驱动模块：RGB 面板、触摸控制器、PMIC、
音频功放和传感器。

本模块不绑定任何 SoC、板级或产品，不提供 SoC、board 或应用代码；驱动只使用
标准 Zephyr 设备 API 和 devicetree binding。

## 目录

```text
zephyr-components/
├── zephyr/module.yml
├── CMakeLists.txt
├── Kconfig
├── drivers/
│   └── display/
│       ├── CMakeLists.txt
│       ├── Kconfig
│       └── panel_p0397br009.c
└── dts/bindings/
    ├── display/polcd,p0397br009.yaml
    └── vendor-prefixes.txt
```

## 驱动

| 驱动 | Binding | Kconfig |
| --- | --- | --- |
| Polcd P0397BR009-V5-CTP panel 控制 | `polcd,p0397br009` | `CONFIG_DISPLAY_POLCD_P0397BR009` |

panel 设备在 `POST_KERNEL` 自行初始化；display 控制器不需要通过 `panel`
phandle 引用它。

## 集成

在 `find_package(Zephyr)` 之前把模块加入构建，例如：

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "/path/to/zephyr-components")
```

模块通过 `dts_root` 暴露 binding，不需要额外的 devicetree 配置。
