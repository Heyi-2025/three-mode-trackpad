# 沁恒 CH585 / CH584 SDK 来源

本目录收录 [OpenWCH 的 CH585 例程](https://github.com/openwch/ch585/tree/bd4cc37d2089bad2ca132a433755ecb0b0d1438e/EVT/EXAM)中本工程使用的 55 个文件。上游提交 `bd4cc37d2089bad2ca132a433755ecb0b0d1438e`。引入时已逐项核对 Git 文件对象，包括两个静态库。

| 本目录 | 上游路径 | 用途 |
|---|---|---|
| `Ld/`、`RVMSIS/`、`Startup/`、`StdPeriphDriver/` | `EVT/EXAM/SRC/` 下同名目录 | 启动、链接、外设驱动和 `libISP585.a` |
| `BLE/HAL/`、`BLE/LIB/` | `EVT/EXAM/BLE/` 下同名目录 | RF Basic、时钟调度、`libCH58xBLE.a` |

上游仓库的 [Apache License 2.0](LICENSE) 和文件内的厂商声明随附保留。厂商声明说明软件及二进制用于沁恒生产的微控制器。这里的目标芯片为 CH585M 和 CH584F。本目录的许可证仅说明上游材料的来源和许可。

部分厂商注释为 GBK 编码，查看时可在编辑器切换编码。射频功能依赖厂商二进制库，目录名 `BLE` 不表示已实现 BLE 直连。
