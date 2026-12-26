# EVT 02 固件开发

**A1466 → CH585M 主板 → 2.4G → CH584F 接收器 → USB → Mac** · [项目首页](../README.md) · [SDK 来源与许可](sdk/README.md)

当前实现使用固定信道，供可信环境下的首板联调。主板 USB 有线对照版需要单独编译。滑动开关、BLE 直连和休眠逻辑尚未实现。

## 1. 编译与测试

在仓库根目录执行 `cd firmware`。主机测试需要 make、clang 和 POSIX shell，无需接板。工具链默认在 `~/Applications/wch-toolchain`，可通过 `WCH_TC` 改根目录，或通过 `GCC_DIR` 直接指定 GCC12 的 bin 目录。

```sh
make test        # clang 离线回归
make             # 默认两份无线固件
make mainboard   # 只编主板
make receiver    # 只编接收器
make usb         # 可选，单独构建 CH585M 有线对照版
```

使用 WCH RISC-V GCC12 构建，离线测试使用 clang。SDK 随项目提供。下表为 `make` 在本目录生成的文件。构建目标芯片时使用 MounRiver 的 RISC-V Embedded GCC12，工具前缀为 `riscv-wch-elf-`。

| 构建目标 | HEX 路径 | 硬件接口 |
|---|---|---|
| 主板无线版 | `build/mainboard_ch585m/mt2_mainboard.hex` | USBFS Host 读 A1466，PB11/PB10 |
| 接收器 | `build/receiver_ch584f/mt2_receiver.hex` | USBFS Device 接 Mac，PB11/PB10 |
| 可选主板有线版 | `build/mainboard_ch585m_usb/mt2_mainboard_usb.hex` | USBFS Host 读 A1466，USBHS 控制器以全速接 Mac，PB13/PB12 |

每个目标还生成 BIN、ELF 和 MAP。HEX 与 BIN 是同一程序的两种格式。`make usb` 是独立有线对照版，刷入后主板停止无线。构建命令不会自动烧录。

[首刷文件](../04_烧录文件/)为 EVT02-RF1，包含链接的 WCH 库，适用于标注的沁恒目标芯片。重新构建只写入 `build/`，不会覆盖首刷文件。下载前请看[上电与配对步骤](../05_上板资料/01_首刷与配对.md)。

## 2. 源码目录

| 目录 | 从哪里开始读 |
|---|---|
| [mainboard_ch585m/APP/](mainboard_ch585m/APP/) | `board_app.c` 调度 USBFS Host、10 ms 快照、无线发包。USB 对照版改走 USBHS 控制器的全速设备模式 |
| [receiver_ch584f/APP/](receiver_ch584f/APP/) | `main.c` 和 `rf_link_port.c` 接收新帧，调用 `mt2_app_feed_frame`，由 USBFS 的 EP1 IN 上报 |
| [common/](common/) | `mt2_core`、`mt2_host_rx`、`mt2_bridge` 负责输入。`mt2_radio` 负责配对和无线包。`mt2_frame`、`mt2_app`、`mt2_emu`、`mt2_hid`、`mt2_usb_ep0` 负责快照、手势、描述符和控制请求 |
| [radio/](radio/) | `rf_wch.c` 负责 WCH RF Basic、DMA 和中断。`rf_store.c` 负责 DataFlash |
| [sdk/](sdk/) | 项目内 WCH SDK 子集。BLE 目录提供 RF Basic 所需库及调度，未开启蓝牙广播 |
| [tests/](tests/) | 主机协议测试、模拟 USB 寄存器、Flash、两份无线驱动的 DMA 和中断。入口为 `run_host_tests.sh` |

## 3. 无线链路

- 主板保留原有 `A1 / seq / flags / present / new / 5×3 字节坐标` 共 20 字节。无线负载固定 40 字节，头部依次为版本 0xD1、类型、两端各 6 字节 ID、4 字节小端序号、输入代次、保留字节。WCH DMA 再加两字节头和长度，物理层提供 CRC。
- 使用 2M PHY，SDK 频点参数 16，接入地址 `0xA63D79C5`，CRC 初值 `0xB17C35`。配对流程为 DISCOVER → OFFER → CONFIRM → BOUND。配对阶段每 80 ms 重试，确认重复包不重复擦写。
- 默认 10 ms 发一次快照，主板收应答约 2.1 ms，未确认时在第 4～5 ms 最多重发一次。接收器只递交新的合法快照，重复帧只回 ACK。失联 80 ms 或收到 NO_INPUT 时取消旧输入，保留 Mac 已设置的 F02。正常零指帧仍走原本的轻点和抬手判定。
- 绑定存于 DataFlash 相对偏移 `0x5000` 和 `0x6000`，各占 4 KiB，按版本、角色、双方 ID、世代、CRC32 和提交标记读回。请避免将参数写入这两个块。擦写失败后需要断电重试。
- **适用范围**为可信环境首板联调。设备 ID 和 CRC 用于过滤其他设备和检测传输错误。无线包未加密，缺少消息认证和安全防重放，固定信道也未做跳频抗干扰。

## 4. USB 行为与调试接口

沿用有线原型的 `05AC:0265 / bcdDevice 0871`、2 接口 3 端点、110/36 字节报告描述符和 Apple Feature 握手。输入沿用五槽坐标、两拍机械键去抖、轻点 10～280 ms、摆幅 28、保持 45 ms 以及三指拖移参数。E1 调试命令保留模式 8、9、10、11。快速机械按键可能与轻点重叠的既有边界仍需实测。


**只连接可信的 USB 主机。** 首刷程序保留了 HID Feature 调试接口。能访问该接口的程序可以使用 E1 注入触摸或鼠标输入、触发自检和切换三指拖移，也可以通过 EE/EF 读取调试日志。固件没有为这些操作设置额外授权。

## 5. 复核范围

[主机回归脚本](tests/run_host_tests.sh)覆盖 11 组测试，包括报文解析、触摸状态机、USB 控制传输、寄存器模拟、配对和 Flash 断电恢复。最后一组在同一个主机进程模拟两端 DMA 与中断。实际射频距离、USB 兼容性、功耗和电源切换仍需上板测量。
