#!/bin/sh
# 阶段二共享协议/状态机/应用粘合/USB EP0 离线自测（用 clang 和项目内头文件，不依赖 WCH 交叉编译器）。
# 用法：在 firmware/ 目录执行  tests/run_host_tests.sh
set -eu

CDPATH= cd -- "$(dirname -- "$0")/.."
DIR=tests
COMMON="$DIR/../common"
OUT=$(mktemp -d "${TMPDIR:-/tmp}/mt2-p2.XXXXXXXX")
trap 'rm -rf "$OUT"' EXIT
FW="$DIR/.."

CC="${CC:-clang}"
CFLAGS="-std=c11 -Wall -Wextra -Werror -O2 -I$COMMON"
BASE="$COMMON/mt2_core.c $COMMON/mt2_frame.c $COMMON/mt2_hid.c $COMMON/mt2_emu.c"

echo "== 1/11 mt2_core_test (阶段一移植 64 项) =="
"$CC" $CFLAGS "$COMMON/mt2_core.c" "$DIR/test_mt2_core.c" -o "$OUT/mt2_core_test" -lm
"$OUT/mt2_core_test"

echo "== 2/11 mt2_common_test (frame/hid/emu) =="
"$CC" $CFLAGS $BASE "$DIR/test_mt2_common.c" -o "$OUT/mt2_common_test" -lm
"$OUT/mt2_common_test"

echo "== 3/11 mt2_app_test (Feature 握手 / E1 命令 / 输入调度) =="
"$CC" $CFLAGS $BASE "$COMMON/mt2_app.c" "$DIR/test_mt2_app.c" -o "$OUT/mt2_app_test" -lm
"$OUT/mt2_app_test"

echo "== 4/11 mt2_ep0_test (USB EP0 标准/HID/Apple Feature 请求) =="
"$CC" $CFLAGS $BASE "$COMMON/mt2_app.c" "$COMMON/mt2_usb_ep0.c" "$DIR/test_mt2_usb_ep0.c" \
    -o "$OUT/mt2_ep0_test" -lm
"$OUT/mt2_ep0_test"

echo "== 5/11 mt2_hostrx_test (A1466 报告拼包/空闲收尾/自动识别) =="
"$CC" $CFLAGS "$COMMON/mt2_core.c" "$COMMON/mt2_host_rx.c" "$DIR/test_mt2_host_rx.c" \
    -o "$OUT/mt2_hostrx_test" -lm
"$OUT/mt2_hostrx_test"

echo "== 6/11 mt2_bridge_test (状态→20B 帧→app→emu 链路) =="
"$CC" $CFLAGS $BASE "$COMMON/mt2_app.c" "$COMMON/mt2_bridge.c" "$DIR/test_mt2_bridge.c" \
    -o "$OUT/mt2_bridge_test" -lm
"$OUT/mt2_bridge_test"

echo "== 7/11 USBFS Host 枚举与异常恢复 =="
"$CC" $CFLAGS -I"$DIR/host_stub" -I"$FW/mainboard_ch585m/APP" \
    "$DIR/test_usbfs_host_port.c" "$FW/mainboard_ch585m/APP/usbfs_host_port.c" \
    "$COMMON"/mt2_*.c -lm -o "$OUT/host"
"$OUT/host"

echo "== 8/11 USBFS 和 USBHS 设备中断 =="
sh "$DIR/usb_device_stub/run.sh"

echo "== 9/11 2.4G 协议与异常链路 =="
"$CC" $CFLAGS "$DIR/test_mt2_radio.c" "$COMMON"/mt2_*.c -lm -o "$OUT/radio"
"$OUT/radio"

echo "== 10/11 DataFlash 绑定、回读和掉电保护 =="
"$CC" $CFLAGS -I"$DIR/store_stub" -I"$FW/radio" "$FW/radio/rf_store.c" \
    "$DIR/test_rf_store.c" -o "$OUT/store"
"$OUT/store"

echo "== 11/11 双板射频 DMA 模拟 → 触摸与 USB 报告 =="
RF_FLAGS="-I$DIR/rf_stub -I$FW/sdk/BLE/LIB -I$FW/radio -I$FW/receiver_ch584f/APP"
"$CC" $CFLAGS $RF_FLAGS -DTX_NODE -c "$DIR/rf_stub/node.c" -o "$OUT/tx.o"
"$CC" $CFLAGS $RF_FLAGS "$DIR/rf_stub/node.c" "$OUT/tx.o" "$DIR/test_rf_pipeline.c" \
    "$FW/receiver_ch584f/APP/rf_link_port.c" "$COMMON"/mt2_*.c -lm -o "$OUT/pipeline"
"$OUT/pipeline"
