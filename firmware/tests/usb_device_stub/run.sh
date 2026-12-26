#!/bin/sh
# 主机模拟端口中断。只使用 clang 和项目自带的 SDK 头文件。
set -eu
fw=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
out=$(mktemp -d "${TMPDIR:-/tmp}/mt2-usb.XXXXXXXX")
trap 'rm -f "$out/ports"; rmdir "$out"' EXIT
cd "$fw"
for board in receiver_ch584f mainboard_ch585m; do
    case "$board" in
        receiver_ch584f) mode=-DTEST_FS ;;
        mainboard_ch585m) mode=-DTEST_HS ;;
    esac
    "${CC:-clang}" -std=c11 -Wall -Wextra -Werror -Wno-pointer-to-int-cast -O2 "$mode" \
        -Itests/usb_device_stub -I"$board/APP" -Icommon -Isdk/StdPeriphDriver/inc \
        tests/test_usb_device_ports.c common/mt2_usb_ep0.c common/mt2_app.c common/mt2_emu.c \
        common/mt2_hid.c common/mt2_frame.c common/mt2_core.c -lm -o "$out/ports"
    "$out/ports"
done
