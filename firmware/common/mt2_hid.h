/*
 * 阶段二 · Magic Trackpad USB 身份 / 描述符 / 报告组包（纯 C，数据可移植）。
 *
 * 全部取自阶段一已真机验收的 `esp32s3_device_mt2/main/touch_probe_main.c`
 * （2026-12-25：macOS 识别为 05AC:0265 Magic Trackpad、bcdDevice 0871，AppleMultitouchDevice 接管，
 *  单指/双指/三指/四指手势、轻点、右键均可用）。阶段二 CH585M 主板（USB Device / BLE HID）
 * 与 CH584F 接收器（USB Device）共用这里的数据与组包函数，不再各写一份。
 *
 * 注意：报告描述符里每个 report 的首字节是 Report ID（0x02 = 触摸/鼠标 8B，0x3F/0x44 = 厂商集合）。
 * `mt2_hid_build_*` 产出的 wire 已经含首字节 Report ID，可直接作为 HID 中断 IN 负载发送。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#define MT2_USB_VID       0x05AC
#define MT2_USB_PID       0x0265
#define MT2_USB_BCDDEVICE 0x0871

#define MT2_REPORT_DESC_LEN           110
#define MT2_ACTUATOR_REPORT_DESC_LEN  36
#define MT2_CONFIG_DESC_LEN           66
#define MT2_FEATURE_DB_LEN            75
#define MT2_GONE_LEN                  30

/* 设备描述符 18B */
extern const uint8_t mt2_device_desc[18];
/* 配置描述符 66B：2 接口 3 端点（if0 HID 触摸 0x81；if1 OUT 0x02 + IN 0x82） */
extern const uint8_t mt2_config_desc[MT2_CONFIG_DESC_LEN];
/* if0 报告描述符 110B（Mouse collection + Digitizer + Vendor Multitouch） */
extern const uint8_t mt2_report_desc_if0[MT2_REPORT_DESC_LEN];
/* if1 报告描述符 36B（Actuator） */
extern const uint8_t mt2_report_desc_if1[MT2_ACTUATOR_REPORT_DESC_LEN];
/* Feature 0xDB（if1 复合设备属性）75B 数据 */
extern const uint8_t mt2_feature_db_if1[MT2_FEATURE_DB_LEN];
/* 空闲心跳模板 30B（含 Report ID 0x02），时间戳字节写入 [9][10] */
extern const uint8_t mt2_tpl_gone[MT2_GONE_LEN];

/* 字符串描述符内容（不含 0 索引的语言 ID 0x0409） */
extern const char *const mt2_str_manufacturer;  /* "Apple Inc." (字符串索引 1) */
extern const char *const mt2_str_product;       /* "Magic Trackpad" (索引 2 / 4) */
extern const char *const mt2_str_serial;        /* 索引 3：阶段一为 "ESP32S3MT2PROBE"；阶段二改为 CH585M EVT02 标识（未实机验证） */
extern const char *const mt2_str_actuator;      /* "Magic Trackpad Actuator" (索引 5) */

/*
 * 把 ASCII 字符串转成 USB 字符串描述符（UTF-16LE）：out[0]=2+2*n, out[1]=0x03。
 * 返回写入字节数；cap 不足时返回 0（不写越界）。
 */
int mt2_hid_string_desc(const char *ascii, uint8_t *out, int cap);

/* 触点状态（MT2 9B 编码）：state = 3 开始(START) / 4 持续(ACTIVE) / 7 抬起(STOP) */
#define MT2_GF_START  3
#define MT2_GF_ACTIVE 4
#define MT2_GF_STOP   7

typedef struct {
    int16_t x, y;       /* 触控板坐标：x 向右 +1600，y 向上 +1600（0..4095 归一化经 mt2_emu 映射） */
    uint8_t type, state, id;
} mt2_gfinger_t;

/*
 * 触摸报告 wire：12B 头 + 9B×n，返回总长（n=0 时仅 12B 空头）。
 * 头：02 button 00 00 00 00 00 touching(31) 31 ts_lo ts_hi 88
 * 触点 9B：u32 LE = X[0:13] | Y[13:26] | type[26:29] | state[29:32]；后 5B = 66 58 17 25 (id|0x80)
 * out 容量至少 12+9*5 = 57B。
 */
int mt2_hid_build_touch(const mt2_gfinger_t *f, int n, uint8_t button, uint16_t ts,
                        uint8_t out[64]);

/* 8B Mouse collection 报告（Report ID 0x02）：buttons bit0 左键 / bit1 右键，dx/dy 钳制 ±127 */
void mt2_hid_build_mouse8(uint8_t buttons, int dx, int dy, uint8_t out[8]);

/* 30B 空闲心跳 GONE 帧，时间戳写入 [9][10] */
void mt2_hid_build_gone(uint16_t ts, uint8_t out[MT2_GONE_LEN]);
