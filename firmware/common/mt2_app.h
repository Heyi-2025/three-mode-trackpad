/*
 * 阶段二 · 设备侧应用粘合层（纯 C，不依赖 WCH SDK / ESP-IDF）。
 *
 * 把已经移植并自测过的 mt2_frame / mt2_hid / mt2_emu 串成「一条可用的触控板设备」：
 *   - 20B 帧输入（USB Host 读 A1466 的结果 / 2.4G 收包 / Feature 0xE1 注入）→ 最近快照；
 *   - 每 ~10ms 的 mt2_app_tick()：快照 → mt2_emu_tick()；MT 未启用且空闲时按 20ms 补 GONE 心跳；
 *   - Apple 私有 Feature 握手（F00 / F01 / F02 / FDB / F99 / F21..F24 / 0xEE+0xEF 调试日志）
 *     与主机命令 Feature 0xE1（**只保留** mode 8 注入 20B 帧、9 自检、10 三指拖移开关、11 mouse8，
 *     阶段一 BOOT 演示手势 mode 3..6 不移植）；
 *   - USB 卸载/总线复位时 mt2_app_reset() 回到上电默认 Feature 态（阶段一审计修复，重新枚举可重新握手）。
 *
 * 逐条对应阶段一验收固件 `esp32s3_device_mt2/main/touch_probe_main.c`：
 *   tud_hid_get_report_cb / tud_hid_set_report_cb / handle_host_cmd / probe_task 的挂载与心跳部分，
 *   以及 s_feature_01 默认 {0x99,0x00,0x02,0x00}、s_feature_99 {0,0}、s_actuator_feat[4][16]。
 *
 * 平台层约定（见同目录 mt2_usb_ep0.c）：
 *   - Report ID 只在 EP0 适配层剥/前插一次；本模块的 report_id 为独立参数，data/buf 是「去掉 ID 的负载」。
 *   - GET：返回写入 buf 的负载长度（>=0）；-1 表示不支持（平台层 STALL）。
 *   - SET：已处理/忽略均返回 0（与阶段一 tinyusb void 回调等效）。
 * 本模块不分配内存、不开中断；日志写固定 512B 缓冲（Feature 0xEE 读回，测试与现场排查用）。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_frame.h"
#include "mt2_hid.h"
#include "mt2_emu.h"

#define MT2_APP_LOG_CAP 512

typedef struct {
    mt2_emu_t        emu;            /* 会话/抬手/轻点/三指拖移状态机（emit 回调在其中） */
    mt2_frame_parser_t parser;       /* 流式输入用（mt2_app_feed_bytes） */

    /* 最近一帧合法 20B 帧 */
    mt2_snapshot_t   snap;
    bool             snap_valid;
    uint32_t         snap_ms;

    /* Apple Feature 握手态（上电默认与阶段一一致） */
    uint8_t          feat01[4];      /* 默认 {0x99,0x00,0x02,0x00} */
    uint8_t          feat99[2];      /* 默认 {0x00,0x00} */
    uint8_t          actuator[4][16];/* if1 F21..F24 回显存储 */
    uint8_t          actuator_len[4];
    uint16_t         log_off;        /* 0xEF 设置的日志读偏移 */

    /* 诊断 / 调试日志 */
    char             log[MT2_APP_LOG_CAP + 1];
    uint16_t         log_len;
    uint32_t         rx_frames;      /* 累计合法帧（同时作为 mt2_emu_input_t.rx_count） */
    uint32_t         rx_bad;         /* 累计被拒绝的帧 */

    uint8_t          reboot_req;     /* E1 mode 1/2 记录，平台层可自行决定是否重启/进下载（可忽略） */
} mt2_app_t;

/* 初始化：清零全部状态，ts=10000，Feature 默认 {0x99,0,0x02,0}；emit 即「发一条 HID 中断 IN wire 报告」 */
void mt2_app_init(mt2_app_t *a, mt2_emu_emit_fn emit, void *ctx);

/*
 * USB 卸载 / 总线复位：回到冷启动等价状态（重新枚举后 macOS 会重新走 GET F00 → SET F01/F02 握手）。
 * 清 MT 启用态、会话、抬手、轻点、槽位、三指拖移状态（armed/active/累积；开关本身与阶段一卸载一致保留）、
 * 最近快照、Feature 01/99/actuator、日志读偏移；保留 ts 与累计日志（与阶段一 probe_task 的 unmount 清理一致）。
 */
void mt2_app_reset(mt2_app_t *a);

/*
 * 输入源异常断开、超时或切换时，在主循环中、旧输出仍可用时调用。
 * 立即提交必要的松键、STOP 和空触摸报告，丢弃旧快照和未拼完的半帧。
 * 保留 USB Feature（含 F02）、日志、累计计数与三指拖移开关。可重复调用，
 * 同一时刻可继续 mt2_app_tick()。调用方先停止转发旧输入；正常抬手应喂真实零指帧。
 */
void mt2_app_cancel_input(mt2_app_t *a, uint32_t now_ms);

/* 喂一帧 20B 帧（校验通过才更新快照与 rx_frames；否则 rx_bad++ 并返回 false） */
bool mt2_app_feed_frame(mt2_app_t *a, const uint8_t p[MT2_FRAME_LEN], uint32_t now_ms);

/* 喂任意长度字节流（2.4G / BLE / UART 等串行来源），内部 parser 负责 0xA1 同步与坏帧重同步；返回合法帧数 */
int mt2_app_feed_bytes(mt2_app_t *a, const uint8_t *buf, int len, uint32_t now_ms);

/*
 * 每 ~10ms 调一次：快照 → mt2_emu_tick；MT 未启用且不 busy 时调 mt2_emu_heartbeat（内部自带 20ms 节流）。
 * 返回 true 表示触摸会话或抬手序列进行中。
 */
bool mt2_app_tick(mt2_app_t *a, uint32_t now_ms);

/* GET_REPORT(FEATURE)：iface=0/1，report_id 独立传入，buf 为去 ID 负载；返回负载长度，-1=不支持 */
int mt2_app_feature_get(mt2_app_t *a, uint8_t iface, uint8_t report_id,
                        uint8_t *buf, int reqlen, uint32_t now_ms);

/* SET_REPORT(FEATURE)：data 为去 ID 负载；返回 0（处理或忽略） */
int mt2_app_feature_set(mt2_app_t *a, uint8_t iface, uint8_t report_id,
                        const uint8_t *data, int len, uint32_t now_ms);
