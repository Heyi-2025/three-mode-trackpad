/*
 * 阶段二 · 触摸状态 → 20B 板间帧 → 设备应用 的桥接核心（纯 C）。
 *
 * CH585M 主板 USB 模式内部直连、CH584F 接收器经 2.4G 发送前的组帧都走这里：
 * 输入是 mt2_core 解析 A1466 得到的 mt2_touch_state_t（或接收器侧等价的 20B 帧），
 * 每 10ms 调 mt2_bridge_tick() 生成一帧并喂给 mt2_app（不清空/不断流，无触摸或未连接时发空帧，
 * 与阶段一 Host 端 tx_tick_task 的「无设备也发空帧，保持 seq 连续」完全一致）。
 * 按键去抖沿用阶段一 Host：连续 2 个 10ms tick（MT2_BRIDGE_DEBOUNCE_TICKS）。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_core.h"
#include "mt2_app.h"

#define MT2_BRIDGE_DEBOUNCE_TICKS 2

typedef struct {
    mt2_tx_state_t    tx;            /* seq / last_present / 按键去抖 */
    mt2_touch_state_t latest;        /* 最近一次 Host 解析结果（connected=0 时忽略） */
    bool              connected;     /* A1466 已接入并持续出报告 */
    uint32_t          frames;        /* 已生成 20B 帧总数 */
} mt2_bridge_t;

void mt2_bridge_init(mt2_bridge_t *b);

/* Host 解析出一份新报告时调用（connected=1，latest 更新） */
void mt2_bridge_update(mt2_bridge_t *b, const mt2_touch_state_t *st);

/* A1466 拔出/枚举失败/端点错误停止流时调用（connected=0；随后 tick 发空帧） */
void mt2_bridge_disconnect(mt2_bridge_t *b);

/*
 * 每 10ms 调一次：
 *   connected → mt2_build_frame(去抖 2 tick)；否则 mt2_build_empty_frame；
 *   随后 mt2_app_feed_frame(app, 帧, now_ms)。
 * 返回本次喂入是否被 mt2_app 接受（正常恒 true）；out_frame 可传 NULL。
 */
bool mt2_bridge_tick(mt2_bridge_t *b, mt2_app_t *app, uint32_t now_ms,
                     uint8_t out_frame[MT2_FRAME_LEN]);
