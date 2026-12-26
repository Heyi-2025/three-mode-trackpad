/*
 * 阶段二 · 20B 板间/无线帧解析 + 字节流同步（纯 C，不依赖 WCH SDK / ESP-IDF）。
 *
 * 线上格式与阶段一已验收的 UART 帧完全一致：
 *   [0]  0xA1 魔数
 *   [1]  seq   0..255
 *   [2]  flags 仅 bit0：机械左键（1=按下）；高位必须为 0
 *   [3]  present bit0-4：槽位 0-4 有触点；高位必须为 0
 *   [4]  new     bit0-4：本帧新落指槽位，必须是 present 子集；高位必须为 0
 *   [5..19] 5 槽位 × 3B：b0=x&0xFF，b1=((x>>8)&0xF)|((y&0xF)<<4)，b2=(y>>4)&0xFF
 *            x/y ∈ 0..4095（x 向右、y 向下）；present=0 的槽位忽略
 *
 * 阶段一里这套解析写在 ESP32 板 2 的 `uart_input.c`（带 FreeRTOS 临界区）。
 * 这里剥离平台依赖，CH585M 主板（有线对照版直接调用）与
 * CH584F 接收器（2.4G 收包）共用同一份。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_core.h"

/* 一次解析结果：按槽位号升序排列的触点（id = 槽位号 0..4） */
typedef struct {
    uint8_t  nf;
    uint8_t  id[MT2_MAX_SLOTS];
    uint16_t x[MT2_MAX_SLOTS];
    uint16_t y[MT2_MAX_SLOTS];
    uint8_t  seq;
    uint8_t  button;
} mt2_snapshot_t;

/*
 * 校验并解析 20 字节帧；成功返回 true 并填充 out。
 * 拒绝：魔数不符 / flags、present、new 保留位非 0 / new 不是 present 子集。
 */
bool mt2_frame_parse(const uint8_t p[MT2_FRAME_LEN], mt2_snapshot_t *out);

/* 由 Host 侧触摸状态生成快照（便于测试与内部直连） */
void mt2_snapshot_from_state(const mt2_touch_state_t *st, uint8_t seq, uint8_t button,
                             mt2_snapshot_t *out);

/* 帧回调：解析出一帧合法帧时调用 */
typedef void (*mt2_frame_cb_t)(void *ctx, const mt2_snapshot_t *snap);

/*
 * 字节流解析器（对应阶段一 uart_input.c 的 frame_parser_t）：
 *   - 空闲时丢弃非 0xA1 字节，不计坏帧；
 *   - 攒满 20B 校验失败 → bad_count++，在已收 20B 内找下一个 0xA1 保留其后的字节继续拼帧（重同步）。
 */
typedef struct {
    uint8_t  buf[MT2_FRAME_LEN];
    int      len;
    uint32_t rx_count;    /* 有效帧数 */
    uint32_t bad_count;   /* 校验失败帧数 */
} mt2_frame_parser_t;

void mt2_parser_init(mt2_frame_parser_t *ps);

/* 喂入任意长度字节流；返回本次回调的合法帧数 */
int mt2_parser_feed(mt2_frame_parser_t *ps, const uint8_t *data, int len,
                    mt2_frame_cb_t cb, void *ctx);
