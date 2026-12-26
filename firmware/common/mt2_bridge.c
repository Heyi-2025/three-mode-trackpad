/*
 * 阶段二 · 触摸状态 → 20B 帧 → mt2_app 桥接（纯 C）。
 * 行为对应阶段一 esp32s3_host_a1466/main/host_main.c 的 tx_tick_task：
 *   connected → mt2_build_frame(&tx, &st, MT2_BUTTON_DEBOUNCE_TICKS=2, frame)
 *   否则      → mt2_build_empty_frame(&tx, frame)
 *   每 10ms 发一帧（此处改为直接喂 mt2_app，不再经 UART）。
 */
#include "mt2_bridge.h"

#include <string.h>

void mt2_bridge_init(mt2_bridge_t *b)
{
    if (!b) return;
    memset(b, 0, sizeof(*b));
}

void mt2_bridge_update(mt2_bridge_t *b, const mt2_touch_state_t *st)
{
    if (!b) return;
    if (!st) {
        mt2_bridge_disconnect(b);
        return;
    }
    b->latest = *st;
    b->connected = true;
}

void mt2_bridge_disconnect(mt2_bridge_t *b)
{
    if (!b) return;
    b->connected = false;
    memset(&b->latest, 0, sizeof(b->latest));
}

bool mt2_bridge_tick(mt2_bridge_t *b, mt2_app_t *app, uint32_t now_ms,
                     uint8_t out_frame[MT2_FRAME_LEN])
{
    if (!b) return false;
    uint8_t frame[MT2_FRAME_LEN];
    if (b->connected) {
        mt2_build_frame(&b->tx, &b->latest, MT2_BRIDGE_DEBOUNCE_TICKS, frame);
    } else {
        mt2_build_empty_frame(&b->tx, frame);
    }
    b->frames++;
    if (out_frame) memcpy(out_frame, frame, MT2_FRAME_LEN);
    if (!app) return false;
    return mt2_app_feed_frame(app, frame, now_ms);
}
