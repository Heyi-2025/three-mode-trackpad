/* 2.4G 单主板、单接收器。固定长度，按字节编码，与编译器结构体布局无关。
 * 两端在主循环驱动，不在射频中断里改会话、写 Flash 或生成 USB 报告。 */
#pragma once
#include "mt2_frame.h"

enum { MT2_TX = 1, MT2_RX = 2, MT2_RF_LEN = 20 + MT2_FRAME_LEN,
       MT2_PAIR_HOLD_MS = 2000, MT2_PAIR_WINDOW_MS = 30000, MT2_LINK_MS = 80 };
typedef struct { uint8_t b[MT2_RF_LEN]; } mt2_packet_t;
typedef bool (*mt2_save_fn)(uint8_t role, const uint8_t self[6], const uint8_t peer[6]);

typedef struct {
    uint8_t role, self[6], peer[6], candidate[6], epoch, last_epoch;
    bool bound, linked, pairing, pressing, latched, pending, retried;
    bool cancel, input_active, store_error;
    uint32_t press_ms, pair_ms, next_pair, ticket, seq, last_ms, sent_ms;
    uint32_t accepted, repeats, acks, retries, timeouts;
    mt2_packet_t last_tx;
    mt2_save_fn save;
} mt2_radio_t;

/* peer 可为 NULL。返回 false 表示角色或出厂 ID 无效。 */
bool mt2_radio_init(mt2_radio_t *r, uint8_t role, const uint8_t self[6],
                    const uint8_t peer[6], mt2_save_fn save);
/* 每圈先 tick。cancel 仅在需要取消旧输入时置位，调用方再 take。 */
void mt2_radio_tick(mt2_radio_t *r, uint32_t now, bool key);
bool mt2_radio_take_cancel(mt2_radio_t *r);
/* 主板：每 10ms 提供新快照，NULL 表示输入源断开。其余时间 poll 处理配对和一次重发。 */
bool mt2_radio_frame(mt2_radio_t *r, uint32_t now, const uint8_t *frame, mt2_packet_t *out);
bool mt2_radio_poll(mt2_radio_t *r, uint32_t now, mt2_packet_t *out);
/* 两端：如有回复返回 true。仅收到新合法触摸帧才将 *frame 指向包内 20B。
 * 如另有 cancel 事件，先取消，再交付本帧。 */
bool mt2_radio_receive(mt2_radio_t *r, uint32_t now, const mt2_packet_t *in,
                       mt2_packet_t *reply, const uint8_t **frame);
