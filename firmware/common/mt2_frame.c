/*
 * 阶段二 · 20B 帧解析 + 字节流同步（纯 C）。
 * 行为对齐阶段一已验收的 `esp32s3_device_mt2/main/uart_input.c`（parse_20b_frame / parser_feed）。
 */
#include "mt2_frame.h"

#include <string.h>

bool mt2_frame_parse(const uint8_t p[MT2_FRAME_LEN], mt2_snapshot_t *out)
{
    if (p == NULL || out == NULL) return false;
    if (p[0] != MT2_FRAME_MAGIC) return false;
    if (p[2] & 0xFE) return false;        /* flags 仅 bit0 */
    if (p[3] & 0xE0) return false;        /* present 仅 5 槽 */
    if (p[4] & 0xE0) return false;        /* new 仅 5 槽 */
    if (p[4] & (uint8_t)~p[3]) return false; /* new 必须是 present 子集 */

    memset(out, 0, sizeof(*out));
    out->seq = p[1];
    out->button = (uint8_t)(p[2] & 0x01);
    uint8_t present = (uint8_t)(p[3] & 0x1F);
    for (int s = 0; s < MT2_MAX_SLOTS; s++) {
        if (!(present & (1u << s))) continue;
        const uint8_t *q = p + 5 + 3 * s;
        uint16_t x = (uint16_t)(q[0] | ((uint16_t)(q[1] & 0x0F) << 8));
        uint16_t y = (uint16_t)(((q[1] >> 4) & 0x0F) | ((uint16_t)q[2] << 4));
        int n = out->nf++;
        out->id[n] = (uint8_t)s;
        out->x[n] = x;
        out->y[n] = y;
    }
    return true;
}

void mt2_snapshot_from_state(const mt2_touch_state_t *st, uint8_t seq, uint8_t button,
                             mt2_snapshot_t *out)
{
    memset(out, 0, sizeof(*out));
    out->seq = seq;
    out->button = button ? 1 : 0;
    for (int s = 0; s < MT2_MAX_SLOTS; s++) {
        if (!(st->present & (1u << s))) continue;
        int n = out->nf++;
        out->id[n] = (uint8_t)s;
        out->x[n] = st->x[s];
        out->y[n] = st->y[s];
    }
}

void mt2_parser_init(mt2_frame_parser_t *ps)
{
    memset(ps, 0, sizeof(*ps));
}

int mt2_parser_feed(mt2_frame_parser_t *ps, const uint8_t *data, int len,
                    mt2_frame_cb_t cb, void *ctx)
{
    int delivered = 0;
    if (ps == NULL || data == NULL || len <= 0) return 0;
    for (int i = 0; i < len; i++) {
        uint8_t b = data[i];
        if (ps->len == 0) {
            if (b != MT2_FRAME_MAGIC) continue;   /* 空闲噪声丢弃，不计坏帧 */
            ps->buf[ps->len++] = b;
            continue;
        }
        ps->buf[ps->len++] = b;
        if (ps->len < MT2_FRAME_LEN) continue;

        mt2_snapshot_t tmp;
        if (mt2_frame_parse(ps->buf, &tmp)) {
            ps->rx_count++;
            ps->len = 0;
            delivered++;
            if (cb) cb(ctx, &tmp);
            continue;
        }
        ps->bad_count++;
        /* 重同步：在已收 20B 内找下一个 0xA1，保留其后的字节继续拼帧 */
        int k = 1;
        while (k < ps->len && ps->buf[k] != MT2_FRAME_MAGIC) k++;
        if (k < ps->len) {
            int keep = ps->len - k;
            memmove(ps->buf, ps->buf + k, (size_t)keep);
            ps->len = keep;
        } else {
            ps->len = 0;
        }
    }
    return delivered;
}
