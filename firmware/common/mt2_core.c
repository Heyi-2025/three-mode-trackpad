/*
 * 阶段二共享协议核心：移植自阶段一已验收的 `esp32s3_host_a1466/main/mt2_core.c`（2026-12-25 验收版）。
 * 纯 C，可在 Mac 上直接用 clang 自测（见 tests/run_host_tests.sh）；目标端运行在 CH585M 的 USBFS Host 路径。
 */
#include "mt2_core.h"

#include <string.h>
#include <math.h>

typedef struct {
    uint8_t header;      /* 头长（T3 38 / T4 46） */
    uint8_t fsize;       /* 单指块（T3 28 / T4 30） */
    uint8_t delta;       /* 头到首指块的额外偏移（T3 0 / T4 2） */
    uint8_t button_off;  /* 机械按键所在字节（T3 23 / T4 31） */
    int16_t x0, x1;      /* bcm5974_config_table 的 x 逻辑范围 */
    int16_t y0, y1;      /* y 逻辑范围 */
    int total;           /* 整包长度 */
} mt2_fmt_t;

static const mt2_fmt_t k_fmt[3] = {
    [MT2_KIND_NONE]  = {0},
    [MT2_KIND_TYPE3] = {
        .header = 38, .fsize = 28, .delta = 0, .button_off = 23,
        .x0 = -4620, .x1 = 5140, .y0 = -150, .y1 = 6600, .total = 486,
    },
    [MT2_KIND_TYPE4] = {
        .header = 46, .fsize = 30, .delta = 2, .button_off = 31,
        .x0 = -4828, .x1 = 5345, .y0 = -203, .y1 = 6803, .total = 526,
    },
};

mt2_kind_t mt2_kind_from_pid(uint16_t pid)
{
    switch (pid) {
    case 0x0290: case 0x0291: case 0x0292:
        return MT2_KIND_TYPE3;
    case 0x0272: case 0x0273: case 0x0274:
        return MT2_KIND_TYPE4;
    default:
        return MT2_KIND_NONE;
    }
}

int mt2_report_total(mt2_kind_t kind)
{
    if (kind != MT2_KIND_TYPE3 && kind != MT2_KIND_TYPE4) return 0;
    return k_fmt[kind].total;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint16_t clamp4095_round(double v)
{
    long r;
    if (v <= 0.0) return 0;
    if (v >= 4095.0) return 4095;
    r = lround(v);
    if (r < 0) r = 0;
    if (r > 4095) r = 4095;
    return (uint16_t)r;
}

/* 与 mt2_proto.py norm_coord 同口径：
 * nx = (raw_x - x0) * 4095 / (x1 - x0)
 * y_logical = y0 + y1 - raw_y; ny = (y_logical - y0) * 4095 / (y1 - y0) */
static void norm_xy(const mt2_fmt_t *f, int16_t raw_x, int16_t raw_y,
                    int16_t *nx, int16_t *ny)
{
    double x = ((double)((int)raw_x - (int)f->x0) * 4095.0) / (double)((int)f->x1 - (int)f->x0);
    int y_logical = (int)f->y0 + (int)f->y1 - (int)raw_y;
    double y = ((double)(y_logical - (int)f->y0) * 4095.0) / (double)((int)f->y1 - (int)f->y0);
    *nx = (int16_t)clamp4095_round(x);
    *ny = (int16_t)clamp4095_round(y);
}

int mt2_parse_report(mt2_kind_t kind, const uint8_t *data, int len,
                     int16_t out_x[MT2_MAX_FINGERS], int16_t out_y[MT2_MAX_FINGERS],
                     uint8_t *out_button)
{
    if (data == NULL || out_x == NULL || out_y == NULL || out_button == NULL) return -1;
    if (kind != MT2_KIND_TYPE3 && kind != MT2_KIND_TYPE4) return -2;
    const mt2_fmt_t *f = &k_fmt[kind];
    if (len < f->header || ((len - f->header) % f->fsize) != 0) return -3;
    int raw_n = (len - f->header) / f->fsize;
    if (raw_n > MT2_MAX_FINGERS) return -4;

    *out_button = data[f->button_off] != 0 ? 1 : 0;
    int count = 0;
    for (int i = 0; i < raw_n; i++) {
        int off = (int)f->header + (int)f->delta + i * (int)f->fsize;
        /* 只读取到 touch_major(+16/+17) 为止，避免 TYPE4 第 16 指块尾部越界 */
        if (off + 18 > len) break;
        uint16_t touch_major = le16(data + off + 16);
        if (touch_major == 0) continue;          /* 对应 bcm5974: raw2int(touch_major)==0 跳过 */
        int16_t raw_x = (int16_t)le16(data + off + 2);
        int16_t raw_y = (int16_t)le16(data + off + 4);
        norm_xy(f, raw_x, raw_y, &out_x[count], &out_y[count]);
        count++;
    }
    return count;
}

/* 槽位匹配半径（归一化 0..4095 空间，约 15% 面板宽），用于手指抬起/新增时保持槽位号稳定 */
#define SLOT_MATCH_R2 (600L * 600L)

int mt2_process_report(mt2_tracker_t *tr, mt2_kind_t kind,
                       const uint8_t *data, int len, mt2_touch_state_t *out)
{
    if (tr == NULL || out == NULL) return -1;
    int16_t fx[MT2_MAX_FINGERS], fy[MT2_MAX_FINGERS];
    uint8_t button = 0;
    int n = mt2_parse_report(kind, data, len, fx, fy, &button);
    if (n < 0) return n;

    memset(out, 0, sizeof(*out));
    out->button = button;
    out->fingers = (uint8_t)n;

    int use = n > MT2_MAX_SLOTS ? MT2_MAX_SLOTS : n;
    uint8_t prev_used = tr->slot_used;
    uint8_t new_used = 0;

    for (int i = 0; i < use; i++) {
        int best = -1;
        long best_d = SLOT_MATCH_R2 + 1;
        for (int s = 0; s < MT2_MAX_SLOTS; s++) {
            if (!(prev_used & (1u << s)) || (new_used & (1u << s))) continue;
            long dx = (long)fx[i] - (long)tr->slot_x[s];
            long dy = (long)fy[i] - (long)tr->slot_y[s];
            long d = dx * dx + dy * dy;
            if (d < best_d) { best_d = d; best = s; }
        }
        if (best < 0) {
            /* 新落指：取最低空闲槽位 */
            for (int s = 0; s < MT2_MAX_SLOTS; s++) {
                if (!(new_used & (1u << s))) { best = s; break; }
            }
        }
        if (best < 0) break;
        new_used |= (uint8_t)(1u << best);
        tr->slot_x[best] = (uint16_t)fx[i];
        tr->slot_y[best] = (uint16_t)fy[i];
        out->x[best] = (uint16_t)fx[i];
        out->y[best] = (uint16_t)fy[i];
    }
    tr->slot_used = new_used;
    out->present = new_used;
    return 0;
}

void mt2_pack_frame(uint8_t seq, uint8_t button, uint8_t present, uint8_t new_bits,
                    const uint16_t *x, const uint16_t *y, uint8_t out[MT2_FRAME_LEN])
{
    present &= 0x1F;
    new_bits &= present;
    memset(out, 0, MT2_FRAME_LEN);
    out[0] = MT2_FRAME_MAGIC;
    out[1] = seq;
    out[2] = button ? 1 : 0;
    out[3] = present;
    out[4] = new_bits;
    for (int s = 0; s < MT2_MAX_SLOTS; s++) {
        if (!(present & (1u << s))) continue;
        uint16_t sx = x ? x[s] : 0;
        uint16_t sy = y ? y[s] : 0;
        if (sx > 4095) sx = 4095;
        if (sy > 4095) sy = 4095;
        uint8_t o = (uint8_t)(5 + s * 3);
        out[o]     = (uint8_t)(sx & 0xFF);
        out[o + 1] = (uint8_t)(((sx >> 8) & 0x0F) | ((sy & 0x0F) << 4));
        out[o + 2] = (uint8_t)((sy >> 4) & 0xFF);
    }
}

void mt2_build_frame(mt2_tx_state_t *tx, const mt2_touch_state_t *st,
                     int debounce_ticks, uint8_t out[MT2_FRAME_LEN])
{
    if (debounce_ticks < 1) debounce_ticks = 1;
    if (st->button == tx->button_stable) {
        tx->button_cnt = 0;
    } else if ((int)(++tx->button_cnt) >= debounce_ticks) {
        tx->button_stable = st->button;
        tx->button_cnt = 0;
    }
    uint8_t present = st->present & 0x1F;
    uint8_t new_bits = (uint8_t)(present & (uint8_t)~tx->last_present);
    mt2_pack_frame(tx->seq, tx->button_stable, present, new_bits, st->x, st->y, out);
    tx->seq++;
    tx->last_present = present;
}

void mt2_build_empty_frame(mt2_tx_state_t *tx, uint8_t out[MT2_FRAME_LEN])
{
    mt2_pack_frame(tx->seq, 0, 0, 0, NULL, NULL, out);
    tx->seq++;
    tx->last_present = 0;
    tx->button_stable = 0;
    tx->button_cnt = 0;
}
