/*
 * 阶段二 · A1466 触控板报告拼包核心（纯 C）。实现见头文件说明。
 * 拼包/收尾规则逐条对应阶段一已验收 `esp32s3_host_a1466/main/host_main.c`
 * （handle_xfer_done 的 n > 0 / 溢出丢弃 / 短包边界 / ≥整包长度，以及主循环 2ms 空闲收尾）。
 */
#include "mt2_host_rx.h"

#include <string.h>

static void clear_tracker(mt2_host_rx_t *h)
{
    memset(&h->tracker, 0, sizeof(h->tracker));
}

void mt2_host_rx_init(mt2_host_rx_t *h, mt2_kind_t kind, int mps)
{
    if (!h) return;
    memset(h, 0, sizeof(*h));
    h->mps = (mps > 0) ? mps : 64;
    h->kind = kind;
    h->auto_kind = (kind == MT2_KIND_NONE);
    h->expected_total = mt2_report_total(kind);
}

void mt2_host_rx_reset_stream(mt2_host_rx_t *h)
{
    if (!h) return;
    h->len = 0;
    h->have_last_rx = false;
    clear_tracker(h);
    if (h->auto_kind) {
        h->kind = MT2_KIND_NONE;
        h->expected_total = 0;
    }
}

void mt2_host_rx_set_kind(mt2_host_rx_t *h, mt2_kind_t kind)
{
    if (!h) return;
    h->kind = kind;
    h->auto_kind = (kind == MT2_KIND_NONE);
    h->expected_total = mt2_report_total(kind);
    h->len = 0;
    h->have_last_rx = false;
    clear_tracker(h);
}

bool mt2_host_rx_at_boundary(const mt2_host_rx_t *h)
{
    if (!h || h->len <= 0) return false;
    int hdr, fs;
    if (h->kind == MT2_KIND_TYPE3) { hdr = 38; fs = 28; }
    else if (h->kind == MT2_KIND_TYPE4) { hdr = 46; fs = 30; }
    else return (h->len == 486 || h->len == 526);   /* 自动识别：只认整包长度 */
    return h->len >= hdr && ((h->len - hdr) % fs) == 0;
}

/* 当前缓冲作为一份完整报告解析并清空；返回 1 成功 / -1 解析失败 */
static int complete_host_report(mt2_host_rx_t *h, mt2_touch_state_t *out)
{
    int n = h->len;
    h->last_len = n;

    if (h->kind == MT2_KIND_NONE) {
        /* 自动识别：486B = TYPE3，526B = TYPE4（EVT 02 回板前不确定 A1466 PID 时用） */
        if (n == 486) h->kind = MT2_KIND_TYPE3;
        else if (n == 526) h->kind = MT2_KIND_TYPE4;
        h->expected_total = mt2_report_total(h->kind);
    }

    mt2_touch_state_t tmp;
    mt2_touch_state_t *dst = out ? out : &tmp;
    int r = mt2_process_report(&h->tracker, h->kind, h->buf, n, dst);
    h->len = 0;
    h->have_last_rx = false;
    if (r < 0) {
        h->parse_errs++;
        return -1;
    }
    h->reports++;
    return 1;
}

int mt2_host_rx_packet(mt2_host_rx_t *h, const uint8_t *pkt, int n, uint32_t now_ms,
                       mt2_touch_state_t *out)
{
    if (!h) return 0;
    if (n <= 0 || pkt == NULL) return 0;   /* 0 长度包忽略（与阶段一 if (n > 0) 一致） */
    h->packets++;

    if (h->len + n > MT2_HOST_BUF_MAX) {
        h->len = 0;
        h->len_errs++;
        return 0;
    }
    memcpy(h->buf + h->len, pkt, (size_t)n);
    h->len += n;
    h->last_rx_ms = now_ms;
    h->have_last_rx = true;

    if (n < h->mps || (h->expected_total > 0 && h->len >= h->expected_total)) {
        return complete_host_report(h, out);
    }
    return 0;
}

int mt2_host_rx_idle(mt2_host_rx_t *h, uint32_t now_ms, mt2_touch_state_t *out)
{
    if (!h || h->len == 0 || !h->have_last_rx) return 0;
    if (!mt2_host_rx_at_boundary(h)) return 0;
    if ((uint32_t)(now_ms - h->last_rx_ms) < MT2_HOST_IDLE_FLUSH_MS) return 0;
    h->idle_flushes++;
    return complete_host_report(h, out);
}
