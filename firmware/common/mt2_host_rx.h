/*
 * 阶段二 · A1466 触控板报告拼包核心（纯 C，不依赖 WCH SDK）。
 *
 * 把 CH585M USB Host 中断 IN 收到的原始数据包（多包 64B 拼一份 486B/526B 报告）
 * 按阶段一验收固件 `esp32s3_host_a1466/main/host_main.c` 的规则收齐并解析：
 *   - 短包（n < wMaxPacketSize）或累计 ≥ 整包长度 → 一份报告结束；
 *   - 恰好为整包长度整数倍、没有短包时，由 2ms 空闲超时收尾（mt2_host_rx_idle）；
 *   - 0 长度包忽略（与阶段一 `if (n > 0)` 一致）；
 *   - 拼包溢出（>640B）丢弃并计 len_errs。
 * 解析/归一化/稳定槽位复用 mt2_core（mt2_process_report）。
 *
 * 自动识别（EVT 02 回板前不知道 A1466 触控板 PID 时）：kind 传 MT2_KIND_NONE，
 * 首份完整报告收齐后按长度判定 —— 486B = TYPE3、526B = TYPE4，之后固定。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_core.h"

#define MT2_HOST_BUF_MAX       640
#define MT2_HOST_IDLE_FLUSH_MS 2

typedef struct {
    mt2_kind_t       kind;            /* 当前报告格式；NONE = 自动按首份报告长度判定 */
    int              mps;             /* 端点 wMaxPacketSize（默认 64） */
    int              expected_total;  /* mt2_report_total(kind)；NONE 时为 0 */
    uint8_t          buf[MT2_HOST_BUF_MAX];
    int              len;             /* 已拼字节数 */
    uint32_t         last_rx_ms;
    bool             have_last_rx;
    bool             auto_kind;       /* init 时 kind=NONE → 首份报告长度判定；reset_stream 后重新判定 */
    mt2_tracker_t    tracker;         /* 跨报告稳定槽位 */

    /* 诊断计数 */
    uint32_t packets;
    uint32_t reports;        /* 成功解析的报告数 */
    uint32_t parse_errs;     /* 收齐但解析失败 */
    uint32_t len_errs;       /* 溢出/长度非法丢弃 */
    uint32_t idle_flushes;   /* 经 2ms 空闲收尾的次数 */
    int      last_len;       /* 最近一份收齐报告的字节数（诊断/协议标定用） */
} mt2_host_rx_t;

/* 初始化；mps<=0 按 64 处理 */
void mt2_host_rx_init(mt2_host_rx_t *h, mt2_kind_t kind, int mps);

/*
 * 复位流式拼包状态（端点清除/设备重连时调用）：清 buf/len 与 tracker 槽位跟踪；
 * 保留诊断计数与 kind/mps 配置（kind 若为自动识别，重新按下一份报告判定）。
 */
void mt2_host_rx_reset_stream(mt2_host_rx_t *h);

/* 运行中切换报告格式（PID 表判定用；重置 expected_total 与拼包状态） */
void mt2_host_rx_set_kind(mt2_host_rx_t *h, mt2_kind_t kind);

/*
 * 交一包中断 IN 数据（最多 mps 字节）；now_ms 为该包到达的毫秒时刻。
 * 返回： 1 = 本包收齐了一份报告且解析成功（out 已填充）
 *        -1 = 收齐但解析失败（parse_errs++）
 *         0 = 尚未收齐（或空包/已忽略）
 * out 允许为 NULL（只驱动状态机/诊断时）。
 * 解析成功后清除当前拼包缓冲；失败同样清除。
 */
int mt2_host_rx_packet(mt2_host_rx_t *h, const uint8_t *pkt, int n, uint32_t now_ms,
                       mt2_touch_state_t *out);

/*
 * 周期性调用（主循环/1ms 节拍）：若已有拼包且长度正好是合法报告边界、
 * 且距上一包 ≥ MT2_HOST_IDLE_FLUSH_MS，则按空闲收尾解析。
 * 返回值同 mt2_host_rx_packet（这次收尾时）。idle_flushes++ 仅在此时加。
 */
int mt2_host_rx_idle(mt2_host_rx_t *h, uint32_t now_ms, mt2_touch_state_t *out);

/* 当前缓冲长度是否已达到该格式的合法报告边界（诊断用） */
bool mt2_host_rx_at_boundary(const mt2_host_rx_t *h);
