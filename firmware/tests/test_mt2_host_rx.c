/*
 * 阶段二 A1466 报告拼包核心离线自测（Mac 系统 clang，不依赖 WCH SDK）：
 *   common/mt2_host_rx.c   多包拼 486B/526B 报告、短包边界、2ms 空闲收尾、自动格式识别、错误计数
 * 期望状态由 mt2_core 的 mt2_process_report 直接解析同一份报告得出（不手算坐标）。
 * 运行：tests/run_host_tests.sh（第 5 个用例）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "mt2_host_rx.h"

static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------- 合成 bcm5974 报告（按 mt2_core 的格式表） ---------------- */

static void put16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFF);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFF);
}

typedef struct {
    int16_t rx, ry;
    bool    present;   /* false → touch_major = 0（被解析器跳过） */
} syn_finger_t;

/*
 * 生成一份完整报告：
 * TYPE3 = 486B（头 38，块 28，块内 +2 raw_x / +4 raw_y / +16 touch_major，按键 @23）
 * TYPE4 = 526B（头 46，块 30，前多 2B delta，按键 @31）
 */
static int build_report(uint8_t *rep, mt2_kind_t kind, const syn_finger_t *f, int nf, uint8_t button)
{
    int total, hdr, delta, fs, btn_off;
    if (kind == MT2_KIND_TYPE3) { total = 486; hdr = 38; delta = 0; fs = 28; btn_off = 23; }
    else                        { total = 526; hdr = 46; delta = 2; fs = 30; btn_off = 31; }
    memset(rep, 0, (size_t)total);
    rep[btn_off] = button;
    for (int i = 0; i < nf && i < 16; i++) {
        int off = hdr + delta + i * fs;
        put16(rep + off + 2, f[i].rx);
        put16(rep + off + 4, f[i].ry);
        put16(rep + off + 16, f[i].present ? 120 : 0);
    }
    return total;
}

/* 按 64B 包喂完整报告，返回最后一次 packet() 的返回值 */
static int feed_all(mt2_host_rx_t *h, const uint8_t *rep, int total, int mps, uint32_t t0,
                    mt2_touch_state_t *out, int *packets_fed)
{
    int off = 0, ret = 0, cnt = 0;
    while (off < total) {
        int n = total - off;
        if (n > mps) n = mps;
        ret = mt2_host_rx_packet(h, rep + off, n, (uint32_t)(t0 + cnt), out);
        off += n;
        cnt++;
    }
    if (packets_fed) *packets_fed = cnt;
    return ret;
}

/* ===================================================================== */
/* 1. TYPE3：64B 分片拼 486B、短包收尾、状态与直解一致                        */
/* ===================================================================== */

static void test_host_type3_stream(void)
{
    mt2_host_rx_t h;
    uint8_t rep[600];
    syn_finger_t f[2] = { { 260, 3300, true }, { 360, 3300, true } };
    int total = build_report(rep, MT2_KIND_TYPE3, f, 2, 0);
    CHECK(total == 486, "TYPE3 report 486B");

    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    CHECK(h.kind == MT2_KIND_TYPE3 && h.mps == 64 && !h.auto_kind, "init T3");
    CHECK(h.expected_total == 486 && h.len == 0 && h.reports == 0, "init expected 486");
    CHECK(mt2_report_total(MT2_KIND_TYPE3) == 486, "core report total 486");

    /* 逐包：前 7 包 64B 返回 0，最后短包 38B 返回 1 并出状态 */
    mt2_touch_state_t st;
    int packets = 0;
    int ret = feed_all(&h, rep, total, 64, 100, &st, &packets);
    CHECK(packets == 8 && ret == 1, "T3 assembled in 8 packets (64x7+38), last ret=%d", ret);
    CHECK(h.reports == 1 && h.parse_errs == 0 && h.len_errs == 0 && h.idle_flushes == 0,
          "T3 counters reports=1 errs=0 (r=%u p=%u l=%u i=%u)", h.reports, h.parse_errs,
          h.len_errs, h.idle_flushes);
    CHECK(h.last_len == 486 && h.len == 0 && h.packets == 8, "last_len 486 len cleared packets=8 (p=%u)", h.packets);

    /* 与直接 mt2_process_report 对比（同字节、同起始 tracker） */
    mt2_tracker_t ref_tr;
    mt2_touch_state_t ref;
    memset(&ref_tr, 0, sizeof(ref_tr));
    CHECK(mt2_process_report(&ref_tr, MT2_KIND_TYPE3, rep, total, &ref) == 0, "direct process ok");
    CHECK(memcmp(&st, &ref, sizeof(st)) == 0, "streamed state == direct process state");
    CHECK(st.fingers == 2 && st.present == 0x03 && st.button == 0, "2 fingers present 0x03 button 0");
    CHECK(st.x[0] > 1900 && st.x[0] < 2200 && st.x[1] > st.x[0], "x normalized & ordered (%u,%u)",
          st.x[0], st.x[1]);

    /* 第二份：1 指（槽位稳定，靠近上一份第 0 指）+ 机械按键 */
    syn_finger_t f2[1] = { { 262, 3300, true } };
    total = build_report(rep, MT2_KIND_TYPE3, f2, 1, 1);
    ret = feed_all(&h, rep, total, 64, 200, &st, &packets);
    CHECK(packets == 8 && ret == 1, "second report completes");
    CHECK(h.reports == 2 && h.parse_errs == 0, "reports=2 (r=%u)", h.reports);
    /* 与连续直解两份报告的参考状态比较 */
    CHECK(mt2_process_report(&ref_tr, MT2_KIND_TYPE3, rep, total, &ref) == 0, "direct 2nd ok");
    CHECK(memcmp(&st, &ref, sizeof(st)) == 0, "second streamed state == direct");
    CHECK(st.fingers == 1 && st.present == 0x01 && st.button == 1, "1 finger stable slot0, button=1");
    CHECK(h.packets == 16, "packets cumulative 16 (got %u)", h.packets);
}

/* ===================================================================== */
/* 2. TYPE4：整包 526B 与「恰好整包长度整数倍」的 2ms 空闲收尾                 */
/* ===================================================================== */

static void test_host_type4_idle_flush(void)
{
    mt2_host_rx_t h;
    uint8_t rep[600];
    syn_finger_t f[16];
    for (int i = 0; i < 16; i++) {
        f[i].rx = (int16_t)(120 + i * 30);
        f[i].ry = 3300;
        f[i].present = true;
    }
    int total = build_report(rep, MT2_KIND_TYPE4, f, 16, 0);
    CHECK(total == 526, "TYPE4 report 526B");
    /* 前 7 块 + 46 头 = 46 + 7*30 = 256 = 4×64 —— 整包长度的整数倍边界 */
    CHECK(46 + 7 * 30 == 256, "256 is T4 boundary");

    mt2_host_rx_init(&h, MT2_KIND_TYPE4, 64);
    CHECK(h.expected_total == 526, "T4 expected 526");

    mt2_touch_state_t st;
    /* 喂前 4 包（256B）：每包 n=mps 且 len<526 → 全部返回 0 */
    int ret0 = 0;
    for (int i = 0; i < 4; i++) ret0 += mt2_host_rx_packet(&h, rep + i * 64, 64, (uint32_t)(1000 + i), &st);
    CHECK(ret0 == 0, "first 256B all pending (ret=%d)", ret0);
    CHECK(h.len == 256 && h.reports == 0, "len=256 pending (len=%d)", h.len);
    CHECK(mt2_host_rx_at_boundary(&h), "256B is at valid report boundary");

    /* 空闲不足 2ms：不收尾 */
    CHECK(mt2_host_rx_idle(&h, 1004, &st) == 0, "idle at +1ms from last pkt (1003) -> 0");
    CHECK(h.len == 256 && h.reports == 0, "still pending at <2ms");
    /* 2ms 空闲：收尾为 7 指报告 */
    int ret = mt2_host_rx_idle(&h, 1005, &st);
    CHECK(ret == 1, "idle 2ms -> report (ret=%d)", ret);
    CHECK(h.reports == 1 && h.idle_flushes == 1 && h.last_len == 256 && h.len == 0,
          "idle flush counters (reports=%u flush=%u last=%d len=%d)", h.reports, h.idle_flushes,
          h.last_len, h.len);
    CHECK(st.fingers == 7 && st.present == 0x1F, "idle flushed 7 fingers -> 5 slots (fingers=%u present=%02X)",
          st.fingers, st.present);

    /* 空缓冲/无新包时 idle 不再触发 */
    CHECK(mt2_host_rx_idle(&h, 1100, &st) == 0, "idle with empty buffer -> 0");
    CHECK(h.idle_flushes == 1, "idle_flushes unchanged");

    /* 重新喂整份 526B（8×64 + 14 短包）→ 16 指，5 个槽位 */
    mt2_host_rx_reset_stream(&h);
    int packets = 0;
    ret = feed_all(&h, rep, total, 64, 2000, &st, &packets);
    CHECK(packets == 9 && ret == 1, "526B = 8x64 + 14 -> 9 packets (p=%d ret=%d)", packets, ret);
    CHECK(st.fingers == 16 && st.present == 0x1F, "16 raw fingers -> present 0x1F (f=%u p=%02X)",
          st.fingers, st.present);
    CHECK(h.idle_flushes == 1, "idle_flushes unchanged by normal completion");
    CHECK(h.last_len == 526 && h.reports == 2, "last_len 526 reports=2 (last=%d r=%u)", h.last_len, h.reports);
}

/* ===================================================================== */
/* 3. 自动格式识别（kind=NONE，按首份报告长度 486/526 判定）                  */
/* ===================================================================== */

static void test_host_autodetect(void)
{
    mt2_host_rx_t h;
    uint8_t rep3[600], rep4[600];
    syn_finger_t f3[1] = { { 260, 3300, true } };
    syn_finger_t f4[16];
    for (int i = 0; i < 16; i++) { f4[i].rx = (int16_t)(100 + i * 25); f4[i].ry = 3300; f4[i].present = true; }
    int t3 = build_report(rep3, MT2_KIND_TYPE3, f3, 1, 0);
    int t4 = build_report(rep4, MT2_KIND_TYPE4, f4, 16, 0);

    mt2_host_rx_init(&h, MT2_KIND_NONE, 64);
    CHECK(h.kind == MT2_KIND_NONE && h.auto_kind && h.expected_total == 0, "init auto NONE");

    /* 未识别前：只按短包收尾 */
    mt2_touch_state_t st;
    int packets = 0;
    int ret = feed_all(&h, rep3, t3, 64, 100, &st, &packets);
    CHECK(ret == 1 && packets == 8, "auto: T3 486 short packet completes (ret=%d p=%d)", ret, packets);
    CHECK(h.kind == MT2_KIND_TYPE3 && h.expected_total == 486, "auto -> TYPE3 by 486B (kind=%d tot=%d)",
          (int)h.kind, h.expected_total);
    CHECK(h.reports == 1 && h.parse_errs == 0 && st.fingers == 1, "auto T3 parsed 1 finger");

    /* reset_stream：自动模式重新判定，槽位跟踪清空 */
    mt2_host_rx_reset_stream(&h);
    CHECK(h.len == 0 && h.kind == MT2_KIND_NONE && h.expected_total == 0 && h.auto_kind,
          "reset_stream re-arms auto detection");
    CHECK(h.tracker.slot_used == 0, "reset_stream clears tracker");
    CHECK(h.reports == 1, "reset_stream keeps reports count");

    /* 自动模式吃 T4 526B → TYPE4 */
    ret = feed_all(&h, rep4, t4, 64, 200, &st, &packets);
    CHECK(ret == 1 && h.kind == MT2_KIND_TYPE4 && h.expected_total == 526,
          "auto -> TYPE4 by 526B (kind=%d ret=%d)", (int)h.kind, ret);
    CHECK(st.fingers == 16 && st.present == 0x1F, "auto T4 16 fingers");

    /* 识别后再吃 T4：现在有 expected_total，≥526 也触发（短包同效） */
    ret = feed_all(&h, rep4, t4, 64, 300, &st, &packets);
    CHECK(ret == 1 && h.reports == 3, "second T4 completes");

    /* set_kind 显式指定：关掉自动判定 */
    mt2_host_rx_init(&h, MT2_KIND_NONE, 64);
    mt2_host_rx_set_kind(&h, MT2_KIND_TYPE4);
    CHECK(!h.auto_kind && h.kind == MT2_KIND_TYPE4 && h.expected_total == 526, "set_kind T4 explicit");
    ret = feed_all(&h, rep4, t4, 64, 400, &st, &packets);
    CHECK(ret == 1 && st.fingers == 16, "set_kind T4 works");
    mt2_host_rx_reset_stream(&h);
    CHECK(h.kind == MT2_KIND_TYPE4, "explicit kind survives reset_stream");

    /* 自动模式吃一份无法判定的长度（60B 短包）→ parse_err，kind 仍 NONE */
    mt2_host_rx_init(&h, MT2_KIND_NONE, 64);
    uint8_t junk[60];
    memset(junk, 0, sizeof(junk));
    ret = mt2_host_rx_packet(&h, junk, 60, 500, &st);
    CHECK(ret == -1, "auto unknown 60B -> parse error (ret=%d)", ret);
    CHECK(h.parse_errs == 1 && h.reports == 0 && h.kind == MT2_KIND_NONE && h.last_len == 60,
          "auto unknown keeps NONE, parse_errs=1");
    ret = feed_all(&h, rep3, t3, 64, 600, &st, &packets);
    CHECK(ret == 1 && h.kind == MT2_KIND_TYPE3 && h.reports == 1, "auto recovers on valid T3");
}

/* ===================================================================== */
/* 4. 错误路径与边界：坏长度、零长度包、溢出、部分边界、reset_stream            */
/* ===================================================================== */

static void test_host_errors_and_edges(void)
{
    mt2_host_rx_t h;
    uint8_t rep[600];
    syn_finger_t f[2] = { { 260, 3300, true }, { 360, 3300, true } };
    int total = build_report(rep, MT2_KIND_TYPE3, f, 2, 0);
    mt2_touch_state_t st;

    /* 短包但长度非法：50B（(50-38)%28=12）→ 收齐但解析失败 -1 */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    int ret = mt2_host_rx_packet(&h, rep, 50, 10, &st);
    CHECK(ret == -1 && h.parse_errs == 1 && h.reports == 0 && h.len == 0 && h.last_len == 50,
          "invalid short packet 50B -> -1 parse_errs=1 (ret=%d)", ret);
    /* 之后正常报告仍可解析 */
    ret = feed_all(&h, rep, total, 64, 20, &st, NULL);
    CHECK(ret == 1 && h.reports == 1 && h.parse_errs == 1, "valid report after error");

    /* 0 长度包：忽略且不触发收尾 */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    CHECK(mt2_host_rx_packet(&h, rep, 64, 10, &st) == 0, "first 64B pending");
    CHECK(h.len == 64 && h.packets == 1, "len 64 packets 1");
    CHECK(mt2_host_rx_packet(&h, NULL, 0, 11, &st) == 0, "zero-length packet ignored");
    CHECK(mt2_host_rx_packet(&h, rep + 64, 0, 11, &st) == 0, "zero-length non-NULL ignored");
    CHECK(h.len == 64 && h.packets == 1 && h.parse_errs == 0, "zero-length no state change");
    int off = 64, packets = 0;
    ret = 0;
    while (off < total) {
        int n = total - off;
        if (n > 64) n = 64;
        ret = mt2_host_rx_packet(&h, rep + off, n, (uint32_t)(20 + packets), &st);
        off += n;
        packets++;
    }
    CHECK(ret == 1 && h.reports == 1 && h.packets == 8, "resume after zero-length completes (pkts=%u)", h.packets);

    /* 部分报告（头 38 + 3 指块 = 122B）以短包结束：合法边界，3 指 */
    uint8_t part[122];
    memcpy(part, rep, sizeof(part));
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    CHECK(mt2_host_rx_packet(&h, part, 64, 100, &st) == 0, "partial report first 64 pending");
    ret = mt2_host_rx_packet(&h, part + 64, 58, 101, &st);
    CHECK(ret == 1 && h.last_len == 122, "partial 122B boundary completes (ret=%d last=%d)", ret, h.last_len);
    CHECK(st.fingers == 2, "partial 3 slots but only 2 have touch_major (fingers=%u)", st.fingers);

    /* 溢出：最小包长 64 且不触发完成（NONE 自动模式只认短包/486/526） */
    mt2_host_rx_init(&h, MT2_KIND_NONE, 64);
    uint8_t big[64];
    memset(big, 0x5A, sizeof(big));
    for (int i = 0; i < 10; i++) {
        CHECK(mt2_host_rx_packet(&h, big, 64, (uint32_t)i, &st) == 0, "filling packet %d", i);
    }
    CHECK(h.len == 640 && h.len_errs == 0, "buffer exactly 640 (len=%d)", h.len);
    ret = mt2_host_rx_packet(&h, big, 64, 20, &st);
    CHECK(ret == 0 && h.len == 0 && h.len_errs == 1, "11th 64B overflows buffer -> dropped (len=%d errs=%u)",
          h.len, h.len_errs);
    CHECK(h.packets == 11, "overflow packet still counted (packets=%u)", h.packets);

    /* reset_stream：清半包与 tracker，保留计数与 kind */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    mt2_host_rx_packet(&h, rep, 64, 10, &st);
    CHECK(h.len == 64 && h.packets == 1, "partial before reset_stream");
    mt2_host_rx_reset_stream(&h);
    CHECK(h.len == 0 && !h.have_last_rx && h.packets == 1 && h.kind == MT2_KIND_TYPE3,
          "reset_stream clears len only state (keeps counters/kind)");
    ret = feed_all(&h, rep, total, 64, 200, &st, NULL);
    CHECK(ret == 1 && h.reports == 1 && st.fingers == 2, "works after reset_stream");

    /* idle：无数据 / 非边界长度不触发 */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    CHECK(mt2_host_rx_idle(&h, 999, &st) == 0, "idle empty -> 0");
    mt2_host_rx_packet(&h, rep, 64, 10, &st);
    CHECK(!mt2_host_rx_at_boundary(&h), "64B T3 not boundary (64-38=26, not multiple of 28)");
    CHECK(mt2_host_rx_idle(&h, 5000, &st) == 0 && h.len == 64, "idle non-boundary does nothing");

    /* out=NULL：只驱动计数/诊断 */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 64);
    ret = feed_all(&h, rep, total, 64, 10, NULL, NULL);
    CHECK(ret == 1 && h.reports == 1 && h.last_len == 486, "out NULL tolerated");

    /* 参数保护 */
    mt2_host_rx_init(&h, MT2_KIND_TYPE3, 0);
    CHECK(h.mps == 64, "mps<=0 -> 64");
    CHECK(mt2_host_rx_packet(NULL, rep, 64, 0, &st) == 0, "NULL h safe");
    CHECK(mt2_host_rx_packet(&h, NULL, 64, 0, &st) == 0, "NULL pkt safe");
    CHECK(mt2_host_rx_idle(NULL, 0, &st) == 0, "NULL h idle safe");
    CHECK(!mt2_host_rx_at_boundary(NULL), "NULL boundary false");
}

int main(void)
{
    test_host_type3_stream();
    test_host_type4_idle_flush();
    test_host_autodetect();
    test_host_errors_and_edges();
    printf("mt2_hostrx_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
