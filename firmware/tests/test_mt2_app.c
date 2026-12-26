/*
 * 阶段二设备侧应用粘合层离线自测（Mac 系统 clang，不依赖 WCH SDK）：
 *   common/mt2_app.c   Feature GET/SET 握手（F00/F01/F02/FDB/F99/F21..F24/FEE/FEF/FE1）、
 *                      E1 主机调试命令（mode 8/9/10/11/1/2/3..6）、20B 帧输入（单帧/字节流）、
 *                      tick 调度与空闲心跳、卸载复位。
 * 行为依据：阶段一已验收固件 esp32s3_device_mt2/main/touch_probe_main.c（tud_hid_*_cb、
 *           handle_host_cmd、probe_task）；时间线/期望值与 test_mt2_common.c 同口径。
 * 运行：tests/run_host_tests.sh（第 3 个用例）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "mt2_app.h"

static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------- 输出捕获 ---------------- */

typedef struct {
    uint8_t data[256][64];
    int     len[256];
    int     count;
} cap_t;

static void cap_emit(void *ctx, const uint8_t *wire, int len)
{
    cap_t *c = (cap_t *)ctx;
    if (c->count >= 256) return;
    if (len > 64) len = 64;
    memcpy(c->data[c->count], wire, (size_t)len);
    c->len[c->count] = len;
    c->count++;
}

static void cap_reset(cap_t *c)
{
    memset(c, 0, sizeof(*c));
}

static int cap_count_len(const cap_t *c, int len)
{
    int n = 0;
    for (int i = 0; i < c->count; i++)
        if (c->len[i] == len) n++;
    return n;
}

static bool log_has(const mt2_app_t *a, const char *needle)
{
    return strstr(a->log, needle) != NULL;
}

/* ---------------- 小工具 ---------------- */

static int app_get(mt2_app_t *a, uint8_t iface, uint8_t rid, uint8_t *buf, int reqlen)
{
    memset(buf, 0xEE, (size_t)(reqlen > 0 ? reqlen : 0));
    return mt2_app_feature_get(a, iface, rid, buf, reqlen, 0);
}

static int app_set(mt2_app_t *a, uint8_t iface, uint8_t rid, const uint8_t *data, int len)
{
    return mt2_app_feature_set(a, iface, rid, data, len, 0);
}

/* 带时间戳的 SET（0xE1 mode 8 注入的快照时刻取 now_ms，必须非 0 才被 tick 视作有效输入） */
static int app_set_t(mt2_app_t *a, uint8_t iface, uint8_t rid, const uint8_t *data, int len,
                     uint32_t now_ms)
{
    return mt2_app_feature_set(a, iface, rid, data, len, now_ms);
}

/* 8B Mouse wire 期望（独立按描述符：ID 0x02, buttons, dx, dy, 后 4 字节 0） */
static void expect_mouse8(uint8_t out[8], uint8_t buttons, int dx, int dy)
{
    if (dx > 127) dx = 127;
    if (dx < -127) dx = -127;
    if (dy > 127) dy = 127;
    if (dy < -127) dy = -127;
    memset(out, 0, 8);
    out[0] = 0x02;
    out[1] = buttons;
    out[2] = (uint8_t)(int8_t)dx;
    out[3] = (uint8_t)(int8_t)dy;
}

/* 构造一条 1 指 20B 帧（seq/按键/present/new + 槽位 0 坐标） */
static void make_frame1(uint8_t f[MT2_FRAME_LEN], uint8_t seq, uint8_t button,
                        uint16_t x, uint16_t y)
{
    memset(f, 0, MT2_FRAME_LEN);
    uint16_t xs[5] = { x, 0, 0, 0, 0 };
    uint16_t ys[5] = { y, 0, 0, 0, 0 };
    mt2_pack_frame(seq, button, 0x01, 0x01, xs, ys, f);
}

/* ===================================================================== */
/* 1. 上电默认 GET：Feature 握手初始态                                      */
/* ===================================================================== */

static void test_app_defaults_get(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t buf[128];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    CHECK(mt2_app_feature_get(&app, 0, 0x00, buf, 0, 0) == 0, "get reqlen 0 -> 0");
    CHECK(mt2_app_feature_get(&app, 0, 0x00, buf, -3, 0) == 0, "get reqlen<0 -> 0");

    /* F00 版本 = 0x01 */
    int n = app_get(&app, 0, 0x00, buf, 64);
    CHECK(n == 1 && buf[0] == 0x01, "F00 = 0x01 (n=%d v=%02X)", n, buf[0]);
    /* 即使 reqlen=1 也能读到 */
    n = app_get(&app, 0, 0x00, buf, 1);
    CHECK(n == 1 && buf[0] == 0x01, "F00 reqlen=1");

    /* F01 默认 {0x99,0x00,0x02,0x00}（阶段一 s_feature_01 初值） */
    n = app_get(&app, 0, 0x01, buf, 64);
    CHECK(n == 4 && buf[0] == 0x99 && buf[1] == 0x00 && buf[2] == 0x02 && buf[3] == 0x00,
          "F01 default 99 00 02 00 (n=%d %02X %02X %02X %02X)", n, buf[0], buf[1], buf[2], buf[3]);
    /* reqlen 截断 */
    n = app_get(&app, 0, 0x01, buf, 2);
    CHECK(n == 2 && buf[0] == 0x99 && buf[1] == 0x00, "F01 truncated to reqlen=2");
    n = app_get(&app, 0, 0x01, buf, 1);
    CHECK(n == 1 && buf[0] == 0x99, "F01 truncated to reqlen=1");

    /* F02 = MT 未启用 0 */
    n = app_get(&app, 0, 0x02, buf, 64);
    CHECK(n == 1 && buf[0] == 0x00, "F02 disabled default (n=%d v=%02X)", n, buf[0]);

    /* FDB 75B 等于 mt2_hid 常量表 */
    n = app_get(&app, 0, 0xDB, buf, 128);
    CHECK(n == MT2_FEATURE_DB_LEN && memcmp(buf, mt2_feature_db_if1, MT2_FEATURE_DB_LEN) == 0,
          "FDB full 75B (n=%d)", n);
    /* FDB 截断请求 */
    n = app_get(&app, 0, 0xDB, buf, 10);
    CHECK(n == 10 && memcmp(buf, mt2_feature_db_if1, 10) == 0, "FDB truncated to 10");
    n = app_get(&app, 0, 0xDB, buf, 100);
    CHECK(n == 75 && buf[75] == 0xEE, "FDB len=75 no overrun");

    /* F99 默认 {0,0} */
    n = app_get(&app, 0, 0x99, buf, 64);
    CHECK(n == 2 && buf[0] == 0x00 && buf[1] == 0x00, "F99 default 00 00 (n=%d)", n);
    n = app_get(&app, 0, 0x99, buf, 1);
    CHECK(n == 1 && buf[0] == 0x00, "F99 truncated to 1");

    /* if1 F21..F24 初始空（长度 0） */
    for (int rid = 0x21; rid <= 0x24; rid++) {
        n = app_get(&app, 1, (uint8_t)rid, buf, 64);
        CHECK(n == 0, "if1 F%02X empty default (n=%d)", rid, n);
    }
    /* F21..F24 只在 if1，不响应 if0；FDB 只在 if0 */
    CHECK(app_get(&app, 0, 0x21, buf, 64) == -1, "if0 F21 unsupported");
    CHECK(app_get(&app, 1, 0xDB, buf, 64) == -1, "if1 FDB unsupported");
    CHECK(app_get(&app, 0, 0x33, buf, 64) == -1, "if0 F33 unsupported");
    CHECK(app_get(&app, 1, 0x00, buf, 64) == -1, "if1 F00 unsupported");
    CHECK(app_get(&app, 1, 0x01, buf, 64) == -1, "if1 F01 unsupported");
    CHECK(app_get(&app, 1, 0x02, buf, 64) == -1, "if1 F02 unsupported");
    CHECK(app_get(&app, 1, 0x99, buf, 64) == -1, "if1 F99 unsupported");
    CHECK(app_get(&app, 2, 0x00, buf, 64) == -1, "iface 2 unsupported");

    /* 空日志：FEE 返回 reqlen（上限 60）个 0（读日志不失败） */
    app.log_len = 0;
    app.log[0] = '\0';
    memset(buf, 0xEE, sizeof(buf));
    n = app_get(&app, 0, 0xEE, buf, 80);
    CHECK(n == 60, "FEE empty log returns 60 (n=%d)", n);
    bool zeros = true;
    for (int i = 0; i < 60; i++) if (buf[i] != 0) zeros = false;
    CHECK(zeros, "FEE empty log zeros");
    n = app_get(&app, 0, 0xEE, buf, 10);
    CHECK(n == 10, "FEE reqlen 10 -> 10 (n=%d)", n);
    n = app_get(&app, 1, 0xEE, buf, 10);
    CHECK(n == 10, "if1 FEE reqlen 10 -> 10 (n=%d)", n);

    /* 未支持 GET 会记日志（"GET unsupported"）且仍返回 -1 */
    CHECK(app_get(&app, 0, 0x33, buf, 64) == -1, "repeat unsupported still -1");
    CHECK(log_has(&app, "GET unsupported if0 rid=33"), "unsupported GET logged");
}

/* ===================================================================== */
/* 2. SET F01 三种形态（1B / 2B / raw）与回读                               */
/* ===================================================================== */

static void test_app_f01_set_forms(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t buf[64];
    uint8_t data[8];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* 1B 形态：{0xDB} → feat01 = {DB,00,75,00}（长度 0x004B = 75） */
    data[0] = 0xDB;
    CHECK(app_set(&app, 0, 0x01, data, 1) == 0, "SET F01 1B returns 0");
    CHECK(app.feat01[0] == 0xDB && app.feat01[1] == 0x00 &&
          app.feat01[2] == 0x4B && app.feat01[3] == 0x00,
          "F01 1B 0xDB -> %02X %02X %02X %02X", app.feat01[0], app.feat01[1],
          app.feat01[2], app.feat01[3]);
    int n = app_get(&app, 0, 0x01, buf, 64);
    CHECK(n == 4 && buf[0] == 0xDB && buf[2] == 75 && buf[3] == 0, "GET F01 after 1B 0xDB");
    CHECK(log_has(&app, "SET F01 sel sub=DB len=75"), "log 1B DB len=75");

    /* 2B 形态：{0x01, 0x99} → {99,00,02,00}（长度 2） */
    data[0] = 0x01; data[1] = 0x99;
    app_set(&app, 0, 0x01, data, 2);
    CHECK(app.feat01[0] == 0x99 && app.feat01[1] == 0x00 &&
          app.feat01[2] == 0x02 && app.feat01[3] == 0x00,
          "F01 2B 0x99 -> %02X %02X %02X %02X", app.feat01[0], app.feat01[1],
          app.feat01[2], app.feat01[3]);
    CHECK(app_get(&app, 0, 0x01, buf, 64) == 4 && buf[0] == 0x99 && buf[2] == 2,
          "GET F01 after 2B 0x99");
    CHECK(log_has(&app, "SET F01 sel sub=99 len=2"), "log 2B 99 len=2");

    /* 2B 形态 sub=0xDB：{0x01, 0xDB} → {DB,00,75,00} */
    data[0] = 0x01; data[1] = 0xDB;
    app_set(&app, 0, 0x01, data, 2);
    CHECK(app.feat01[0] == 0xDB && app.feat01[2] == 75 && app.feat01[3] == 0,
          "F01 2B 0xDB len=75");

    /* 1B 未知 sub：按选中写入，长度 0（锁住阶段一分支语义） */
    data[0] = 0x77;
    app_set(&app, 0, 0x01, data, 1);
    CHECK(app.feat01[0] == 0x77 && app.feat01[1] == 0x00 &&
          app.feat01[2] == 0x00 && app.feat01[3] == 0x00,
          "F01 1B unknown sub 0x77 -> len 0 (got %02X %02X %02X %02X)",
          app.feat01[0], app.feat01[1], app.feat01[2], app.feat01[3]);

    /* raw 4B：首字节 != 0x01 → 原样覆盖 4 字节（阶段一 2026-12-16 修正后路径） */
    data[0] = 0xAB; data[1] = 0xCD; data[2] = 0xEF; data[3] = 0x01;
    app_set(&app, 0, 0x01, data, 4);
    CHECK(memcmp(app.feat01, data, 4) == 0,
          "F01 raw 4B AB CD EF 01 (got %02X %02X %02X %02X)",
          app.feat01[0], app.feat01[1], app.feat01[2], app.feat01[3]);
    CHECK(log_has(&app, "SET F01 raw n=4"), "log raw n=4");

    /* raw 2B（首字节 != 0x01）：只覆盖前 2 字节，后 2 字节保持 */
    data[0] = 0x02; data[1] = 0x01;
    app_set(&app, 0, 0x01, data, 2);
    CHECK(app.feat01[0] == 0x02 && app.feat01[1] == 0x01 &&
          app.feat01[2] == 0xEF && app.feat01[3] == 0x01,
          "F01 raw 2B keeps upper bytes (%02X %02X %02X %02X)",
          app.feat01[0], app.feat01[1], app.feat01[2], app.feat01[3]);

    /* len=0：不改 feat01 */
    uint8_t before[4];
    memcpy(before, app.feat01, 4);
    CHECK(app_set(&app, 0, 0x01, NULL, 0) == 0, "SET F01 len 0 returns 0");
    CHECK(memcmp(app.feat01, before, 4) == 0, "SET F01 len 0 leaves feat01");

    /* if1 F01：未支持，忽略且不改 feat01、不崩溃 */
    data[0] = 0xDB;
    CHECK(app_set(&app, 1, 0x01, data, 1) == 0, "SET if1 F01 ignored returns 0");
    CHECK(memcmp(app.feat01, before, 4) == 0, "if1 F01 does not touch feat01");
}

/* ===================================================================== */
/* 3. F02 启用门控 + 20ms 空闲心跳 + 启用后静默                             */
/* ===================================================================== */

static void test_app_f02_heartbeat(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t buf[64];
    uint8_t on = 0x01, off = 0x00;

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* 上电 ts=10000=0x2710，last_tx=0：t=0 不满足 20ms，不发 */
    CHECK(!mt2_app_tick(&app, 0), "tick t=0 idle returns false");
    CHECK(cap.count == 0, "t=0 no heartbeat");
    CHECK(!mt2_app_tick(&app, 19), "tick t=19 idle returns false");
    CHECK(cap.count == 0, "t=19 no heartbeat (<20ms)");

    /* t=20 → 第 1 帧 GONE 30B，ts=10000=0x2710 */
    CHECK(!mt2_app_tick(&app, 20), "tick t=20 sends heartbeat, still not busy");
    CHECK(cap.count == 1 && cap.len[0] == MT2_GONE_LEN, "hb#1 30B (count=%d len=%d)",
          cap.count, cap.len[0]);
    CHECK(cap.data[0][0] == 0x02 && cap.data[0][8] == 0x31 &&
          cap.data[0][9] == 0x10 && cap.data[0][10] == 0x27,
          "hb#1 header/ts 10000 (0x2710)");
    CHECK(memcmp(cap.data[0], mt2_tpl_gone, MT2_GONE_LEN - 1) == 0 ||
          cap.data[0][11] == mt2_tpl_gone[11], "hb#1 is GONE template with ts");

    /* 节流：25 不发，39 不发，40 发第 2 帧 ts=10032=0x2730 */
    CHECK(!mt2_app_tick(&app, 25) && cap.count == 1, "t=25 throttled");
    CHECK(!mt2_app_tick(&app, 39) && cap.count == 1, "t=39 throttled");
    mt2_app_tick(&app, 40);
    CHECK(cap.count == 2 && cap.len[1] == MT2_GONE_LEN, "hb#2 at t=40 (count=%d)", cap.count);
    CHECK(cap.data[1][9] == 0x30 && cap.data[1][10] == 0x27, "hb#2 ts 10032 (0x2730)");

    /* 启用 MT（F02=1）：立即停心跳 */
    app_set(&app, 0, 0x02, &on, 1);
    int n = app_get(&app, 0, 0x02, buf, 64);
    CHECK(n == 1 && buf[0] == 0x01, "F02 -> 1 after SET");
    CHECK(log_has(&app, "SET F02 -> MT 1"), "log MT 1");
    for (uint32_t t = 60; t <= 200; t += 10) mt2_app_tick(&app, t);
    CHECK(cap.count == 2, "MT enabled: no heartbeat t=60..200 (count=%d)", cap.count);

    /* 启用中 F02=0 → 关闭，下一次 tick 恢复心跳 */
    app_set(&app, 0, 0x02, &off, 1);
    CHECK(app_get(&app, 0, 0x02, buf, 64) == 1 && buf[0] == 0x00, "F02 -> 0 after SET");
    CHECK(log_has(&app, "SET F02 -> MT 0"), "log MT 0");
    /* last_tx 还停在 t=40，t=210 距 40 ≥ 20 → 发 */
    mt2_app_tick(&app, 210);
    CHECK(cap.count == 3 && cap.len[2] == MT2_GONE_LEN, "heartbeat resumes after MT off (count=%d)",
          cap.count);
    CHECK(cap.data[2][9] == 0x50 && cap.data[2][10] == 0x27, "hb#3 ts 10064 (0x2750)");

    /* F02 len=0 视为关闭；再给 0x00 也关闭 */
    app_set(&app, 0, 0x02, &on, 1);
    CHECK(mt2_emu_mt_enabled(&app.emu), "F02 on");
    app_set(&app, 0, 0x02, NULL, 0);
    CHECK(!mt2_emu_mt_enabled(&app.emu), "F02 len=0 treated as off");

    /* if1 F02 不改变 MT 状态（未支持） */
    app_set(&app, 0, 0x02, &on, 1);
    app_set(&app, 1, 0x02, &off, 1);
    CHECK(mt2_emu_mt_enabled(&app.emu), "if1 F02 does not disable MT");
}

/* ===================================================================== */
/* 4. 20B 帧输入：单帧 / 字节流 / 坏帧统计                                  */
/* ===================================================================== */

static void test_app_feed_frame_and_bytes(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t f1[MT2_FRAME_LEN], f2[MT2_FRAME_LEN], f3[MT2_FRAME_LEN];
    uint8_t bad[MT2_FRAME_LEN];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    make_frame1(f1, 1, 0, 1000, 2000);
    make_frame1(f2, 2, 1, 3000, 1000);
    make_frame1(f3, 3, 0, 0, 0);
    f3[3] = 0x00; /* 空触点帧：present=0 且 new 必须为 0 */
    f3[4] = 0x00;

    /* 单帧合法：更新快照/rx_frames/snap_ms，不触发输出（输出在 tick） */
    CHECK(mt2_app_feed_frame(&app, f1, 100), "feed_frame f1 valid");
    CHECK(app.rx_frames == 1 && app.rx_bad == 0, "rx_frames=1 rx_bad=0");
    CHECK(app.snap_valid && app.snap_ms == 100, "snap_valid snap_ms=100");
    CHECK(app.snap.nf == 1 && app.snap.seq == 1 && app.snap.button == 0 &&
          app.snap.id[0] == 0 && app.snap.x[0] == 1000 && app.snap.y[0] == 2000,
          "snap == f1");
    CHECK(cap.count == 0, "feed_frame does not emit");

    /* 单帧非法（魔数错）：rx_bad++，快照不变，返回 false */
    memcpy(bad, f2, MT2_FRAME_LEN);
    bad[0] = 0xA0;
    CHECK(!mt2_app_feed_frame(&app, bad, 110), "feed_frame bad magic rejected");
    CHECK(app.rx_frames == 1 && app.rx_bad == 1, "bad magic rx_bad=1");
    CHECK(app.snap.seq == 1 && app.snap.x[0] == 1000 && app.snap_ms == 100, "snap unchanged");

    /* 单帧非法（new 不是 present 子集）：同样拒绝 */
    memcpy(bad, f2, MT2_FRAME_LEN);
    bad[4] = 0x02; /* present 只有 bit0 */
    CHECK(!mt2_app_feed_frame(&app, bad, 110), "feed_frame bad new mask rejected");
    CHECK(app.rx_bad == 2 && app.snap.seq == 1, "new mask rx_bad=2");

    /* 单帧合法 f2：快照更新，button=1 透传 */
    CHECK(mt2_app_feed_frame(&app, f2, 120), "feed_frame f2 valid");
    CHECK(app.rx_frames == 2 && app.snap.seq == 2 && app.snap.button == 1 &&
          app.snap.x[0] == 3000 && app.snap.y[0] == 1000, "snap == f2 with button");

    /* 字节流：前导噪声 + f3（空触点帧） + 间隔噪声 + f1，返回 2 帧，rx_frames 累计 4 */
    uint8_t stream[3 + 20 + 3 + 20];
    int sl = 0;
    stream[sl++] = 0x00; stream[sl++] = 0x55; stream[sl++] = 0xAA;
    memcpy(stream + sl, f3, 20); sl += 20;
    stream[sl++] = 0x00; stream[sl++] = 0x11; stream[sl++] = 0x22;
    memcpy(stream + sl, f1, 20); sl += 20;
    int got = mt2_app_feed_bytes(&app, stream, sl, 200);
    CHECK(got == 2, "feed_bytes returns 2 frames (got %d)", got);
    CHECK(app.rx_frames == 4 && app.rx_bad == 2, "rx_frames=4 rx_bad=2 (rx=%u bad=%u)",
          app.rx_frames, app.rx_bad);
    CHECK(app.snap_valid && app.snap_ms == 200 && app.snap.seq == 1 && app.snap.nf == 1,
          "last stream frame f1 wins (seq=%u nf=%u)", app.snap.seq, app.snap.nf);
    CHECK(app.parser.rx_count == 2, "parser rx_count=2");

    /* 流中坏帧（0xA1 开头但 flags 保留位非 0）→ bad_count 增加，随后合法帧仍解析 */
    memcpy(bad, f2, 20);
    bad[0] = 0xA1;
    bad[2] = 0x02;
    /* 保证坏帧内其余字节没有 0xA1，避免重同步误判 */
    for (int i = 3; i < 20; i++) if (bad[i] == 0xA1) bad[i] = 0x00;
    uint8_t stream2[20 + 20];
    memcpy(stream2, bad, 20);
    memcpy(stream2 + 20, f2, 20);
    uint32_t before_bad = app.rx_bad;
    got = mt2_app_feed_bytes(&app, stream2, 40, 210);
    CHECK(got == 1, "stream2: bad then good -> 1 frame (got %d)", got);
    CHECK(app.parser.bad_count == 1, "parser bad_count=1 (got %u)", app.parser.bad_count);
    CHECK(app.rx_bad == before_bad + 1, "app rx_bad tracks stream bad delta (before=%u after=%u)",
          before_bad, app.rx_bad);
    CHECK(app.rx_frames == 5 && app.snap.seq == 2 && app.snap.button == 1, "good frame after bad applied");

    /* 空输入/负长度：不崩溃，返回 0 */
    CHECK(mt2_app_feed_bytes(&app, stream, 0, 220) == 0, "feed_bytes len=0 -> 0");
    CHECK(mt2_app_feed_bytes(&app, NULL, 0, 220) == 0, "feed_bytes NULL len=0 -> 0");
    CHECK(app.rx_frames == 5 && app.rx_bad == before_bad + 1, "no change on empty feed");
}

/* ===================================================================== */
/* 5. tick：快照 → 状态机 → 触摸报告；链路超时 500ms                        */
/* ===================================================================== */

static void test_app_tick_session(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t on = 0x01, off = 0x00;
    uint8_t f[MT2_FRAME_LEN];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* ---- 1) MT 未启用：快照有效但 tick 不发触摸，只按 20ms 补 GONE 心跳 ---- */
    make_frame1(f, 1, 0, 1000, 2000);
    mt2_app_feed_frame(&app, f, 10);
    CHECK(!mt2_app_tick(&app, 10), "MT disabled t=10: not busy (throttled, <20ms)");
    CHECK(cap.count == 0, "MT disabled t=10: no output yet");
    CHECK(!mt2_app_tick(&app, 20), "MT disabled t=20: not busy");
    CHECK(cap_count_len(&cap, 21) == 0, "MT disabled: no touch report from snapshot");
    CHECK(cap_count_len(&cap, MT2_GONE_LEN) == 1, "MT disabled t=20: GONE heartbeat instead");
    CHECK(cap.data[0][9] == 0x10 && cap.data[0][10] == 0x27, "GONE ts 10000 (0x2710)");

    /* ---- 2) 启用 MT，喂一帧：tick 进入会话 START×2 → ACTIVE ---- */
    cap_reset(&cap);
    app_set_t(&app, 0, 0x02, &on, 1, 30);
    CHECK(mt2_emu_mt_enabled(&app.emu), "F02 enabled at t=30");
    mt2_app_feed_frame(&app, f, 30);
    bool busy = mt2_app_tick(&app, 30);
    CHECK(busy, "t=30 fresh touch: busy");
    CHECK(cap.count == 1 && cap.len[0] == 21, "t=30 first frame 21B (count=%d len=%d)",
          cap.count, cap.len[0]);
    CHECK(cap.data[0][0] == 0x02 && cap.data[0][1] == 0 && cap.data[0][7] == 0x01 &&
          cap.data[0][8] == 0x31 && cap.data[0][11] == 0x88,
          "touch header 02 b=0 ... touching=1 31 ts 88");
    /* 触点 9B @12..20：末字节 id|0x80，槽位 0 → id=5 → 0x85；state 在 u32 的 bit29..31 = START(3) */
    CHECK(cap.data[0][20] == 0x85, "touch block id byte 0x85 (got %02X)", cap.data[0][20]);
    uint32_t v0 = (uint32_t)cap.data[0][12] | ((uint32_t)cap.data[0][13] << 8) |
                  ((uint32_t)cap.data[0][14] << 16) | ((uint32_t)cap.data[0][15] << 24);
    CHECK(((v0 >> 29) & 7) == MT2_GF_START && ((v0 >> 26) & 7) == 2,
          "first block state=START(3) type=2 (got %u/%u)", (v0 >> 29) & 7, (v0 >> 26) & 7);

    cap_reset(&cap);
    busy = mt2_app_tick(&app, 40);
    CHECK(busy, "t=40 still busy");
    CHECK(cap.count == 1 && cap.len[0] == 21, "t=40 second 21B frame (len=%d)", cap.len[0]);
    uint32_t v1 = (uint32_t)cap.data[0][12] | ((uint32_t)cap.data[0][13] << 8) |
                  ((uint32_t)cap.data[0][14] << 16) | ((uint32_t)cap.data[0][15] << 24);
    CHECK(((v1 >> 29) & 7) == MT2_GF_START, "second frame still START (state=%u)", (v1 >> 29) & 7);

    cap_reset(&cap);
    busy = mt2_app_tick(&app, 50);
    CHECK(busy, "t=50 busy");
    CHECK(cap.count == 1 && cap.len[0] == 21, "t=50 third 21B frame");
    uint32_t v2 = (uint32_t)cap.data[0][12] | ((uint32_t)cap.data[0][13] << 8) |
                  ((uint32_t)cap.data[0][14] << 16) | ((uint32_t)cap.data[0][15] << 24);
    CHECK(((v2 >> 29) & 7) == MT2_GF_ACTIVE, "third frame ACTIVE (state=%u)", (v2 >> 29) & 7);

    /* t=530：rx_ms=30 → age=500（≤500 仍 incoming）；t=531 age=501 → 链路失效收尾 */
    cap_reset(&cap);
    busy = mt2_app_tick(&app, 530);
    CHECK(busy && cap_count_len(&cap, 21) == 1, "age=500 still incoming (busy=%d n21=%d)",
          busy ? 1 : 0, cap_count_len(&cap, 21));
    cap_reset(&cap);
    busy = mt2_app_tick(&app, 531);
    CHECK(busy, "t=531 age=501: session-end tick busy (lift begins)");
    CHECK(cap_count_len(&cap, 21) == 1, "timeout end tick emits STOP frame 21B (n21=%d)",
          cap_count_len(&cap, 21));
    {
        uint32_t vs = (uint32_t)cap.data[0][12] | ((uint32_t)cap.data[0][13] << 8) |
                      ((uint32_t)cap.data[0][14] << 16) | ((uint32_t)cap.data[0][15] << 24);
        CHECK(((vs >> 29) & 7) == MT2_GF_STOP, "timeout first lift frame state=STOP(7) (got %u)",
              (vs >> 29) & 7);
    }

    /* 抬手序列（34 帧，约 330ms）期间：仍 busy、无鼠标点击、无 GONE；结束后空闲 */
    int guard = 0, n21 = 0, n12 = 0, n8 = 0, ngone = 0;
    for (int i = 0; i < cap.count; i++) {
        if (cap.len[i] == 21) n21++;
        else if (cap.len[i] == 12) n12++;
        else if (cap.len[i] == 8) n8++;
        else if (cap.len[i] == MT2_GONE_LEN) ngone++;
    }
    uint32_t t = 531;
    while (busy && guard < 200) {
        t += 10;
        cap_reset(&cap);
        busy = mt2_app_tick(&app, t);
        guard++;
        for (int i = 0; i < cap.count; i++) {
            if (cap.len[i] == 21) n21++;
            else if (cap.len[i] == 12) n12++;
            else if (cap.len[i] == 8) n8++;
            else if (cap.len[i] == MT2_GONE_LEN) ngone++;
        }
    }
    CHECK(guard < 200, "timeout lift sequence finishes (ticks=%d t=%u)", guard, t);
    CHECK(n8 == 0, "timeout (>500ms) triggers no tap click (mouse frames=%d)", n8);
    CHECK(ngone == 0, "MT enabled: no GONE during lift/timeout (gone=%d)", ngone);
    CHECK(n21 == 3 && n12 == 31, "lift after timeout: STOP(2)+cleared(1)=3x21B, 31x12B empty (got %d/%d)",
          n21, n12);

    /* 结束后空闲，且 MT 启用中不发心跳 */
    uint32_t t_idle = t;
    cap_reset(&cap);
    busy = mt2_app_tick(&app, t_idle + 10);
    CHECK(!busy, "after lift finished: idle");
    CHECK(cap_count_len(&cap, MT2_GONE_LEN) == 0, "MT enabled: no heartbeat while idle");

    /* ---- 3) 会话中被关闭 MT：残留会话按失效收尾，抬手结束后恢复 GONE 心跳 ---- */
    make_frame1(f, 2, 0, 1200, 1800);
    mt2_app_feed_frame(&app, f, 2000);
    cap_reset(&cap);
    CHECK(mt2_app_tick(&app, 2000), "t=2000 new session after timeout");
    CHECK(cap_count_len(&cap, 21) == 1, "new session emits touch");
    app_set_t(&app, 0, 0x02, &off, 1, 2010);
    CHECK(!mt2_emu_mt_enabled(&app.emu), "F02 off mid-session");

    cap_reset(&cap);
    busy = mt2_app_tick(&app, 2010);
    CHECK(busy, "disable MT mid-session: end tick busy");
    guard = 0;
    int n8b = 0, ngone_b = 0, n21b = 0, n12b = 0;
    for (int i = 0; i < cap.count; i++) {
        if (cap.len[i] == 8) n8b++;
        else if (cap.len[i] == MT2_GONE_LEN) ngone_b++;
        else if (cap.len[i] == 21) n21b++;
        else if (cap.len[i] == 12) n12b++;
    }
    uint32_t tb = 2010;
    while (busy && guard < 200) {
        tb += 10;
        cap_reset(&cap);
        busy = mt2_app_tick(&app, tb);
        guard++;
        for (int i = 0; i < cap.count; i++) {
            if (cap.len[i] == 8) n8b++;
            else if (cap.len[i] == MT2_GONE_LEN) ngone_b++;
            else if (cap.len[i] == 21) n21b++;
            else if (cap.len[i] == 12) n12b++;
        }
    }
    CHECK(guard < 200, "mid-session disable: lift finishes (ticks=%d t=%u)", guard, tb);
    CHECK(n8b == 0, "mid-session disable: no click (mouse=%d)", n8b);
    CHECK(ngone_b == 0, "while lift busy no heartbeat interleaved (gone=%d)", ngone_b);
    CHECK(n21b == 3 && n12b == 31, "mid-session disable lift frames: 3x21B + 31x12B (got %d/%d)",
          n21b, n12b);

    /* 抬手结束后：last_tx 停在最后一帧时刻 tb，再等 20ms 恢复 GONE 心跳 */
    cap_reset(&cap);
    mt2_app_tick(&app, tb + 10);
    CHECK(cap_count_len(&cap, MT2_GONE_LEN) == 0, "tb+10: <20ms since last frame, no GONE yet");
    mt2_app_tick(&app, tb + 20);
    CHECK(cap_count_len(&cap, MT2_GONE_LEN) == 1, "tb+20: heartbeat resumes after lift (n=%d)",
          cap_count_len(&cap, MT2_GONE_LEN));
}

/* ===================================================================== */
/* 6. E1 mode 8：注入 20B 帧字节流（单板回归通道）                          */
/* ===================================================================== */

static void test_app_e1_mode8_inject(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t on = 0x01;
    uint8_t f[MT2_FRAME_LEN], bad[MT2_FRAME_LEN];
    uint8_t cmd[1 + 2 + 20];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);
    app_set_t(&app, 0, 0x02, &on, 1, 30);
    mt2_app_tick(&app, 30);            /* 启用后无心跳 */

    make_frame1(f, 0x21, 0, 1000, 2000);
    cmd[0] = 8;
    memcpy(cmd + 1, f, 20);
    CHECK(app_set_t(&app, 0, 0xE1, cmd, 21, 40) == 0, "E1 mode8 returns 0");
    CHECK(app.rx_frames == 1 && app.rx_bad == 0, "mode8 inject: rx_frames=1 rx_bad=0");
    CHECK(app.snap_valid && app.snap.seq == 0x21 && app.snap.x[0] == 1000 &&
          app.snap.y[0] == 2000 && app.snap_ms == 40, "mode8 inject updates snapshot (ts=40)");
    CHECK(log_has(&app, "REQ inject n=20 ok=1 bad=0"), "mode8 log ok=1 bad=0");
    CHECK(cap.count == 0, "mode8 injection itself emits nothing");

    /* 注入后 tick（age 4ms）→ 触摸报告来自快照 */
    mt2_app_tick(&app, 44);
    CHECK(cap_count_len(&cap, 21) == 1, "tick after inject emits 21B touch (n=%d)",
          cap_count_len(&cap, 21));

    /* 注入坏帧（0xA1 开头 flags 保留位非 0）：ok=0 bad=1，快照不变 */
    memcpy(bad, f, 20);
    bad[0] = 0xA1; bad[2] = 0x02;
    for (int i = 3; i < 20; i++) if (bad[i] == 0xA1) bad[i] = 0x00;
    cmd[0] = 8;
    memcpy(cmd + 1, bad, 20);
    app_set_t(&app, 0, 0xE1, cmd, 21, 50);
    CHECK(app.rx_frames == 1 && app.rx_bad == 1, "mode8 bad: rx_frames=1 rx_bad=1 (rx=%u bad=%u)",
          app.rx_frames, app.rx_bad);
    CHECK(app.snap.seq == 0x21 && app.snap_ms == 40, "mode8 bad leaves snapshot (ts still 40)");
    CHECK(log_has(&app, "REQ inject n=20 ok=0 bad=1"), "mode8 log ok=0 bad=1");

    /* 前导噪声 + 合法帧：噪声被丢弃，帧照收 */
    cmd[0] = 8;
    cmd[1] = 0xFF; cmd[2] = 0x00;
    memcpy(cmd + 3, f, 20);
    app_set_t(&app, 0, 0xE1, cmd, 23, 60);
    CHECK(app.rx_frames == 2 && app.rx_bad == 1, "mode8 noise prefix: still 1 frame accepted");
    CHECK(app.snap_ms == 60, "mode8 noise prefix snapshot ts=60");
    CHECK(log_has(&app, "REQ inject n=22 ok=1 bad=0"), "mode8 noise log n=22 ok=1 bad=0");

    /* 只有 mode 字节：n=0，不发帧、不改计数，仍记一条日志 */
    uint8_t only = 8;
    app_set_t(&app, 0, 0xE1, &only, 1, 70);
    CHECK(app.rx_frames == 2 && app.rx_bad == 1, "mode8 n=0 no change");
    CHECK(log_has(&app, "REQ inject n=0 ok=0 bad=0"), "mode8 n=0 log");

    /* if1 E1 mode 8 同样路由 */
    app_set_t(&app, 1, 0xE1, cmd, 23, 80);
    CHECK(app.rx_frames == 3 && app.rx_bad == 1, "if1 E1 mode8 inject works (rx=%u)", app.rx_frames);
}

/* ===================================================================== */
/* 7. E1 mode 11：8B 鼠标报告（两接口都路由）                               */
/* ===================================================================== */

static void test_app_e1_mode11_mouse8(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t exp[8];
    uint8_t cmd[4];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* if0 E1 {11, buttons=1, dx=16, dy=-16} */
    cmd[0] = 11; cmd[1] = 0x01; cmd[2] = 0x10; cmd[3] = 0xF0;
    app_set(&app, 0, 0xE1, cmd, 4);
    expect_mouse8(exp, 0x01, 16, -16);
    CHECK(cap.count == 1 && cap.len[0] == 8 && memcmp(cap.data[0], exp, 8) == 0,
          "mode11 mouse8 left dx16 dy-16");
    CHECK(log_has(&app, "REQ mouse8 b=01 dx=16 dy=-16"), "mode11 log");

    /* 右键 + dx=-128（int8 最小值经 dy/dx 钳制到 -127） + dy=127 */
    cmd[0] = 11; cmd[1] = 0x02; cmd[2] = 0x80; cmd[3] = 0x7F;
    app_set(&app, 0, 0xE1, cmd, 4);
    expect_mouse8(exp, 0x02, -128, 127);
    CHECK(exp[2] == 0x81, "sanity: -128 clamps to -127 (0x81)");
    CHECK(cap.count == 2 && cap.len[1] == 8 && memcmp(cap.data[1], exp, 8) == 0,
          "mode11 mouse8 right dx clamped dy127");

    /* if1 E1 同样路由（Actuator 接口命令） */
    cmd[0] = 11; cmd[1] = 0x00; cmd[2] = 0x05; cmd[3] = 0xFB;
    app_set(&app, 1, 0xE1, cmd, 4);
    expect_mouse8(exp, 0x00, 5, -5);
    CHECK(cap.count == 3 && cap.len[2] == 8 && memcmp(cap.data[2], exp, 8) == 0,
          "if1 E1 mode11 routes");

    /* len=1（只有 mode）：默认 buttons/dx/dy=0 仍发一帧零鼠标报告 */
    cmd[0] = 11;
    app_set(&app, 0, 0xE1, cmd, 1);
    expect_mouse8(exp, 0, 0, 0);
    CHECK(cap.count == 4 && cap.len[3] == 8 && memcmp(cap.data[3], exp, 8) == 0,
          "mode11 only-mode byte sends zero mouse8");

    /* 无 emit 回调也不崩溃 */
    mt2_app_t app2;
    mt2_app_init(&app2, NULL, NULL);
    app_set(&app2, 0, 0xE1, cmd, 1);
    CHECK(true, "mode11 NULL emit no crash");
}

/* ===================================================================== */
/* 8. E1 mode 9/10/1/2/3..6 与其他未知 mode                               */
/* ===================================================================== */

static void test_app_e1_other_modes(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t cmd[4];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);
    uint32_t rx0 = app.rx_frames;

    /* mode 9：内建自检，日志 SELFTEST ok，不改变帧计数/快照 */
    cmd[0] = 9;
    CHECK(app_set(&app, 0, 0xE1, cmd, 1) == 0, "mode9 returns 0");
    CHECK(log_has(&app, "SELFTEST ok"), "mode9 log SELFTEST ok");
    CHECK(app.rx_frames == rx0 && !app.snap_valid, "mode9 no frame side effect");
    /* if1 E1 mode9 同样自检 */
    app.log_len = 0; app.log[0] = '\0';
    app_set(&app, 1, 0xE1, cmd, 1);
    CHECK(log_has(&app, "SELFTEST ok"), "if1 mode9 selftest");

    /* mode 10：三指拖移开关 */
    CHECK(!mt2_emu_drag3_enabled(&app.emu), "drag3 default off");
    cmd[0] = 10; cmd[1] = 1;
    app_set(&app, 0, 0xE1, cmd, 2);
    CHECK(mt2_emu_drag3_enabled(&app.emu), "mode10 1 -> drag3 on");
    CHECK(log_has(&app, "REQ drag3=1"), "log drag3=1");
    cmd[0] = 10; cmd[1] = 0;
    app_set(&app, 0, 0xE1, cmd, 2);
    CHECK(!mt2_emu_drag3_enabled(&app.emu), "mode10 0 -> drag3 off");
    cmd[0] = 10; cmd[1] = 5;
    app_set(&app, 0, 0xE1, cmd, 2);
    CHECK(mt2_emu_drag3_enabled(&app.emu), "mode10 nonzero -> drag3 on");
    cmd[0] = 10;                 /* 缺第 2 字节 → 视为关闭 */
    app_set(&app, 0, 0xE1, cmd, 1);
    CHECK(!mt2_emu_drag3_enabled(&app.emu), "mode10 len1 -> drag3 off");
    CHECK(log_has(&app, "REQ drag3=0"), "log drag3=0");
    /* if1 E1 mode10 同样路由 */
    cmd[0] = 10; cmd[1] = 1;
    app_set(&app, 1, 0xE1, cmd, 2);
    CHECK(mt2_emu_drag3_enabled(&app.emu), "if1 mode10 routes");

    /* mode 1/2：记录 reboot_req（平台可自行决定重启/进下载），日志 */
    cmd[0] = 1;
    app_set(&app, 0, 0xE1, cmd, 1);
    CHECK(app.reboot_req == 1 && log_has(&app, "REQ reboot mode=1"), "mode1 reboot_req=1");
    cmd[0] = 2;
    app_set(&app, 0, 0xE1, cmd, 1);
    CHECK(app.reboot_req == 2 && log_has(&app, "REQ reboot mode=2"), "mode2 reboot_req=2");

    /* mode 3..6：阶段一 BOOT 演示手势，阶段二不移植 → 忽略，不改 reboot_req */
    uint8_t before_reboot = app.reboot_req;
    for (int m = 3; m <= 6; m++) {
        cmd[0] = (uint8_t)m;
        app_set(&app, 0, 0xE1, cmd, 1);
        CHECK(app.reboot_req == before_reboot, "mode %d ignored (reboot_req unchanged)", m);
        char want[32];
        snprintf(want, sizeof(want), "REQ mode %d ignored", m);
        CHECK(log_has(&app, want), "log mode %d ignored", m);
    }
    /* 其他未知 mode（0、7、12、255）同样忽略 */
    const uint8_t unknown[] = { 0, 7, 12, 255 };
    for (size_t i = 0; i < sizeof(unknown); i++) {
        cmd[0] = unknown[i];
        app_set(&app, 0, 0xE1, cmd, 1);
    }
    CHECK(app.reboot_req == before_reboot, "unknown modes ignored");
    CHECK(log_has(&app, "REQ mode 255 ignored"), "log mode 255 ignored");
    CHECK(cap.count == 0, "no HID emit from mode 1/2/3..6/9/10");
}

/* ===================================================================== */
/* 9. if1 F21..F24 Actuator 回显 + FEF/FEE 日志偏移                          */
/* ===================================================================== */

static void test_app_actuator_and_log(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t buf[128];
    uint8_t d[24];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* F21：16B 写入 → 回读 16B 一致 */
    for (int i = 0; i < 16; i++) d[i] = (uint8_t)(0x10 + i);
    CHECK(app_set(&app, 1, 0x21, d, 16) == 0, "SET if1 F21 16B");
    int n = app_get(&app, 1, 0x21, buf, 64);
    CHECK(n == 16 && memcmp(buf, d, 16) == 0, "GET if1 F21 echoes 16B (n=%d)", n);
    CHECK(log_has(&app, "ACT SET F21 n=16"), "log ACT SET F21");
    /* 回读截断 */
    n = app_get(&app, 1, 0x21, buf, 4);
    CHECK(n == 4 && memcmp(buf, d, 4) == 0, "GET F21 truncated reqlen=4");

    /* F22：写入 20B → 只存前 16B，len=16；回读 16B */
    for (int i = 0; i < 20; i++) d[i] = (uint8_t)(0xA0 + i);
    app_set(&app, 1, 0x22, d, 20);
    CHECK(app.actuator_len[1] == 16, "F22 stores 16 of 20 (len=%u)", app.actuator_len[1]);
    n = app_get(&app, 1, 0x22, buf, 64);
    CHECK(n == 16 && memcmp(buf, d, 16) == 0, "GET F22 16B prefix (n=%d)", n);
    CHECK(log_has(&app, "ACT SET F22 n=20"), "log ACT SET F22 n=20 (raw len)");

    /* F23：重复 SET 覆盖并清零旧内容（先长后短） */
    memset(d, 0x5A, 16);
    app_set(&app, 1, 0x23, d, 16);
    uint8_t shortd[3] = { 0x11, 0x22, 0x33 };
    app_set(&app, 1, 0x23, shortd, 3);
    n = app_get(&app, 1, 0x23, buf, 64);
    CHECK(n == 3 && buf[0] == 0x11 && buf[1] == 0x22 && buf[2] == 0x33 &&
          buf[3] == 0xEE, "F23 re-SET short: only 3B visible, old tail cleared (n=%d)", n);

    /* F23 len=0：清空 */
    app_set(&app, 1, 0x23, NULL, 0);
    CHECK(app.actuator_len[2] == 0 && app_get(&app, 1, 0x23, buf, 64) == 0, "F23 len0 clears");
    /* F24：未写 → 0；写入 1B → 1B */
    CHECK(app_get(&app, 1, 0x24, buf, 64) == 0, "F24 empty");
    shortd[0] = 0x7E;
    app_set(&app, 1, 0x24, shortd, 1);
    CHECK(app_get(&app, 1, 0x24, buf, 64) == 1 && buf[0] == 0x7E, "F24 1B echo");

    /* if0 F21..F24：SET 忽略（不触碰 if1 数据） */
    uint8_t junk[4] = { 1, 2, 3, 4 };
    app_set(&app, 0, 0x21, junk, 4);
    CHECK(app.actuator_len[0] == 16 && app.actuator[0][0] == 0x10,
          "if0 F21 SET ignored (if1 F21 intact)");

    /* ---- 0xEF 日志读偏移 + 0xEE 读取 ---- */
    /* 清空日志，生成确定内容 */
    app.log_len = 0;
    app.log[0] = '\0';
    app.log_off = 0;
    /* 每条 "REQ drag3=1\n" 12 字节；调用 10 次 = 120 字节 */
    uint8_t cmd10[2] = { 10, 1 };
    for (int i = 0; i < 10; i++) app_set(&app, 0, 0xE1, cmd10, 2);
    CHECK(app.log_len == 120, "log_len 120 after 10 drag3 logs (len=%u)", app.log_len);
    CHECK(strncmp(app.log, "REQ drag3=1\n", 12) == 0, "log line format");

    uint8_t ef0[2] = { 0, 0 };
    app_set(&app, 0, 0xEF, ef0, 2);
    CHECK(app.log_off == 0, "FEF {0,0} -> off 0");
    n = app_get(&app, 0, 0xEE, buf, 80);
    CHECK(n == 60 && memcmp(buf, app.log, 60) == 0, "FEE reads log[0..60) (n=%d)", n);

    /* 2B 偏移 {60,0} → 从 60 读 60 字节（正好都在日志内） */
    uint8_t ef60[2] = { 60, 0 };
    app_set(&app, 0, 0xEF, ef60, 2);
    CHECK(app.log_off == 60, "FEF {60,0} -> off 60");
    n = app_get(&app, 0, 0xEE, buf, 80);
    CHECK(n == 60 && memcmp(buf, app.log + 60, 60) == 0, "FEE from off 60: 60 real bytes");

    /* 偏移 70 → 50 字节真实内容 + 10 字节 0 填充 */
    uint8_t ef70[2] = { 70, 0 };
    app_set(&app, 0, 0xEF, ef70, 2);
    CHECK(app.log_off == 70, "FEF {70,0} -> off 70");
    n = app_get(&app, 0, 0xEE, buf, 80);
    CHECK(n == 60 && memcmp(buf, app.log + 70, 50) == 0 && buf[50] == 0 && buf[59] == 0,
          "FEE from off 70: 50 real bytes + 10 zero pad");

    /* 1B 偏移：{11} → off 11 */
    uint8_t ef11 = 11;
    app_set(&app, 0, 0xEF, &ef11, 1);
    CHECK(app.log_off == 11, "FEF 1B {11} -> off 11");
    n = app_get(&app, 0, 0xEE, buf, 80);
    CHECK(n == 60 && memcmp(buf, app.log + 11, 60) == 0, "FEE from off 11");

    /* 高位偏移（> log_len）：全 0 填充，不越界 */
    uint8_t efbig[2] = { 0x00, 0x04 };   /* 1024 */
    app_set(&app, 0, 0xEF, efbig, 2);
    CHECK(app.log_off == 1024, "FEF 0x0400 -> off 1024");
    n = app_get(&app, 0, 0xEE, buf, 20);
    CHECK(n == 20, "FEE with off beyond log returns 20 (n=%d)", n);
    bool allzero = true;
    for (int i = 0; i < 20; i++) if (buf[i] != 0) allzero = false;
    CHECK(allzero, "FEE beyond log zero-filled");

    /* FEE reqlen 上限 60 */
    app_set(&app, 0, 0xEF, ef0, 2);
    n = app_get(&app, 0, 0xEE, buf, 100);
    CHECK(n == 60, "FEE reqlen 100 capped at 60 (n=%d)", n);

    /* if1 也有 FEF/FEE：SET if1 FEF {0,1} → off 256；if1 FEE 读到 0 填充 */
    uint8_t ef1b[2] = { 0x00, 0x01 };
    app_set(&app, 1, 0xEF, ef1b, 2);
    CHECK(app.log_off == 256, "if1 FEF sets shared offset 256");
    n = app_get(&app, 1, 0xEE, buf, 20);
    CHECK(n == 20 && buf[0] == 0 && buf[19] == 0, "if1 FEE at off 256 zero-filled");
    app_set(&app, 1, 0xEF, ef0, 2);
    n = app_get(&app, 1, 0xEE, buf, 80);
    CHECK(n == 60 && memcmp(buf, app.log, 60) == 0, "if1 FEE reads log from 0");

    /* FEF len=0：偏移置 0 */
    app_set(&app, 0, 0xEF, ef60, 2);
    CHECK(app.log_off == 60, "off 60 again");
    app_set(&app, 0, 0xEF, NULL, 0);
    CHECK(app.log_off == 0, "FEF len0 -> off 0");

    /* 未知 Feature SET：忽略，返回 0，记日志，无副作用 */
    uint32_t rx0 = app.rx_frames;
    uint16_t log0 = app.log_len;
    CHECK(app_set(&app, 0, 0x33, junk, 4) == 0, "unknown SET if0 F33 returns 0");
    CHECK(app_set(&app, 1, 0x33, junk, 4) == 0, "unknown SET if1 F33 returns 0");
    CHECK(app_set(&app, 2, 0x00, junk, 4) == 0, "unknown SET iface2 returns 0");
    CHECK(app.rx_frames == rx0 && app.log_len > log0, "unknown SET only logs");
    CHECK(log_has(&app, "SET ignored if0 rid=33 n=4"), "log SET ignored if0");
    CHECK(log_has(&app, "SET ignored if2 rid=00 n=4"), "log SET ignored if2");
}

/* ===================================================================== */
/* 10. 卸载 / 总线复位：mt2_app_reset 回到冷启动态、保留日志与 ts           */
/* ===================================================================== */

static void test_app_reset(void)
{
    mt2_app_t app;
    cap_t cap;
    uint8_t buf[64];
    uint8_t on = 0x01;
    uint8_t f[MT2_FRAME_LEN];
    uint8_t d[16];

    cap_reset(&cap);
    mt2_app_init(&app, cap_emit, &cap);

    /* 把状态搅乱：启用 MT、喂帧、发日志、改 F01/F99/actuator/EF/drag3/reboot */
    app_set(&app, 0, 0x02, &on, 1);
    make_frame1(f, 7, 1, 1200, 2400);
    mt2_app_feed_frame(&app, f, 100);
    mt2_app_tick(&app, 100);
    for (int i = 0; i < 16; i++) d[i] = (uint8_t)(0x40 + i);
    app_set(&app, 1, 0x21, d, 16);
    uint8_t f99[2] = { 0x98, 0x3A };
    app_set(&app, 0, 0x99, f99, 2);
    uint8_t f01raw[4] = { 0xAB, 0xCD, 0xEF, 0x01 };
    app_set(&app, 0, 0x01, f01raw, 4);
    uint8_t ef7[2] = { 7, 0 };
    app_set(&app, 0, 0xEF, ef7, 2);
    uint8_t mode10[2] = { 10, 1 };
    app_set(&app, 0, 0xE1, mode10, 2);
    uint8_t mode1[1] = { 1 };
    app_set(&app, 0, 0xE1, mode1, 1);
    /* 让 parser 里留半帧（喂 3 字节 0xA1 xx xx） */
    uint8_t half[3] = { 0xA1, 0x01, 0x00 };
    mt2_app_feed_bytes(&app, half, 3, 110);

    uint16_t ts_before = mt2_emu_ts(&app.emu);
    uint32_t rx_before = app.rx_frames;
    uint32_t bad_before = app.rx_bad;
    uint16_t log_before = app.log_len;

    mt2_app_reset(&app);

    /* 1) 状态归零 */
    CHECK(!mt2_emu_mt_enabled(&app.emu), "reset: MT disabled");
    /* 2) 快照 / 解析器清空 */
    CHECK(!app.snap_valid && app.snap.nf == 0 && app.snap_ms == 0, "reset: snapshot cleared");
    CHECK(app.parser.len == 0 && app.parser.rx_count == 0 && app.parser.bad_count == 0,
          "reset: parser cleared");
    /* 3) Feature 默认态恢复 */
    CHECK(app.feat01[0] == 0x99 && app.feat01[1] == 0x00 &&
          app.feat01[2] == 0x02 && app.feat01[3] == 0x00, "reset: F01 default");
    CHECK(app.feat99[0] == 0 && app.feat99[1] == 0, "reset: F99 cleared");
    bool act_clear = true;
    for (int i = 0; i < 4; i++) if (app.actuator_len[i] != 0) act_clear = false;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 16; j++) if (app.actuator[i][j] != 0) act_clear = false;
    CHECK(act_clear, "reset: actuator storage cleared");
    /* 阶段一卸载只清 s_d3 状态（armed/active/累积），不清拖移开关本身 → 开关保持 */
    CHECK(mt2_emu_drag3_enabled(&app.emu), "reset: drag3 enable flag preserved (stage-1)");
    CHECK(!app.emu.d3.armed && !app.emu.d3.active && app.emu.d3.frames == 0,
          "reset: drag3 state cleared");
    CHECK(app.log_off == 0, "reset: log offset 0");
    CHECK(app.reboot_req == 0, "reset: reboot_req 0");
    /* 4) 保留：ts、日志、累计计数 */
    CHECK(mt2_emu_ts(&app.emu) == ts_before, "reset keeps ts (%u)", mt2_emu_ts(&app.emu));
    CHECK(app.log_len == log_before && log_has(&app, "REQ reboot mode=1"), "reset keeps log");
    CHECK(app.rx_frames == rx_before && app.rx_bad == bad_before, "reset keeps rx counters");

    /* 5) GET 反映默认态 */
    int n = app_get(&app, 0, 0x01, buf, 64);
    CHECK(n == 4 && buf[0] == 0x99 && buf[2] == 0x02, "GET F01 default after reset");
    n = app_get(&app, 0, 0x02, buf, 64);
    CHECK(n == 1 && buf[0] == 0x00, "GET F02 = 0 after reset");
    n = app_get(&app, 0, 0x99, buf, 64);
    CHECK(n == 2 && buf[0] == 0 && buf[1] == 0, "GET F99 = 0 after reset");
    n = app_get(&app, 1, 0x21, buf, 64);
    CHECK(n == 0, "GET F21 empty after reset (n=%d)", n);

    /* 6) 重新握手：心跳恢复（ts 接着走），F02 再启用后可工作 */
    cap_reset(&cap);
    mt2_app_tick(&app, 1000);          /* last_tx 早已过去 → 发 GONE */
    CHECK(cap_count_len(&cap, MT2_GONE_LEN) == 1, "reset: heartbeat resumes");
    CHECK(cap.data[0][9] == (uint8_t)(ts_before & 0xFF) &&
          cap.data[0][10] == (uint8_t)(ts_before >> 8), "reset: GONE ts continues from kept ts");

    app_set(&app, 0, 0x02, &on, 1);
    CHECK(mt2_emu_mt_enabled(&app.emu), "re-handshake F02 on");
    cap_reset(&cap);
    uint8_t f2[MT2_FRAME_LEN];
    make_frame1(f2, 9, 0, 2000, 2000);
    mt2_app_feed_frame(&app, f2, 2000);
    CHECK(mt2_app_tick(&app, 2000), "after reset + F02: touch session works again");
    CHECK(cap_count_len(&cap, 21) == 1, "after reset + F02: emits 21B touch");
}

/* 异常断开/换挡只取消当前输入，USB 保持挂载，无需重发 F02。 */
static void test_app_cancel_input(void)
{
    mt2_app_t a;
    cap_t cap;
    uint8_t f[MT2_FRAME_LEN];
    uint16_t x[5] = {1000, 1500, 2000}, y[5] = {2000, 2000, 2000};
    uint8_t up[8];
    expect_mouse8(up, 0, 0, 0);
    cap_reset(&cap);
    mt2_app_init(&a, cap_emit, &cap);
    app_set_t(&a, 0, 0x02, (uint8_t[]){1}, 1, 10);
    app_set(&a, 0, 0x01, (uint8_t[]){0xDB}, 1);
    app_set(&a, 0, 0x99, (uint8_t[]){0x98, 0x3A}, 2);
    app_set(&a, 1, 0x21, (uint8_t[]){0x25}, 1);
    app_set(&a, 1, 0xE1, (uint8_t[]){10, 1}, 2);
    app_set(&a, 0, 0xEF, (uint8_t[]){7}, 1);
    const uint16_t log_len = a.log_len;

    /* 两指与机械键处于按下状态，接到下一条数据的前半帧后掉线。 */
    mt2_pack_frame(1, 1, 3, 3, x, y, f);
    CHECK(mt2_app_feed_bytes(&a, f, sizeof(f), 20) == 1, "feed two fingers");
    CHECK(mt2_app_tick(&a, 20) && cap.data[0][1] == 1, "mechanical button down");
    mt2_app_feed_bytes(&a, f, 10, 30);
    CHECK(a.parser.len == 10, "partial frame pending");
    cap_reset(&cap);
    uint16_t ts = a.emu.ts;
    mt2_app_cancel_input(&a, 50);
    CHECK(cap.count == 2 && cap.len[0] == 30 && cap.data[0][1] == 0 &&
          (cap.data[0][15] >> 5) == MT2_GF_STOP && (cap.data[0][24] >> 5) == MT2_GF_STOP,
          "cancel releases both fingers and mechanical button without right click");
    CHECK(cap.len[1] == 12 && !cap.data[1][1] && !cap.data[1][7], "immediate neutral touch");
    CHECK(a.emu.ts != ts && a.emu.last_tx_ms == 50, "report clock continues");
    CHECK(!a.snap_valid && !a.snap.nf && !a.snap_ms && !a.parser.len, "cancel clears snapshot and partial frame");
    CHECK(a.rx_frames == 1 && a.parser.rx_count == 1 && !a.rx_bad, "cancel retains counts");
    CHECK(a.emu.mt_enabled && a.emu.mt_enabled_at_ms == 10 && a.emu.drag3_enabled,
          "cancel keeps F02 and drag3 setting");
    CHECK(a.feat01[0] == 0xDB && a.feat99[1] == 0x3A && a.actuator_len[0] == 1 &&
          a.actuator[0][0] == 0x25 && a.log_len == log_len && a.log_off == 7,
          "cancel keeps feature storage and log cursor");
    CHECK(!mt2_app_feed_bytes(&a, f + 10, 10, 50) && !a.snap_valid, "old packet tail is discarded");
    mt2_app_cancel_input(&a, 50);
    CHECK(!mt2_app_tick(&a, 50) && !mt2_app_tick(&a, 600) && cap.count == 2,
          "cancel is idempotent, no stale tap, lift or heartbeat");

    /* 在正常单指轻点按下的 45ms 窗口切换，立刻松键并终止抬手尾帧。 */
    make_frame1(f, 2, 0, 1200, 1600);
    mt2_app_feed_frame(&a, f, 610);
    CHECK(mt2_app_tick(&a, 610) && (cap.data[2][15] >> 5) == MT2_GF_START,
          "new touch starts without new handshake");
    mt2_pack_frame(3, 0, 0, 0, NULL, NULL, f);
    mt2_app_feed_frame(&a, f, 630);
    mt2_app_tick(&a, 630);
    CHECK(a.emu.tap_stage && a.emu.lift.active && cap.data[cap.count - 1][1] == 1,
          "normal lift starts tap");
    cap_reset(&cap);
    mt2_app_cancel_input(&a, 635);
    CHECK(cap.count == 2 && cap.len[0] == 8 && !memcmp(cap.data[0], up, 8) &&
          cap.len[1] == 12, "cancel releases tap now and terminates lift");
    CHECK(!a.emu.tap_stage && !a.emu.lift.active && !mt2_app_tick(&a, 700) && cap.count == 2,
          "cancelled tap has no delayed release");

    /* 三指拖移的鼠标按下也必须在切换前释放。 */
    mt2_pack_frame(4, 0, 7, 7, x, y, f);
    mt2_app_feed_frame(&a, f, 710);
    mt2_app_tick(&a, 710);
    for (int i = 0; i < 3; i++) x[i] += 30;
    mt2_pack_frame(5, 0, 7, 0, x, y, f);
    mt2_app_feed_frame(&a, f, 720);
    mt2_app_tick(&a, 720);
    CHECK(a.emu.d3.active && a.emu.mouse_buttons == 1, "drag active");
    cap_reset(&cap);
    mt2_app_cancel_input(&a, 721);
    CHECK(cap.count == 1 && cap.len[0] == 8 && !memcmp(cap.data[0], up, 8), "drag released");
    CHECK(!a.emu.d3.active && !a.emu.d3.armed && !a.emu.session && a.emu.drag3_enabled,
          "cancel clears drag state and retains drag setting");
    /* E1 直接鼠标注入不依赖触摸会话。 */
    app_set_t(&a, 1, 0xE1, (uint8_t[]){11, 2}, 2, 730);
    cap_reset(&cap);
    mt2_app_cancel_input(&a, 731);
    CHECK(cap.count == 1 && cap.len[0] == 8 && !memcmp(cap.data[0], up, 8),
          "cancel releases E1 injected mouse");
}

int main(void)
{
    test_app_defaults_get();
    test_app_f01_set_forms();
    test_app_f02_heartbeat();
    test_app_feed_frame_and_bytes();
    test_app_tick_session();
    test_app_e1_mode8_inject();
    test_app_e1_mode11_mouse8();
    test_app_e1_other_modes();
    test_app_actuator_and_log();
    test_app_reset();
    test_app_cancel_input();
    printf("mt2_app_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
