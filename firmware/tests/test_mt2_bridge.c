/*
 * 阶段二 状态→20B 帧→设备应用 桥接离线自测：
 *   common/mt2_bridge.c  10ms 组帧、空帧保 seq、按键 2-tick 去抖、new 位、断线重连、
 *                        与 mt2_app/mt2_emu 串起来的端到端手势输出。
 * 运行：tests/run_host_tests.sh（第 6 个用例）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "mt2_bridge.h"

static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------- 捕获 HID 输出 ---------------- */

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

static int cap_len_count(const cap_t *c, int len)
{
    int n = 0;
    for (int i = 0; i < c->count; i++) if (c->len[i] == len) n++;
    return n;
}

/* ---------------- 帧/块解码 ---------------- */

static uint8_t f_present(const uint8_t f[MT2_FRAME_LEN]) { return (uint8_t)(f[3] & 0x1F); }
static uint8_t f_new(const uint8_t f[MT2_FRAME_LEN])     { return (uint8_t)(f[4] & 0x1F); }
static uint8_t f_button(const uint8_t f[MT2_FRAME_LEN])  { return f[2]; }

static void f_xy(const uint8_t f[MT2_FRAME_LEN], int slot, int *x, int *y)
{
    const uint8_t *q = f + 5 + 3 * slot;
    *x = (int)(q[0] | ((q[1] & 0x0F) << 8));
    *y = (int)(((q[1] >> 4) & 0x0F) | (q[2] << 4));
}

static int16_t sign13(uint32_t v)
{
    v &= 0x1FFF;
    return (int16_t)((v & 0x1000) ? (int32_t)(v | 0xFFFFE000u) : (int32_t)v);
}

/* 解 21B 触摸报告的首个触点块 */
static void touch0_decode(const uint8_t *w, int16_t *x, int16_t *y,
                          uint8_t *type, uint8_t *state, uint8_t *idbyte)
{
    uint32_t v = (uint32_t)w[12] | ((uint32_t)w[13] << 8) |
                 ((uint32_t)w[14] << 16) | ((uint32_t)w[15] << 24);
    *x = sign13(v & 0x1FFF);
    *y = sign13((v >> 13) & 0x1FFF);
    *type = (uint8_t)((v >> 26) & 7);
    *state = (uint8_t)((v >> 29) & 7);
    *idbyte = w[20];
}

static mt2_touch_state_t mk_state(int nf, uint8_t present, uint8_t button,
                                  const uint16_t *xs, const uint16_t *ys)
{
    mt2_touch_state_t st;
    memset(&st, 0, sizeof(st));
    st.fingers = (uint8_t)nf;
    st.present = present;
    st.button = button;
    for (int i = 0; i < 5 && xs && ys; i++) { st.x[i] = xs[i]; st.y[i] = ys[i]; }
    return st;
}

/* ===================================================================== */
/* 1. 未连接：持续空帧、seq 连续、喂给 app                               */
/* ===================================================================== */

static void test_bridge_idle_frames(void)
{
    mt2_bridge_t b;
    mt2_app_t app;
    cap_t cap;
    uint8_t f[MT2_FRAME_LEN];

    memset(&cap, 0, sizeof(cap));
    mt2_app_init(&app, cap_emit, &cap);
    mt2_bridge_init(&b);
    CHECK(!b.connected && b.frames == 0 && b.tx.seq == 0, "bridge init zero");

    CHECK(mt2_bridge_tick(&b, &app, 100, f), "idle tick feeds app");
    CHECK(f[0] == MT2_FRAME_MAGIC && f[1] == 0 && f_button(f) == 0 &&
          f_present(f) == 0 && f_new(f) == 0, "idle frame seq0 empty");
    CHECK(b.frames == 1 && app.rx_frames == 1 && app.rx_bad == 0, "idle fed (rx=%u)", app.rx_frames);
    CHECK(app.snap_valid && app.snap.nf == 0 && app.snap_ms == 100, "app snapshot nf=0 ts=100");

    CHECK(mt2_bridge_tick(&b, &app, 110, f), "idle tick 2");
    CHECK(f[1] == 1 && b.frames == 2 && app.rx_frames == 2, "seq 1 next tick");

    /* out_frame 可空、app 可空（仍生成并计帧） */
    CHECK(!mt2_bridge_tick(&b, NULL, 120, f) && f[1] == 2 && b.frames == 3, "NULL app still builds frame");
    CHECK(mt2_bridge_tick(&b, &app, 130, NULL) && app.rx_frames == 3, "NULL out_frame ok");
    CHECK(mt2_bridge_tick(&b, &app, 140, f) && f[1] == 4 && app.rx_frames == 4, "seq continues after skipped");
    CHECK(!mt2_bridge_tick(NULL, &app, 150, f), "NULL bridge -> false");
    CHECK(app.rx_frames == 4, "NULL bridge does not feed app");
}

/* ===================================================================== */
/* 2. 连接态：present/new/坐标/按键去抖/断线重连                            */
/* ===================================================================== */

static void test_bridge_frames_and_debounce(void)
{
    mt2_bridge_t b;
    uint8_t f[MT2_FRAME_LEN];
    uint16_t xs[5] = { 2000, 0, 0, 0, 0 };
    uint16_t ys[5] = { 2000, 0, 0, 0, 0 };
    mt2_touch_state_t st = mk_state(1, 0x01, 0, xs, ys);
    int x, y;

    mt2_bridge_init(&b);
    mt2_bridge_update(&b, &st);
    CHECK(b.connected && memcmp(&b.latest, &st, sizeof(st)) == 0, "update stores state");

    /* 首帧：present=1 new=1（app 传 NULL：只生成帧不计入 app） */
    CHECK(!mt2_bridge_tick(&b, NULL, 200, f), "tick connected with NULL app returns false");
    CHECK(b.frames == 1, "frame counted even with NULL app");
    CHECK(f_present(f) == 0x01 && f_new(f) == 0x01 && f_button(f) == 0, "first frame new=1");
    f_xy(f, 0, &x, &y);
    CHECK(x == 2000 && y == 2000, "coords packed raw 2000,2000 (got %d,%d)", x, y);

    /* 第二帧：new=0 */
    mt2_bridge_tick(&b, NULL, 210, f);
    CHECK(f_present(f) == 0x01 && f_new(f) == 0, "second frame new=0");

    /* 按键去抖 2 tick：按下第一 tick 仍 0，第二 tick 变 1 */
    st.button = 1;
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, NULL, 220, f);
    CHECK(f_button(f) == 0, "button press tick1 debounced (still 0)");
    mt2_bridge_tick(&b, NULL, 230, f);
    CHECK(f_button(f) == 1, "button press tick2 -> 1");
    mt2_bridge_tick(&b, NULL, 240, f);
    CHECK(f_button(f) == 1, "button held stays 1");
    st.button = 0;
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, NULL, 250, f);
    CHECK(f_button(f) == 1, "button release tick1 still 1");
    mt2_bridge_tick(&b, NULL, 260, f);
    CHECK(f_button(f) == 0, "button release tick2 -> 0");

    /* 新增第二指：present=3 new=2（bit1） */
    st = mk_state(2, 0x03, 0, xs, ys);
    st.x[1] = 3000; st.y[1] = 1000;
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, NULL, 270, f);
    CHECK(f_present(f) == 0x03 && f_new(f) == 0x02, "second finger new=0x02 (got p=%02X n=%02X)",
          f_present(f), f_new(f));
    f_xy(f, 1, &x, &y);
    CHECK(x == 3000 && y == 1000, "second finger coords (got %d,%d)", x, y);
    mt2_bridge_tick(&b, NULL, 280, f);
    CHECK(f_present(f) == 0x03 && f_new(f) == 0, "steady 2 fingers new=0");

    /* 移动第一指：present 不变、new=0、坐标更新 */
    st.x[0] = 2500;
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, NULL, 290, f);
    CHECK(f_present(f) == 0x03 && f_new(f) == 0, "move: new stays 0");
    f_xy(f, 0, &x, &y);
    CHECK(x == 2500 && y == 2000, "moved x packed (got %d,%d)", x, y);

    /* 断线：空帧、清 latest、seq 继续 */
    uint8_t seq_before = b.tx.seq;
    mt2_bridge_disconnect(&b);
    CHECK(!b.connected && b.latest.present == 0 && b.latest.fingers == 0, "disconnect clears latest");
    mt2_bridge_tick(&b, NULL, 300, f);
    CHECK(f[0] == MT2_FRAME_MAGIC && f[1] == seq_before && f_present(f) == 0 && f_new(f) == 0 &&
          f_button(f) == 0, "disconnect tick emits empty frame seq=%u", seq_before);

    /* 重连：last_present 已归零 → 重新落指 new=present */
    st = mk_state(2, 0x03, 1, xs, ys);
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, NULL, 310, f);
    CHECK(f_present(f) == 0x03 && f_new(f) == 0x03, "reconnect new=present (got n=%02X)", f_new(f));
    CHECK(f_button(f) == 0, "reconnect button also re-debounced (tick1=0)");
    mt2_bridge_tick(&b, NULL, 320, f);
    CHECK(f_button(f) == 1 && f_new(f) == 0, "reconnect tick2 button=1");

    /* update(NULL) 等价断线 */
    mt2_bridge_update(&b, NULL);
    CHECK(!b.connected, "update(NULL) disconnects");
    mt2_bridge_update(NULL, &st);
    mt2_bridge_disconnect(NULL);
    mt2_bridge_init(NULL);
    CHECK(true, "NULL guards no crash");
}

/* ===================================================================== */
/* 3. 端到端：Host 状态 → 桥接帧 → mt2_app → mt2_emu → HID 报告             */
/* ===================================================================== */

static void test_bridge_end_to_end(void)
{
    mt2_app_t app;
    mt2_bridge_t b;
    cap_t cap;
    uint8_t f[MT2_FRAME_LEN];
    uint8_t on = 0x01, off = 0x00;
    uint16_t xs[5] = { 2000, 0, 0, 0, 0 };
    uint16_t ys[5] = { 2000, 0, 0, 0, 0 };
    mt2_touch_state_t st = mk_state(1, 0x01, 0, xs, ys);

    memset(&cap, 0, sizeof(cap));
    mt2_app_init(&app, cap_emit, &cap);
    mt2_bridge_init(&b);
    CHECK(mt2_app_feature_set(&app, 0, 0x02, &on, 1, 90) == 0, "F02 MT on before pipeline");

    /* 10ms 主循环：桥接帧 → app_tick */
    uint32_t t = 100;
    mt2_bridge_update(&b, &st);
    for (int i = 0; i < 4; i++) {
        CHECK(mt2_bridge_tick(&b, &app, t, f), "bridge tick t=%u", t);
        CHECK(mt2_app_tick(&app, t), "app tick busy t=%u", t);
        t += 10;
    }
    CHECK(cap.count == 4, "4 ticks -> 4 touch reports (count=%d)", cap.count);
    CHECK(cap_len_count(&cap, 21) == 4, "all 21B 1-finger touch (n21=%d)", cap_len_count(&cap, 21));
    int16_t x, y;
    uint8_t type, state, idb;
    touch0_decode(cap.data[0], &x, &y, &type, &state, &idb);
    CHECK(state == MT2_GF_START && type == 2 && idb == 0x85,
          "report#1 START state=3 type=2 id=0x85 (got state=%u type=%u id=%02X)", state, type, idb);
    CHECK(x == -38 && y == 38, "2000,2000 maps to (-38,38) in trackpad coords (got %d,%d)", x, y);
    touch0_decode(cap.data[1], &x, &y, &type, &state, &idb);
    CHECK(state == MT2_GF_START, "report#2 START (got %u)", state);
    touch0_decode(cap.data[2], &x, &y, &type, &state, &idb);
    CHECK(state == MT2_GF_ACTIVE, "report#3 ACTIVE (got %u)", state);
    touch0_decode(cap.data[3], &x, &y, &type, &state, &idb);
    CHECK(state == MT2_GF_ACTIVE, "report#4 ACTIVE (got %u)", state);

    /* 持续长按超过 280ms（到 t=500 已 400ms）后正常抬手：真实零指报告不点击 */
    cap.count = 0;
    while (t <= 500) {
        mt2_bridge_tick(&b, &app, t, f);
        mt2_app_tick(&app, t);
        t += 10;
    }
    CHECK(cap_len_count(&cap, 8) == 0, "long hold: no click frames");

    cap.count = 0;
    mt2_bridge_update(&b, &(mt2_touch_state_t){0});
    bool busy = false;
    int guard = 0;
    do {
        mt2_bridge_tick(&b, &app, t, f);
        busy = mt2_app_tick(&app, t);
        t += 10;
        guard++;
    } while (busy && guard < 200);
    CHECK(guard < 200, "lift sequence finishes (ticks=%d t=%u)", guard, t);
    CHECK(cap_len_count(&cap, 8) == 0, "lift after long hold: no mouse click (n8=%d)",
          cap_len_count(&cap, 8));
    CHECK(cap_len_count(&cap, 12) == 31, "lift emits 31 empty 12B frames (n12=%d)",
          cap_len_count(&cap, 12));
    CHECK(cap_len_count(&cap, 21) == 3, "lift STOP x2 + cleared = 3x21B (n21=%d)", cap_len_count(&cap, 21));
    CHECK(cap_len_count(&cap, MT2_GONE_LEN) == 0, "MT enabled: no GONE heartbeat interleaved");

    /* 短按后异常断线：调度层先取消输入，随后即使有保活空帧也不能触发轻点。 */
    cap.count = 0;
    t = 900;
    mt2_bridge_update(&b, &st);
    mt2_bridge_tick(&b, &app, t, f);
    mt2_app_tick(&app, t);
    mt2_bridge_disconnect(&b);
    t += 30;
    mt2_app_cancel_input(&app, t);
    mt2_bridge_tick(&b, &app, t, f);
    CHECK(!mt2_app_tick(&app, t), "no old session after short disconnect");
    CHECK(cap_len_count(&cap, 8) == 0, "short disconnect does not synthesize a click");
    CHECK(cap_len_count(&cap, 12) == 1, "disconnect submits neutral touch immediately");

    /* 短按（<280ms 且静止）后正常抬手 = 轻点左键：由真实零指报告触发。 */
    cap.count = 0;
    t = 1000;
    mt2_bridge_update(&b, &st);
    for (int i = 0; i < 3; i++) {  /* t=1000,1010,1020 → 会话 20ms */
        mt2_bridge_tick(&b, &app, t, f);
        mt2_app_tick(&app, t);
        t += 10;
    }
    mt2_bridge_update(&b, &(mt2_touch_state_t){0});
    mt2_bridge_tick(&b, &app, t, f);
    mt2_app_tick(&app, t);   /* 正常抬手 → 判定 tap → mouse down + lift 开始 */
    t += 10;
    CHECK(cap_len_count(&cap, 8) == 1, "short press lift -> mouse down (n8=%d)", cap_len_count(&cap, 8));
    bool found_down = false;
    for (int i = 0; i < cap.count; i++)
        if (cap.len[i] == 8 && cap.data[i][1] == 0x01) found_down = true;
    CHECK(found_down, "mouse down buttons=1");
    /* 45ms 后 mouse up；期间伴随抬手序列 */
    int n8_before = cap_len_count(&cap, 8);
    for (int i = 0; i < 8; i++) {
        mt2_bridge_tick(&b, &app, t, f);
        mt2_app_tick(&app, t);
        t += 10;
    }
    CHECK(cap_len_count(&cap, 8) == n8_before + 1, "45ms later mouse up emitted (n8=%d)",
          cap_len_count(&cap, 8));
    bool found_up = false;
    for (int i = 0; i < cap.count; i++)
        if (cap.len[i] == 8 && cap.data[i][1] == 0x00) found_up = true;
    CHECK(found_up, "mouse up buttons=0");

    /* 测试尾：F02 off 后桥接空帧 + app_tick 应恢复 GONE 心跳（节流后） */
    cap.count = 0;
    mt2_app_feature_set(&app, 0, 0x02, &off, 1, t);
    /* 轻点后的抬手序列仍在进行：跑够 ~600ms 等抬手结束，随后 20ms 心跳恢复 */
    for (int i = 0; i < 60; i++) {
        mt2_bridge_tick(&b, &app, t, f);
        mt2_app_tick(&app, t);
        t += 10;
    }
    CHECK(cap_len_count(&cap, MT2_GONE_LEN) >= 5, "MT off -> GONE heartbeat resumes (n=%d)",
          cap_len_count(&cap, MT2_GONE_LEN));
}

int main(void)
{
    test_bridge_idle_frames();
    test_bridge_frames_and_debounce();
    test_bridge_end_to_end();
    printf("mt2_bridge_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
