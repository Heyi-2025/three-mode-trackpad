/*
 * 阶段二共享模块离线自测（在 Mac 上用 clang，不依赖 WCH SDK）：
 *   common/mt2_frame.c  20B 帧解析 / 字节流重同步
 *   common/mt2_hid.c    MT2 USB 描述符数据 / 报告组包
 *   common/mt2_emu.c    设备侧触摸会话状态机（移植自阶段一验收固件）
 * 运行：tests/run_host_tests.sh
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "mt2_frame.h"
#include "mt2_hid.h"
#include "mt2_emu.h"

static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------- 工具 ---------------- */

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

/* 统计 len 字节的帧数；buttons<0 不限 buttons 字节，否则要求 data[1]==buttons */
static int cap_count(const cap_t *c, int len, int buttons)
{
    int n = 0;
    for (int i = 0; i < c->count; i++) {
        if (c->len[i] != len) continue;
        if (buttons >= 0 && c->data[i][1] != (uint8_t)buttons) continue;
        n++;
    }
    return n;
}

/* 解码 9B 触点块（独立按文档位域，不复用实现） */
static void decode_block(const uint8_t *t, int16_t *x, int16_t *y,
                         uint8_t *type, uint8_t *state, uint8_t *id)
{
    uint32_t v = (uint32_t)t[0] | ((uint32_t)t[1] << 8) |
                 ((uint32_t)t[2] << 16) | ((uint32_t)t[3] << 24);
    int32_t tx = (int32_t)((v & 0x1FFF) << 19);
    int32_t ty = (int32_t)(((v >> 13) & 0x1FFF) << 19);
    *x = (int16_t)(tx >> 19);
    *y = (int16_t)(ty >> 19);
    *type = (uint8_t)((v >> 26) & 7);
    *state = (uint8_t)((v >> 29) & 7);
    *id = (uint8_t)(t[8] & 0x0F);
}

static uint16_t frame_ts(const uint8_t *wire)
{
    return (uint16_t)(wire[9] | ((uint16_t)wire[10] << 8));
}

static mt2_emu_input_t in_n(int n, const uint16_t *xs, const uint16_t *ys,
                            uint8_t button, uint32_t rx_ms, uint32_t rx_count)
{
    mt2_emu_input_t in;
    memset(&in, 0, sizeof(in));
    in.nf = (uint8_t)n;
    for (int i = 0; i < n && i < MT2_EMU_MAX_FINGERS; i++) {
        in.id[i] = (uint8_t)i;
        in.x[i] = xs ? xs[i] : 0;
        in.y[i] = ys ? ys[i] : 0;
    }
    in.button = button;
    in.rx_ms = rx_ms;
    in.rx_count = rx_count;
    return in;
}

static mt2_emu_input_t in_single(uint16_t x, uint16_t y, uint8_t button,
                                 uint32_t rx_ms, uint32_t rx_count)
{
    return in_n(1, &x, &y, button, rx_ms, rx_count);
}

/* ---------------- mt2_frame ---------------- */

typedef struct {
    mt2_snapshot_t s;
    int nf;
    int cb;
} sink_t;

static void sink_cb(void *ctx, const mt2_snapshot_t *snap)
{
    sink_t *sk = (sink_t *)ctx;
    sk->s = *snap;
    sk->nf = snap->nf;
    sk->cb++;
}

static void test_frame(void)
{
    uint16_t x[5] = {100, 0, 4095, 0, 0};
    uint16_t y[5] = {200, 0, 0, 0, 0};
    uint8_t f[MT2_FRAME_LEN];
    mt2_pack_frame(7, 1, 0x05, 0x04, x, y, f);

    mt2_snapshot_t s;
    CHECK(mt2_frame_parse(f, &s), "parse packed frame");
    CHECK(s.nf == 2 && s.seq == 7 && s.button == 1, "snap meta nf=%u seq=%u btn=%u", s.nf, s.seq, s.button);
    CHECK(s.id[0] == 0 && s.x[0] == 100 && s.y[0] == 200, "slot0 %u %u,%u", s.id[0], s.x[0], s.y[0]);
    CHECK(s.id[1] == 2 && s.x[1] == 4095 && s.y[1] == 0, "slot2 %u %u,%u", s.id[1], s.x[1], s.y[1]);

    /* 非法帧拒绝：魔数 / 保留位 / new 非 present 子集 */
    uint8_t bad[MT2_FRAME_LEN];
    memcpy(bad, f, sizeof(bad)); bad[0] = 0xA0;
    CHECK(!mt2_frame_parse(bad, &s), "reject magic");
    memcpy(bad, f, sizeof(bad)); bad[2] = 0x02;
    CHECK(!mt2_frame_parse(bad, &s), "reject flags bit1");
    memcpy(bad, f, sizeof(bad)); bad[3] = 0x20;
    CHECK(!mt2_frame_parse(bad, &s), "reject present bit5");
    memcpy(bad, f, sizeof(bad)); bad[4] = 0x40;
    CHECK(!mt2_frame_parse(bad, &s), "reject new bit6");
    memcpy(bad, f, sizeof(bad)); bad[4] = 0x02;   /* present=0x05 → bit1 不在其中 */
    CHECK(!mt2_frame_parse(bad, &s), "reject new not subset");
    /* 合法 5 槽全满帧 */
    uint16_t x5[5] = {0, 1, 2, 3, 4095};
    uint16_t y5[5] = {10, 20, 30, 40, 4095};
    mt2_pack_frame(255, 1, 0x1F, 0x15, x5, y5, f);
    CHECK(mt2_frame_parse(f, &s), "parse 5-slot frame");
    CHECK(s.nf == 5 && s.seq == 255 && s.id[4] == 4 && s.x[4] == 4095 && s.y[0] == 10 && s.y[4] == 4095, "5-slot values");

    /* 快照：present 位图升序 */
    mt2_touch_state_t st;
    memset(&st, 0, sizeof(st));
    st.present = 0x15; st.x[0] = 1; st.y[0] = 2; st.x[2] = 3; st.y[2] = 4; st.x[4] = 5; st.y[4] = 6;
    mt2_snapshot_from_state(&st, 9, 1, &s);
    CHECK(s.nf == 3 && s.id[0] == 0 && s.id[1] == 2 && s.id[2] == 4, "snapshot ids");
    CHECK(s.x[2] == 5 && s.y[2] == 6 && s.seq == 9 && s.button == 1, "snapshot values");

    /* 字节流：噪声前缀不进坏帧计数 + 逐字节分片喂入 */
    mt2_frame_parser_t ps;
    mt2_parser_init(&ps);
    uint8_t stream[256];
    int n = 0;
    stream[n++] = 0x00; stream[n++] = 0x55; stream[n++] = 0x12;
    uint16_t xa[5] = {100, 0, 4095, 0, 0};
    uint16_t ya[5] = {200, 0, 0, 0, 0};
    uint8_t fa[MT2_FRAME_LEN];
    mt2_pack_frame(7, 1, 0x05, 0x04, xa, ya, fa);
    memcpy(stream + n, fa, MT2_FRAME_LEN); n += MT2_FRAME_LEN;
    int cb_n = 0;
    for (int i = 0; i < n; i++) cb_n += mt2_parser_feed(&ps, &stream[i], 1, NULL, NULL);
    CHECK(cb_n == 1 && ps.rx_count == 1 && ps.bad_count == 0, "stream byte-by-byte rx=%u bad=%u", ps.rx_count, ps.bad_count);

    /* 坏帧 + 紧随其后的合法帧：坏计数 1，重同步后仍解析出下一帧 */
    uint8_t pair[2 * MT2_FRAME_LEN];
    memcpy(pair, fa, MT2_FRAME_LEN);
    pair[2] = 0x02;   /* 破坏 flags */
    uint8_t fb[MT2_FRAME_LEN];
    uint16_t xb[5] = {7, 0, 0, 0, 0};
    uint16_t yb[5] = {8, 0, 0, 0, 0};
    mt2_pack_frame(0x33, 0, 0x01, 0x01, xb, yb, fb);
    memcpy(pair + MT2_FRAME_LEN, fb, MT2_FRAME_LEN);
    mt2_frame_parser_t ps2;
    mt2_parser_init(&ps2);
    sink_t sink;
    memset(&sink, 0, sizeof(sink));
    int frames = mt2_parser_feed(&ps2, pair, sizeof(pair), sink_cb, &sink);
    CHECK(frames == 1 && ps2.bad_count == 1 && ps2.rx_count == 1, "resync frames=%d rx=%u bad=%u", frames, ps2.rx_count, ps2.bad_count);
    CHECK(sink.cb == 1 && sink.s.seq == 0x33 && sink.nf == 1 && sink.s.x[0] == 7 && sink.s.y[0] == 8,
          "resync content seq=%u nf=%d", sink.s.seq, sink.nf);

    /* 一次喂入两帧合法帧 */
    uint8_t two[2 * MT2_FRAME_LEN];
    memcpy(two, fa, MT2_FRAME_LEN);
    memcpy(two + MT2_FRAME_LEN, fb, MT2_FRAME_LEN);
    mt2_frame_parser_t ps3;
    mt2_parser_init(&ps3);
    sink_t sink3;
    memset(&sink3, 0, sizeof(sink3));
    frames = mt2_parser_feed(&ps3, two, sizeof(two), sink_cb, &sink3);
    CHECK(frames == 2 && sink3.cb == 2 && ps3.bad_count == 0 && ps3.rx_count == 2, "two frames in one chunk");
}

/* ---------------- mt2_hid ---------------- */

static void test_hid(void)
{
    /* 描述符长度与关键偏移 */
    CHECK(mt2_device_desc[0] == 18 && mt2_device_desc[1] == 1, "dev desc len/type");
    CHECK(mt2_device_desc[8] == 0xAC && mt2_device_desc[9] == 0x05, "dev desc VID 05AC");
    CHECK(mt2_device_desc[10] == 0x65 && mt2_device_desc[11] == 0x02, "dev desc PID 0265");
    CHECK(mt2_device_desc[12] == 0x71 && mt2_device_desc[13] == 0x08, "dev desc bcdDevice 0871");
    CHECK(mt2_config_desc[0] == 9 && mt2_config_desc[1] == 2 && mt2_config_desc[2] == 66, "cfg total len 66");
    CHECK(mt2_config_desc[4] == 2, "cfg num interfaces 2");
    /* if0 @9, hid @18: report desc len 110 = 0x6E @25-26 */
    CHECK(mt2_config_desc[9] == 9 && mt2_config_desc[10] == 4 && mt2_config_desc[14] == 0x03, "if0 class HID");
    CHECK(mt2_config_desc[18] == 9 && mt2_config_desc[19] == 0x21 && mt2_config_desc[25] == 0x6E && mt2_config_desc[26] == 0x00, "hid0 desc len 110");
    CHECK(mt2_config_desc[27] == 7 && mt2_config_desc[28] == 5 && mt2_config_desc[29] == 0x81, "ep 0x81 IN");
    /* if1 @34, hid @43: report desc len 36 = 0x24 */
    CHECK(mt2_config_desc[34] == 9 && mt2_config_desc[35] == 4 && mt2_config_desc[36] == 1, "if1 number 1");
    CHECK(mt2_config_desc[43] == 9 && mt2_config_desc[44] == 0x21 && mt2_config_desc[50] == 0x24 && mt2_config_desc[51] == 0x00, "hid1 desc len 36");
    CHECK(mt2_config_desc[52] == 7 && mt2_config_desc[54] == 0x02, "ep 0x02 OUT");
    CHECK(mt2_config_desc[59] == 7 && mt2_config_desc[61] == 0x82, "ep 0x82 IN");
    CHECK(mt2_report_desc_if0[0] == 0x05 && mt2_report_desc_if0[1] == 0x01, "rdesc0 head");
    CHECK(mt2_report_desc_if1[0] == 0x06 && mt2_report_desc_if1[MT2_ACTUATOR_REPORT_DESC_LEN - 1] == 0xC0, "rdesc1 end");
    CHECK(mt2_feature_db_if1[0] == 0x01 && mt2_feature_db_if1[3] == 0xD1 && mt2_feature_db_if1[74] == 0x00, "feature db");

    /* 字符串描述符 */
    uint8_t sd[64];
    int n = mt2_hid_string_desc("AB", sd, sizeof(sd));
    const uint8_t exp_sd[6] = {6, 3, 'A', 0, 'B', 0};
    CHECK(n == 6 && memcmp(sd, exp_sd, 6) == 0, "string desc AB");
    CHECK(mt2_hid_string_desc("AB", sd, 5) == 0, "string desc cap too small");
    n = mt2_hid_string_desc(mt2_str_product, sd, sizeof(sd));
    CHECK(n == 30 && sd[0] == 30 && sd[1] == 3 && sd[2] == 'M' && sd[3] == 0, "string product len=%d", n);

    /* 触摸报告：单指 START 精确字节（值由独立 Python 算术给出） */
    mt2_gfinger_t g;
    g.x = -38; g.y = 38; g.type = 2; g.state = MT2_GF_START; g.id = 5;
    uint8_t rep[64];
    int len = mt2_hid_build_touch(&g, 1, 0, 10000, rep);
    const uint8_t exp_hdr[12] = {0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x31,0x10,0x27,0x88};
    const uint8_t exp_blk[9] = {0xda,0xdf,0x04,0x68,0x66,0x58,0x17,0x25,0x85};
    CHECK(len == 21 && memcmp(rep, exp_hdr, 12) == 0, "touch header bytes");
    CHECK(memcmp(rep + 12, exp_blk, 9) == 0, "touch block bytes");
    g.state = MT2_GF_ACTIVE;
    len = mt2_hid_build_touch(&g, 1, 0, 10000, rep);
    CHECK(len == 21 && rep[15] == 0x88, "touch ACTIVE byte %02x", rep[15]);
    g.state = MT2_GF_STOP;
    len = mt2_hid_build_touch(&g, 1, 0, 10000, rep);
    CHECK(len == 21 && rep[15] == 0xE8, "touch STOP byte %02x", rep[15]);

    /* n=0 → 12B 空头；n 上限 5（57B） */
    len = mt2_hid_build_touch(NULL, 0, 0, 0x1234, rep);
    CHECK(len == 12 && rep[0] == 0x02 && rep[7] == 0 && rep[9] == 0x34 && rep[10] == 0x12 && rep[11] == 0x88, "touch empty header");
    mt2_gfinger_t many[9];
    for (int i = 0; i < 9; ++i) { many[i] = g; many[i].id = (uint8_t)(i + 1); }
    len = mt2_hid_build_touch(many, 9, 1, 1, rep);
    CHECK(len == 57 && rep[56] == 0x85, "touch n clamp 5 -> len %d", len);
    CHECK(rep[7] == 1 && rep[1] == 1, "touch touching/button");

    /* 8B mouse8 */
    uint8_t m8[8];
    mt2_hid_build_mouse8(2, 0, 0, m8);
    const uint8_t exp_m8[8] = {0x02, 0x02, 0, 0, 0, 0, 0, 0};
    CHECK(memcmp(m8, exp_m8, 8) == 0, "mouse8 right down");
    mt2_hid_build_mouse8(1, 300, -300, m8);
    CHECK(m8[1] == 1 && m8[2] == 0x7F && m8[3] == 0x81, "mouse8 clamp %02x %02x", m8[2], m8[3]);

    /* GONE 30B：模板 + 时间戳写入 [9][10] */
    uint8_t gone[MT2_GONE_LEN];
    mt2_hid_build_gone(0x1234, gone);
    CHECK(gone[0] == 0x02 && gone[8] == 0x31 && gone[9] == 0x34 && gone[10] == 0x12 && gone[29] == 0x08, "gone bytes");
    CHECK(memcmp(gone, mt2_tpl_gone, 9) == 0 && memcmp(gone + 11, mt2_tpl_gone + 11, MT2_GONE_LEN - 11) == 0, "gone template rest");
}

/* ---------------- mt2_emu ---------------- */

static void test_emu_enable_gate(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
    /* MT 未启用：不产生触摸帧、不算会话 */
    CHECK(!mt2_emu_tick(&e, 10, &in), "disabled: not busy");
    CHECK(cap.count == 0 && !mt2_emu_lift_active(&e), "disabled: silent");
    mt2_emu_set_mt_enabled(&e, true, 20);
    CHECK(mt2_emu_mt_enabled(&e) && e.mt_enabled_at_ms == 20, "enabled at 20");
    /* 启用后同一快照（age=10ms）进入会话 */
    CHECK(mt2_emu_tick(&e, 20, &in) && cap.count == 1 && cap.len[0] == 21, "enabled: touch emits");
}

static void test_emu_heartbeat(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);

    CHECK(!mt2_emu_heartbeat(&e, 0), "hb t=0 none");
    CHECK(mt2_emu_heartbeat(&e, 20), "hb t=20 sent");
    CHECK(cap.count == 1 && cap.len[0] == 30, "hb frame 30B");
    CHECK(cap.data[0][9] == 0x10 && cap.data[0][10] == 0x27 && mt2_emu_ts(&e) == 10032, "hb ts 10000->10032");
    CHECK(!mt2_emu_heartbeat(&e, 39), "hb 19ms later none");
    CHECK(mt2_emu_heartbeat(&e, 40), "hb 20ms later sent");
    CHECK(mt2_emu_ts(&e) == 10064 && cap.data[1][9] == 0x30 && cap.data[1][10] == 0x27, "hb ts 10032 (0x2730) / next 10064");

    /* MT 启用后静默（阶段一 probe_task 行为：F02=1 立即停 GONE） */
    mt2_emu_set_mt_enabled(&e, true, 50);
    CHECK(mt2_emu_mt_enabled(&e), "mt enabled");
    CHECK(!mt2_emu_heartbeat(&e, 200), "hb silent after mt enable");
    CHECK(cap.count == 2, "no more frames");

    /* USB 卸载复位：MT 状态与交互态归零，心跳恢复 */
    mt2_emu_reset(&e);
    CHECK(!mt2_emu_mt_enabled(&e), "reset disables mt");
    CHECK(mt2_emu_heartbeat(&e, 220), "hb resumes after reset");
    CHECK(cap.count == 3 && cap.len[2] == 30 && cap.data[2][9] == 0x50 && cap.data[2][10] == 0x27, "hb after reset ts 10064 (0x2750)");
}

static void test_emu_single_touch_and_lift(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);

    mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
    CHECK(mt2_emu_tick(&e, 10, &in), "tick1 busy");
    CHECK(cap.count == 1 && cap.len[0] == 21, "touch frame 21B count=%d len=%d", cap.count, cap.len[0]);
    const uint8_t exp_hdr[12] = {0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x31,0x10,0x27,0x88};
    const uint8_t exp_blk[9] = {0xda,0xdf,0x04,0x68,0x66,0x58,0x17,0x25,0x85};
    CHECK(memcmp(cap.data[0], exp_hdr, 12) == 0, "hdr");
    CHECK(memcmp(cap.data[0] + 12, exp_blk, 9) == 0, "START block (type2/id5/x-38/y38)");

    /* 第 2 帧仍 START（start_cnt 2→1） */
    CHECK(mt2_emu_tick(&e, 20, &in), "tick2");
    int16_t bx, by; uint8_t bt, bs, bi;
    decode_block(cap.data[1] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(cap.len[1] == 21 && bs == MT2_GF_START && bt == 2 && bi == 5 && bx == -38 && by == 38,
          "frame2 state=%u type=%u id=%u %d,%d", bs, bt, bi, bx, by);
    CHECK(frame_ts(cap.data[1]) == 10008, "ts2=%u (first frame dt=1ms)", frame_ts(cap.data[1]));

    /* 第 3 帧 ACTIVE */
    CHECK(mt2_emu_tick(&e, 30, &in), "tick3");
    decode_block(cap.data[2] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bs == MT2_GF_ACTIVE && cap.data[2][15] == 0x88, "frame3 ACTIVE state=%u", bs);
    CHECK(frame_ts(cap.data[2]) == 10088, "ts3=%u", frame_ts(cap.data[2]));

    /* 长按后抬手（dur 390ms > 280ms）→ 不点击；抬手序列 34 帧 */
    mt2_emu_input_t rel = in_single(0, 0, 0, 400, 2);
    rel.nf = 0;
    CHECK(mt2_emu_tick(&e, 400, &rel), "lift starts");
    CHECK(cap.count == 4 && cap.len[3] == 21, "first STOP");
    decode_block(cap.data[3] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bs == MT2_GF_STOP && cap.data[3][15] == 0xE8 && bx == -38 && by == 38, "STOP block state=%u", bs);
    CHECK(mt2_emu_lift_active(&e), "lift active");
    uint32_t t = 400;
    int guard = 0;
    while (mt2_emu_lift_active(&e) && guard < 200) {
        t += 10;
        bool busy = mt2_emu_tick(&e, t, &rel);
        guard++;
        if (mt2_emu_lift_active(&e)) CHECK(busy, "lift busy t=%u", t);
        else CHECK(!busy, "lift idle after end t=%u", t);
    }
    CHECK(guard == 33 && t == 730, "lift ticks=%d end_t=%u", guard, t);
    CHECK(cap.count == 37, "total frames=%d (expect 37)", cap.count);
    /* 帧序：3 触摸 + STOP(400) + STOP(410) + 清首指(420) + 空头(430) + 30×空(440..730) */
    CHECK(cap.len[4] == 21 && cap.data[4][15] == 0xE8, "frame4 STOP second");
    decode_block(cap.data[5] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(cap.len[5] == 21 && bt == 0 && bs == 0, "frame5 cleared first type=%u state=%u", bt, bs);
    CHECK(cap.len[6] == 12, "frame6 empty header len=%d", cap.len[6]);
    int empties = 0;
    for (int i = 7; i < cap.count; i++) if (cap.len[i] == 12) empties++;
    CHECK(empties == 30, "30 empty tail frames=%d", empties);
    /* 时间戳全程递增 */
    int mono = 1;
    for (int i = 1; i < cap.count; i++) {
        if (i == 5) continue;   /* frame5 是清首指帧，仍是 21B 报告有 ts；不跳过也行 */
        if (!(frame_ts(cap.data[i]) > frame_ts(cap.data[i - 1]))) mono = 0;
    }
    CHECK(mono, "timestamps monotonic");
    /* 无鼠标 8B 帧（长按抬起不点击） */
    CHECK(cap_count(&cap, 8, -1) == 0, "no click on long press");
}

static void test_emu_single_tap(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);

    mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
    for (uint32_t t = 10; t <= 90; t += 10) CHECK(mt2_emu_tick(&e, t, &in), "touch t=%u", t);
    CHECK(cap.count == 9, "9 touch frames=%d", cap.count);

    mt2_emu_input_t rel = in_single(0, 0, 0, 100, 2);
    rel.nf = 0;
    CHECK(mt2_emu_tick(&e, 100, &rel), "release tick");
    /* 抬手首帧 + 立即左键按下（8B, buttons=1） */
    CHECK(cap.count == 11 && cap.len[9] == 21 && cap.len[10] == 8, "release: stop + click down");
    const uint8_t exp_down[8] = {0x02, 0x01, 0, 0, 0, 0, 0, 0};
    CHECK(memcmp(cap.data[10], exp_down, 8) == 0, "left click down bytes");
    CHECK(cap_count(&cap, 8, 0) == 0, "not released yet at t=100");

    /* 110..140 未到 45ms，不应有抬起帧 */
    for (uint32_t t = 110; t <= 140; t += 10) mt2_emu_tick(&e, t, &rel);
    CHECK(cap_count(&cap, 8, 0) == 0, "no up before 45ms");
    /* 150ms：先出抬起帧，再推进抬手序列 */
    mt2_emu_tick(&e, 150, &rel);
    CHECK(cap_count(&cap, 8, 0) == 1, "click up at ~45ms");
    /* 抬起帧出现的位置（应在 t=150 那一帧） */
    int up_idx = -1;
    for (int i = 0; i < cap.count; i++) if (cap.len[i] == 8 && cap.data[i][1] == 0) { up_idx = i; break; }
    CHECK(up_idx > 0 && cap.data[up_idx][0] == 0x02 && cap.data[up_idx][2] == 0 && cap.data[up_idx][3] == 0, "up frame content idx=%d", up_idx);

    uint32_t t = 150;
    int guard = 0;
    while (mt2_emu_lift_active(&e) && guard < 200) { t += 10; mt2_emu_tick(&e, t, &rel); guard++; }
    CHECK(!mt2_emu_lift_active(&e) && t == 430, "lift ends t=%u", t);
    CHECK(cap_count(&cap, 8, 1) == 1 && cap_count(&cap, 8, 0) == 1, "exactly one click pair");
    /* 9 触摸帧 + STOP/STOP/清首指 3 帧 = 12 帧 21B；清首指后 31 帧 12B 空头；点击对 2 帧 8B */
    CHECK(cap_count(&cap, 21, -1) == 12 && cap_count(&cap, 12, -1) == 31 && cap_count(&cap, 8, -1) == 2,
          "tap session: 21B=%d 12B=%d 8B=%d total=%d",
          cap_count(&cap, 21, -1), cap_count(&cap, 12, -1), cap_count(&cap, 8, -1), cap.count);
    CHECK(cap.count == 45, "tap session total frames=%d (expect 45)", cap.count);
}

static void test_emu_two_finger_tap_right_click(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);

    uint16_t xs[2] = {1000, 3000}, ys[2] = {2000, 2000};
    mt2_emu_input_t in = in_n(2, xs, ys, 0, 10, 1);
    for (uint32_t t = 10; t <= 90; t += 10) CHECK(mt2_emu_tick(&e, t, &in), "2f touch t=%u", t);
    CHECK(cap.count == 9 && cap.len[0] == 30, "2f frames len 30=%d", cap.len[0]);

    mt2_emu_input_t rel = in_single(0, 0, 0, 100, 2);
    rel.nf = 0;
    mt2_emu_tick(&e, 100, &rel);
    CHECK(cap.count == 11 && cap.len[10] == 8, "2f release emits click down");
    const uint8_t exp_down[8] = {0x02, 0x02, 0, 0, 0, 0, 0, 0};
    CHECK(memcmp(cap.data[10], exp_down, 8) == 0, "right click down bytes (buttons bit1)");
    for (uint32_t t = 110; t <= 140; t += 10) mt2_emu_tick(&e, t, &rel);
    CHECK(cap_count(&cap, 8, 0) == 0, "right up not yet");
    mt2_emu_tick(&e, 150, &rel);
    CHECK(cap_count(&cap, 8, 0) == 1, "right up at 45ms");
    CHECK(cap_count(&cap, 8, 2) == 1 && cap_count(&cap, 8, 1) == 0, "right click only");
}

static void test_emu_no_click_cases(void)
{
    /* 1) 双指长滑 490ms 抬手 → 不点击 */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        uint16_t xs[2] = {1000, 3000}, ys[2] = {2000, 2000};
        for (uint32_t t = 10; t <= 490; t += 10) {
            xs[0] += 20; xs[1] += 20;
            mt2_emu_input_t in = in_n(2, xs, ys, 0, t, t / 10);
            mt2_emu_tick(&e, t, &in);
        }
        mt2_emu_input_t rel = in_single(0, 0, 0, 500, 60);
        rel.nf = 0;
        mt2_emu_tick(&e, 500, &rel);
        CHECK(cap_count(&cap, 8, -1) == 0, "long two-finger slide: no click");
    }
    /* 2) 时长 <10ms → 不点击 */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
        mt2_emu_tick(&e, 10, &in);
        mt2_emu_input_t rel = in_single(0, 0, 0, 15, 2);
        rel.nf = 0;
        mt2_emu_tick(&e, 15, &rel);
        CHECK(cap_count(&cap, 8, -1) == 0, "dur 5ms: no click");
    }
    /* 3) 位移超 28 → 不点击 */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
        mt2_emu_tick(&e, 10, &in);
        in = in_single(2050, 2000, 0, 20, 2);
        mt2_emu_tick(&e, 20, &in);
        mt2_emu_input_t rel = in_single(0, 0, 0, 30, 3);
        rel.nf = 0;
        mt2_emu_tick(&e, 30, &rel);
        CHECK(cap_count(&cap, 8, -1) == 0, "slop 50>28: no click");
    }
    /* 4) 链路超时（>500ms 无新帧）→ 收尾但不点击 */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
        mt2_emu_tick(&e, 10, &in);
        /* 到 t=511，rx 仍停在 10 → age=501>500，incoming=false，但 nf>0 */
        CHECK(mt2_emu_tick(&e, 511, &in), "timeout ends session");
        CHECK(mt2_emu_lift_active(&e), "timeout starts lift");
        CHECK(cap_count(&cap, 8, -1) == 0, "timeout: no click");
        /* 清首指帧之前检查：超时收尾 tap_ok=false（即使 nf 后来变 0） */
    }
    /* 5) 状态被清空（rx_ms=0, nf=0）→ 不点击 */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
        mt2_emu_tick(&e, 10, &in);
        mt2_emu_input_t clr = in_single(0, 0, 0, 0, 1);
        clr.nf = 0;
        CHECK(mt2_emu_tick(&e, 30, &clr), "clear ends session");
        CHECK(cap_count(&cap, 8, -1) == 0, "clear: no click");
    }
    /* 6) 时长在区间内但首指轨迹摆幅刚好 28（边界，应点击） */
    {
        mt2_emu_t e; cap_t cap; memset(&cap, 0, sizeof(cap));
        mt2_emu_init(&e, cap_emit, &cap);
        mt2_emu_set_mt_enabled(&e, true, 0);
        mt2_emu_input_t in = in_single(2000, 2000, 0, 10, 1);
        mt2_emu_tick(&e, 10, &in);
        in = in_single(2028, 2000, 0, 20, 2);
        mt2_emu_tick(&e, 20, &in);
        mt2_emu_input_t rel = in_single(0, 0, 0, 30, 3);
        rel.nf = 0;
        mt2_emu_tick(&e, 30, &rel);
        CHECK(cap_count(&cap, 8, 1) == 1, "slop exactly 28 -> click");
    }
}

static void test_emu_partial_release(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);

    uint16_t xs[2] = {1000, 3000}, ys[2] = {2000, 2000};
    mt2_emu_input_t in = in_n(2, xs, ys, 0, 10, 1);
    mt2_emu_tick(&e, 10, &in);
    mt2_emu_tick(&e, 20, &in);
    mt2_emu_tick(&e, 30, &in);
    CHECK(cap.count == 3 && cap.len[0] == 30, "2f start");

    int16_t bx, by; uint8_t bt, bs, bi;
    /* t=40：只剩 id=1（原 slot1）；slot0 标记 released → 过渡帧带 STOP */
    uint16_t xr[1] = {3000}, yr[1] = {2000};
    mt2_emu_input_t part = in_n(1, xr, yr, 0, 40, 4);
    part.id[0] = 1;
    CHECK(mt2_emu_tick(&e, 40, &part), "partial busy");
    CHECK(cap.count == 4 && cap.len[3] == 30, "transition frame len=%d", cap.len[3]);
    decode_block(cap.data[3] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 2 && bi == 5 && bs == MT2_GF_STOP && bx == -819 && by == 38, "slot0 STOP: t=%u id=%u s=%u %d,%d", bt, bi, bs, bx, by);
    decode_block(cap.data[3] + 21, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 3 && bi == 6 && bs == MT2_GF_ACTIVE && bx == 744 && by == 38, "slot1 ACTIVE: t=%u id=%u s=%u %d,%d", bt, bi, bs, bx, by);

    /* t=50：只剩 slot1 → 单指帧 21B，type=3/id=6/ACTIVE */
    mt2_emu_tick(&e, 50, &part);
    CHECK(cap.count == 5 && cap.len[4] == 21, "remaining single frame len=%d", cap.len[4]);
    decode_block(cap.data[4] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 3 && bi == 6 && bs == MT2_GF_ACTIVE && bx == 744 && by == 38, "slot1 stays: t=%u id=%u s=%u", bt, bi, bs);
    CHECK(mt2_emu_lift_active(&e) == false, "no lift during partial");

    /* t=60：第二指回来（id 0）→ 占空的 slot0，START；slot1 仍 ACTIVE */
    mt2_emu_input_t back = in_n(2, xs, ys, 0, 60, 5);
    mt2_emu_tick(&e, 60, &back);
    CHECK(cap.count == 6 && cap.len[5] == 30, "re-add frame len=%d", cap.len[5]);
    decode_block(cap.data[5] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 2 && bi == 5 && bs == MT2_GF_START && bx == -819, "new id0 slot0 START: t=%u id=%u s=%u", bt, bi, bs);
    decode_block(cap.data[5] + 21, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 3 && bi == 6 && bs == MT2_GF_ACTIVE && bx == 744, "id1 slot1 ACTIVE: t=%u id=%u s=%u", bt, bi, bs);
}

static void test_emu_drag3(void)
{
    /* 开启三指拖移：三指移动 → 左键按下 + 相对位移；抬手释放 */
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    CHECK(!mt2_emu_drag3_enabled(&e), "drag3 default off");
    mt2_emu_set_drag3(&e, true);
    mt2_emu_set_mt_enabled(&e, true, 0);

    uint16_t xs[3] = {1000, 1500, 2000}, ys[3] = {2000, 2000, 2000};
    mt2_emu_input_t in = in_n(3, xs, ys, 0, 10, 1);
    CHECK(mt2_emu_tick(&e, 10, &in) && cap.count == 0, "drag3 frame1 armed, no emit");
    CHECK(e.d3.armed && !e.d3.active, "drag3 armed");
    mt2_emu_tick(&e, 20, &in);
    CHECK(cap.count == 0 && !e.d3.active, "no movement yet: no press");

    /* 三指整体 +30（坐标和 +90 ≥ 72）→ 按下 + 12 counts 位移 */
    xs[0] += 30; xs[1] += 30; xs[2] += 30;
    in = in_n(3, xs, ys, 0, 30, 3);
    mt2_emu_tick(&e, 30, &in);
    CHECK(cap.count == 2 && cap.len[0] == 8 && cap.len[1] == 8, "drag3 press+move count=%d", cap.count);
    const uint8_t exp_press[8] = {0x02, 0x01, 0x00, 0x00, 0, 0, 0, 0};
    const uint8_t exp_move1[8] = {0x02, 0x01, 0x0C, 0x00, 0, 0, 0, 0};
    CHECK(memcmp(cap.data[0], exp_press, 8) == 0, "drag3 press bytes");
    CHECK(memcmp(cap.data[1], exp_move1, 8) == 0, "drag3 move bytes (dx=12)");
    CHECK(e.d3.active && e.d3.frames == 1 && e.d3.total_x == 12 && e.d3.total_y == 0, "drag3 state");

    /* 再 +10/指（和 +30 → +4 counts） */
    xs[0] += 10; xs[1] += 10; xs[2] += 10;
    in = in_n(3, xs, ys, 0, 40, 4);
    mt2_emu_tick(&e, 40, &in);
    const uint8_t exp_move2[8] = {0x02, 0x01, 0x04, 0x00, 0, 0, 0, 0};
    CHECK(cap.count == 3 && memcmp(cap.data[2], exp_move2, 8) == 0, "drag3 move2 dx=4");
    CHECK(e.d3.frames == 2 && e.d3.total_x == 16, "drag3 totals");

    /* 抬起一指：释放左键 ×2，剩余两指回正常触摸管线（过渡为新 2 指 START 帧） */
    uint16_t xr[2] = {xs[1], xs[2]}, yr[2] = {2000, 2000};
    mt2_emu_input_t part = in_n(2, xr, yr, 0, 50, 5);
    part.id[0] = 1; part.id[1] = 2;
    CHECK(mt2_emu_tick(&e, 50, &part), "drag3 partial busy");
    CHECK(cap.count == 6, "release x2 + 2f touch frame count=%d", cap.count);
    const uint8_t exp_up[8] = {0x02, 0x00, 0, 0, 0, 0, 0, 0};
    CHECK(memcmp(cap.data[3], exp_up, 8) == 0 && memcmp(cap.data[4], exp_up, 8) == 0, "drag3 left-up x2");
    CHECK(cap.len[5] == 30 && !e.d3.armed && !e.d3.active, "remaining 2f touch frame len=%d", cap.len[5]);
    int16_t bx, by; uint8_t bt, bs, bi;
    decode_block(cap.data[5] + 12, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 2 && bs == MT2_GF_START, "remaining slot0 START t=%u s=%u", bt, bs);
    decode_block(cap.data[5] + 21, &bx, &by, &bt, &bs, &bi);
    CHECK(bt == 3 && bs == MT2_GF_START, "remaining slot1 START t=%u s=%u", bt, bs);

    /* 会话自 t=10 起共 40ms；nf_max=3 → 抬手不点击 */
    mt2_emu_input_t rel = in_single(0, 0, 0, 60, 6);
    rel.nf = 0;
    mt2_emu_tick(&e, 60, &rel);
    CHECK(cap_count(&cap, 8, 1) == 3 && cap_count(&cap, 8, 0) == 2, "no extra click on end (drag3 press+2move=%d, up x2=%d)",
          cap_count(&cap, 8, 1), cap_count(&cap, 8, 0));
}

static void test_emu_drag3_off_three_fingers(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);
    uint16_t xs[3] = {1000, 1500, 2000}, ys[3] = {2000, 2000, 2000};
    mt2_emu_input_t in = in_n(3, xs, ys, 0, 10, 1);
    mt2_emu_tick(&e, 10, &in);
    CHECK(cap.count == 1 && cap.len[0] == 39, "drag3 off: 3f touch frame len=%d", cap.len[0]);
    CHECK(!e.d3.armed, "drag3 not armed when off");
}

static void test_emu_button_passthrough(void)
{
    mt2_emu_t e;
    cap_t cap;
    memset(&cap, 0, sizeof(cap));
    mt2_emu_init(&e, cap_emit, &cap);
    mt2_emu_set_mt_enabled(&e, true, 0);
    mt2_emu_input_t in = in_single(2000, 2000, 1, 10, 1);
    mt2_emu_tick(&e, 10, &in);
    CHECK(cap.count == 1 && cap.len[0] == 21 && cap.data[0][1] == 1, "button bit passes into touch header byte1");
    /* 按键位不影响轻点判定本身（与阶段一一致：tap 只看 nf/时长/摆幅） */
}

int main(void)
{
    test_frame();
    test_hid();
    test_emu_enable_gate();
    test_emu_heartbeat();
    test_emu_single_touch_and_lift();
    test_emu_single_tap();
    test_emu_two_finger_tap_right_click();
    test_emu_no_click_cases();
    test_emu_partial_release();
    test_emu_drag3();
    test_emu_drag3_off_three_fingers();
    test_emu_button_passthrough();
    printf("mt2_common_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
