/*
 * mt2_core 离线自测（在 Mac/PC 上用系统 clang 编译，不依赖 ESP-IDF）：
 *   阶段二：直接运行 tests/run_host_tests.sh（clang 编译 common 下的源文件）。
 *   原样搬自阶段一 test_mt2_core.c（64 项）；期望坐标/帧字节与 mt2_proto.py 同口径。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mt2_core.h"

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }

/* 构造 bcm5974 报告：nslots 个指块（全填 0，再放 fingers 个有效指） */
static int build_report(mt2_kind_t kind, int nslots,
                        const int16_t fx[], const int16_t fy[], const uint16_t ftm[], int nf,
                        int button, uint8_t *out, int out_cap)
{
    int header = (kind == MT2_KIND_TYPE3) ? 38 : 46;
    int fsize = (kind == MT2_KIND_TYPE3) ? 28 : 30;
    int delta = (kind == MT2_KIND_TYPE3) ? 0 : 2;
    int btn_off = (kind == MT2_KIND_TYPE3) ? 23 : 31;
    int total = header + nslots * fsize;
    if (total > out_cap) return -1;
    memset(out, 0, (size_t)total);
    if (button) out[btn_off] = 1;
    for (int i = 0; i < nf && i < nslots; i++) {
        int off = header + delta + i * fsize;
        put16(out + off + 0, 1);                    /* origin 非 0 = 正常触点 */
        put16(out + off + 2, (uint16_t)(int16_t)fx[i]);
        put16(out + off + 4, (uint16_t)(int16_t)fy[i]);
        put16(out + off + 16, ftm[i]);              /* touch_major */
    }
    return total;
}

static void test_kind_and_totals(void)
{
    CHECK(mt2_kind_from_pid(0x0290) == MT2_KIND_TYPE3, "0290");
    CHECK(mt2_kind_from_pid(0x0291) == MT2_KIND_TYPE3, "0291");
    CHECK(mt2_kind_from_pid(0x0292) == MT2_KIND_TYPE3, "0292");
    CHECK(mt2_kind_from_pid(0x0272) == MT2_KIND_TYPE4, "0272");
    CHECK(mt2_kind_from_pid(0x0273) == MT2_KIND_TYPE4, "0273");
    CHECK(mt2_kind_from_pid(0x0274) == MT2_KIND_TYPE4, "0274");
    CHECK(mt2_kind_from_pid(0x0265) == MT2_KIND_NONE, "0265 not supported");
    CHECK(mt2_report_total(MT2_KIND_TYPE3) == 486, "t3 total");
    CHECK(mt2_report_total(MT2_KIND_TYPE4) == 526, "t4 total");
    CHECK(mt2_report_total(MT2_KIND_NONE) == 0, "none total");
}

static void test_parse_type3(void)
{
    uint8_t rep[600];
    const int16_t fx[] = {0, 4620, 5140};
    const int16_t fy[] = {0, 6600, -150};
    const uint16_t tm[] = {100, 50, 1};
    int n = build_report(MT2_KIND_TYPE3, 16, fx, fy, tm, 3, 1, rep, sizeof(rep));
    CHECK(n == 486, "t3 report len %d", n);
    int16_t ox[16], oy[16]; uint8_t btn = 0;
    int cnt = mt2_parse_report(MT2_KIND_TYPE3, rep, n, ox, oy, &btn);
    CHECK(cnt == 3, "t3 valid cnt=%d", cnt);
    CHECK(btn == 1, "t3 button");
    CHECK(ox[0] == 1938 && oy[0] == 4004, "t3 (0,0) -> %d,%d", ox[0], oy[0]);
    CHECK(ox[1] == 3877 && oy[1] == 0, "t3 (4620,6600) -> %d,%d", ox[1], oy[1]);
    CHECK(ox[2] == 4095 && oy[2] == 4095, "t3 (5140,-150) -> %d,%d", ox[2], oy[2]);

    /* 无效指（touch_major==0）跳过；部分指块报告合法（38 + 2*28） */
    const int16_t fx2[] = {1000, 0, -2000};
    const int16_t fy2[] = {2000, 0, -100};
    const uint16_t tm2[] = {80, 0, 40};   /* 第 2 个无效 */
    n = build_report(MT2_KIND_TYPE3, 3, fx2, fy2, tm2, 3, 0, rep, sizeof(rep));
    CHECK(n == 38 + 3 * 28, "t3 partial len %d", n);
    cnt = mt2_parse_report(MT2_KIND_TYPE3, rep, n, ox, oy, &btn);
    CHECK(cnt == 2, "t3 skip invalid cnt=%d", cnt);
    CHECK(ox[0] == 2358 && oy[0] == 2791, "t3 (1000,2000) -> %d,%d", ox[0], oy[0]);
    CHECK(ox[1] == 1099 && oy[1] == 4065, "t3 (-2000,-100) -> %d,%d", ox[1], oy[1]);
    CHECK(btn == 0, "t3 btn0");

    /* 非法长度 */
    CHECK(mt2_parse_report(MT2_KIND_TYPE3, rep, 37, ox, oy, &btn) == -3, "len 37 reject");
    CHECK(mt2_parse_report(MT2_KIND_TYPE3, rep, 40, ox, oy, &btn) == -3, "len 40 reject");
    CHECK(mt2_parse_report(MT2_KIND_TYPE3, rep, 486 + 28, ox, oy, &btn) == -4, "17 finger blocks reject");
    CHECK(mt2_parse_report(MT2_KIND_NONE, rep, n, ox, oy, &btn) == -2, "kind none reject");
    CHECK(mt2_parse_report(MT2_KIND_TYPE3, NULL, n, ox, oy, &btn) == -1, "null reject");
    /* 0 指块（38B 头）合法 */
    CHECK(mt2_parse_report(MT2_KIND_TYPE3, rep, 38, ox, oy, &btn) == 0, "t3 header only");
}

static void test_parse_type4(void)
{
    uint8_t rep[600];
    const int16_t fx[] = {0, 1000, 4620};
    const int16_t fy[] = {0, 2000, 6600};
    const uint16_t tm[] = {100, 80, 50};
    int n = build_report(MT2_KIND_TYPE4, 16, fx, fy, tm, 3, 1, rep, sizeof(rep));
    CHECK(n == 526, "t4 report len %d", n);
    int16_t ox[16], oy[16]; uint8_t btn = 0;
    int cnt = mt2_parse_report(MT2_KIND_TYPE4, rep, n, ox, oy, &btn);
    CHECK(cnt == 3, "t4 valid cnt=%d", cnt);
    CHECK(btn == 1, "t4 button");
    CHECK(ox[0] == 1943 && oy[0] == 3976, "t4 (0,0) -> %d,%d", ox[0], oy[0]);
    CHECK(ox[1] == 2346 && oy[1] == 2807, "t4 (1000,2000) -> %d,%d", ox[1], oy[1]);
    CHECK(ox[2] == 3803 && oy[2] == 119, "t4 (4620,6600) -> %d,%d", ox[2], oy[2]);

    /* 1 指块：46 + 30 = 76 */
    const int16_t fx2[] = {-2000};
    const int16_t fy2[] = {-100};
    const uint16_t tm2[] = {10};
    n = build_report(MT2_KIND_TYPE4, 1, fx2, fy2, tm2, 1, 0, rep, sizeof(rep));
    CHECK(n == 76, "t4 partial len %d", n);
    cnt = mt2_parse_report(MT2_KIND_TYPE4, rep, n, ox, oy, &btn);
    CHECK(cnt == 1 && ox[0] == 1138 && oy[0] == 4035, "t4 (-2000,-100) -> %d,%d", ox[0], oy[0]);
    CHECK(mt2_parse_report(MT2_KIND_TYPE4, rep, 47, ox, oy, &btn) == -3, "t4 len 47 reject");
    CHECK(mt2_parse_report(MT2_KIND_TYPE4, rep, 46, ox, oy, &btn) == 0, "t4 header only ok");
}

static void test_pack_bytes(void)
{
    uint8_t out[MT2_FRAME_LEN];
    uint16_t x[5] = {100, 0, 4095, 0, 0};
    uint16_t y[5] = {200, 0, 0, 0, 0};
    const uint8_t exp1[20] = {
        0xa1,0x07,0x01,0x05,0x04,0x64,0x80,0x0c,0x00,0x00,0x00,
        0xff,0x0f,0x00,0x00,0x00,0x00,0x00,0x00,0x00
    };
    mt2_pack_frame(7, 1, 0b00101, 0b00100, x, y, out);
    CHECK(memcmp(out, exp1, 20) == 0, "pack_frame exp1 mismatch: %02x %02x %02x %02x", out[0], out[1], out[2], out[3]);

    uint16_t x2[5] = {0, 4095, 123, 789, 4000};
    uint16_t y2[5] = {0, 4095, 456, 321, 10};
    const uint8_t exp2[20] = {
        0xa1,0xff,0x00,0x1f,0x1f,0x00,0x00,0x00,0xff,0xff,0xff,
        0x7b,0x80,0x1c,0x15,0x13,0x14,0xa0,0xaf,0x00
    };
    mt2_pack_frame(255, 0, 0b11111, 0b11111, x2, y2, out);
    CHECK(memcmp(out, exp2, 20) == 0, "pack_frame exp2 mismatch");

    uint8_t exp3[20] = {0xa1};
    memset(exp3 + 1, 0, 19);
    mt2_pack_frame(0, 0, 0, 0, NULL, NULL, out);
    CHECK(memcmp(out, exp3, 20) == 0, "pack_frame empty mismatch");

    /* new 不能超出 present；x/y 钳制 4095 */
    uint16_t x3[5] = {9999, 0, 0, 0, 0};
    uint16_t y3[5] = {9999, 0, 0, 0, 0};
    mt2_pack_frame(1, 0, 0b001, 0b111, x3, y3, out);
    CHECK(out[3] == 0b001 && out[4] == 0b001, "new masked to present");
    CHECK(out[5] == 0xFF && out[6] == 0xFF && out[7] == 0xFF, "clamp 4095 -> %02x %02x %02x", out[5], out[6], out[7]);
}

static void test_build_and_debounce(void)
{
    mt2_tx_state_t tx;
    memset(&tx, 0, sizeof(tx));
    uint8_t out[MT2_FRAME_LEN];
    mt2_touch_state_t st;
    memset(&st, 0, sizeof(st));
    st.present = 0b00101;
    st.button = 1;
    st.x[0] = 100; st.y[0] = 200;
    st.x[2] = 4095; st.y[2] = 0;

    /* tick1: 首次出现 → new=present；按键尚未稳定 */
    mt2_build_frame(&tx, &st, 2, out);
    CHECK(out[0] == 0xA1 && out[1] == 0 && out[2] == 0 && out[3] == 0b101 && out[4] == 0b101,
          "tick1 hdr %02x %02x %02x %02x %02x", out[0], out[1], out[2], out[3], out[4]);
    CHECK(out[5] == 100 && out[6] == 0x80 && out[7] == 0x0c, "tick1 slot0 bytes %02x %02x %02x", out[5], out[6], out[7]);
    CHECK(out[11] == 0xff && out[12] == 0x0f && out[13] == 0x00, "tick1 slot2 bytes %02x %02x %02x", out[11], out[12], out[13]);

    /* tick2: 按键稳定生效，new=0 */
    mt2_build_frame(&tx, &st, 2, out);
    CHECK(out[1] == 1 && out[2] == 1 && out[3] == 0b101 && out[4] == 0b000,
          "tick2 hdr %02x %02x %02x %02x %02x", out[0], out[1], out[2], out[3], out[4]);

    /* 抬手 tick3: present=0, new=0 */
    st.present = 0; st.button = 0;
    mt2_build_frame(&tx, &st, 2, out);
    CHECK(out[1] == 2 && out[2] == 1 && out[3] == 0 && out[4] == 0, "tick3 lift hdr");
    /* 释放去抖：再 1 tick 后按键归 0 */
    mt2_build_frame(&tx, &st, 2, out);
    CHECK(out[1] == 3 && out[2] == 0, "tick4 release");
    /* 落指新帧 tick5: new=present */
    st.present = 0b00100; st.x[2] = 4095; st.y[2] = 0;
    mt2_build_frame(&tx, &st, 2, out);
    CHECK(out[1] == 4 && out[3] == 0b100 && out[4] == 0b100, "tick5 new finger");

    /* 空帧 */
    uint8_t eout[MT2_FRAME_LEN];
    mt2_build_empty_frame(&tx, eout);
    CHECK(eout[0] == 0xA1 && eout[1] == 5 && eout[2] == 0 && eout[3] == 0 && eout[4] == 0, "empty frame");
    mt2_build_empty_frame(&tx, eout);
    CHECK(eout[1] == 6, "empty frame seq wraps/inc");
}

static void test_slots(void)
{
    mt2_tracker_t tr;
    memset(&tr, 0, sizeof(tr));
    mt2_touch_state_t st;
    uint8_t rep[600];
    int n;

    /* 两指：A 在 raw(1000,2000) -> (2358,2791)，B 在 raw(-1000,4000) -> (1519,1577) */
    const int16_t fx1[] = {1000, -1000};
    const int16_t fy1[] = {2000, 4000};
    const uint16_t tm1[] = {50, 50};
    n = build_report(MT2_KIND_TYPE3, 16, fx1, fy1, tm1, 2, 0, rep, sizeof(rep));
    CHECK(mt2_process_report(&tr, MT2_KIND_TYPE3, rep, n, &st) == 0, "slots r1");
    CHECK(st.present == 0b11 && st.fingers == 2, "r1 present=%02x fingers=%u", st.present, st.fingers);
    CHECK(st.x[0] == 2358 && st.y[0] == 2791, "r1 slot0 %d,%d", st.x[0], st.y[0]);
    CHECK(st.x[1] == 1519 && st.y[1] == 1577, "r1 slot1 %d,%d", st.x[1], st.y[1]);

    /* A 抬起，只剩 B：B 应保持在槽位 1，槽位 0 释放 */
    const int16_t fx2[] = {-1000};
    const int16_t fy2[] = {4000};
    const uint16_t tm2[] = {50};
    n = build_report(MT2_KIND_TYPE3, 16, fx2, fy2, tm2, 1, 0, rep, sizeof(rep));
    CHECK(mt2_process_report(&tr, MT2_KIND_TYPE3, rep, n, &st) == 0, "slots r2");
    CHECK(st.present == 0b10, "r2 present=%02x (expect 02)", st.present);
    CHECK(st.x[1] == 1519 && st.y[1] == 1577, "r2 B stays slot1");

    /* B 回到双指状态：A 应在槽位 0、B 在槽位 1 */
    n = build_report(MT2_KIND_TYPE3, 16, fx1, fy1, tm1, 2, 0, rep, sizeof(rep));
    CHECK(mt2_process_report(&tr, MT2_KIND_TYPE3, rep, n, &st) == 0, "slots r3");
    CHECK(st.present == 0b11 && st.x[0] == 2358 && st.x[1] == 1519, "r3 restored");

    /* 6 指：只取前 5 个槽位，fingers 仍为 6 */
    const int16_t fx4[] = {0, 500, 1000, 1500, 2000, 2500};
    const int16_t fy4[] = {0, 500, 1000, 1500, 2000, 2500};
    const uint16_t tm4[] = {50, 50, 50, 50, 50, 50};
    n = build_report(MT2_KIND_TYPE3, 16, fx4, fy4, tm4, 6, 0, rep, sizeof(rep));
    CHECK(mt2_process_report(&tr, MT2_KIND_TYPE3, rep, n, &st) == 0, "slots r4");
    CHECK(st.present == 0x1F && st.fingers == 6, "r4 present=%02x fingers=%u", st.present, st.fingers);

    /* 非法长度不得污染 tracker/output */
    mt2_tracker_t before = tr;
    mt2_touch_state_t st_before = st;
    CHECK(mt2_process_report(&tr, MT2_KIND_TYPE4, rep, 100, &st) == -3, "r5 bad len");
    CHECK(memcmp(&tr, &before, sizeof(tr)) == 0 && memcmp(&st, &st_before, sizeof(st)) == 0, "r5 state unchanged on error");
}

int main(void)
{
    test_kind_and_totals();
    test_parse_type3();
    test_parse_type4();
    test_pack_bytes();
    test_build_and_debounce();
    test_slots();
    printf("mt2_core_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
