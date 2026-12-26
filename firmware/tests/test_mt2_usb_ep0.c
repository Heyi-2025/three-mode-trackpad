/*
 * 阶段二 EP0 请求处理核心离线自测（Mac 系统 clang，不依赖 WCH SDK）：
 *   common/mt2_usb_ep0.c  USB 标准请求 / HID 类请求 / Apple 私有 Feature 握手（含 Report ID 规则）
 * 行为依据：阶段一已验收固件 TinyUSB 枚举 + touch_probe_main.c 的 Feature GET/SET 回调。
 * 运行：tests/run_host_tests.sh（第 4 个用例）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "mt2_usb_ep0.h"

static int g_pass = 0, g_fail = 0;

#define CHECK(cond, ...) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

/* ---------------- 输出捕获 ---------------- */

typedef struct {
    uint8_t data[64][64];
    int     len[64];
    int     count;
} cap_t;

static void cap_emit(void *ctx, const uint8_t *wire, int len)
{
    cap_t *c = (cap_t *)ctx;
    if (c->count >= 64) return;
    if (len > 64) len = 64;
    memcpy(c->data[c->count], wire, (size_t)len);
    c->len[c->count] = len;
    c->count++;
}

/* ---------------- 模拟主机控制传输 ---------------- */

typedef struct {
    mt2_app_t     app;
    mt2_usb_ep0_t ep0;
    cap_t         cap;
} sim_t;

static void sim_init(sim_t *s)
{
    memset(s, 0, sizeof(*s));
    mt2_app_init(&s->app, cap_emit, &s->cap);
    mt2_usb_ep0_init(&s->ep0, &s->app);
}

static void make_setup(uint8_t s[8], uint8_t bm, uint8_t req, uint16_t val, uint16_t idx, uint16_t len)
{
    s[0] = bm; s[1] = req;
    s[2] = (uint8_t)(val & 0xFF); s[3] = (uint8_t)(val >> 8);
    s[4] = (uint8_t)(idx & 0xFF); s[5] = (uint8_t)(idx >> 8);
    s[6] = (uint8_t)(len & 0xFF); s[7] = (uint8_t)(len >> 8);
}

typedef struct {
    mt2_ep0_res_t res;
    uint8_t       data[256];
    int           len;      /* 收到的 IN 数据总长（不含 ZLP） */
    int           packets;  /* 平台需要发的包数（含 ZLP） */
    int           zlps;
} in_xfer_t;

/* 完整跑一次控制 IN：SETUP → 逐包 tx_next 直到 -1（setup 后 tx_next 直接 -1 表示要发 ZLP） */
static in_xfer_t ctrl_in(sim_t *s, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx,
                         uint16_t wlen, uint32_t now)
{
    in_xfer_t x;
    memset(&x, 0, sizeof(x));
    uint8_t setup[8];
    make_setup(setup, bm, req, val, idx, wlen);

    x.res = mt2_usb_ep0_setup(&s->ep0, setup, now);
    if (x.res != MT2_EP0_TX) return x;

    uint8_t pkt[64];
    int n = mt2_usb_ep0_tx_next(&s->ep0, pkt, 64);
    if (n < 0) {
        /* setup 后立刻要 ZLP（无数据阶段 / wLength=0 的 TX 状态包） */
        x.packets++;
        x.zlps++;
        return x;
    }
    for (;;) {
        if (n == 0) {
            x.packets++;
            x.zlps++;
        } else {
            x.packets++;
            if (x.len + n <= (int)sizeof(x.data)) {
                memcpy(x.data + x.len, pkt, (size_t)n);
                x.len += n;
            }
        }
        if (!mt2_usb_ep0_tx_pending(&s->ep0)) break;
        n = mt2_usb_ep0_tx_next(&s->ep0, pkt, 64);
        if (n < 0) break;
    }
    return x;
}

/* 一次无数据 OUT 控制写：SETUP → 平台应发状态 ZLP（tx_next 返回 -1） */
static mt2_ep0_res_t ctrl_nodata(sim_t *s, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx)
{
    uint8_t setup[8];
    make_setup(setup, bm, req, val, idx, 0);
    mt2_ep0_res_t r = mt2_usb_ep0_setup(&s->ep0, setup, 0);
    if (r == MT2_EP0_TX) {
        uint8_t pkt[64];
        int n = mt2_usb_ep0_tx_next(&s->ep0, pkt, 64);
        CHECK(n == -1, "no-data OUT: tx_next -1 (ZLP status), got %d", n);
    }
    return r;
}

/* 一次带数据 OUT 控制写：SETUP → 按 64B 分包含数据 → 返回 out_packet 最终结果 */
static bool ctrl_out(sim_t *s, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx,
                     const uint8_t *data, uint16_t len, uint32_t now, mt2_ep0_res_t *res_out)
{
    uint8_t setup[8];
    make_setup(setup, bm, req, val, idx, len);
    mt2_ep0_res_t r = mt2_usb_ep0_setup(&s->ep0, setup, now);
    if (res_out) *res_out = r;
    if (r != MT2_EP0_RX) {
        if (r == MT2_EP0_TX) {
            uint8_t pkt[64];
            (void)mt2_usb_ep0_tx_next(&s->ep0, pkt, 64);
        }
        return false;
    }
    bool done = false;
    int off = 0;
    while (off < (int)len) {
        int n = (int)len - off;
        if (n > 64) n = 64;
        done = mt2_usb_ep0_out_packet(&s->ep0, data + off, n, now);
        off += n;
    }
    return done;
}

/* 常见标准请求快捷方式 */
static in_xfer_t get_desc(sim_t *s, uint8_t dtype, uint8_t idx, uint16_t iface, uint16_t wlen)
{
    return ctrl_in(s, 0x80, 0x06, (uint16_t)(((uint16_t)dtype << 8) | idx), iface, wlen, 0);
}

static in_xfer_t get_report(sim_t *s, uint8_t iface, uint8_t rtype, uint8_t rid, uint16_t wlen)
{
    return ctrl_in(s, 0xA1, 0x01, (uint16_t)(((uint16_t)rtype << 8) | rid), iface, wlen, 0);
}

static bool set_report(sim_t *s, uint8_t iface, uint8_t rtype, uint8_t rid,
                       const uint8_t *data, uint16_t len, uint32_t now)
{
    return ctrl_out(s, 0x21, 0x09, (uint16_t)(((uint16_t)rtype << 8) | rid), iface,
                    data, len, now, NULL);
}

/* ===================================================================== */
/* 1. 设备/配置/字符串/限定符/其他速度/HID/报告描述符                        */
/* ===================================================================== */

static void test_ep0_descriptors(void)
{
    sim_t s;
    sim_init(&s);

    /* DEVICE：18B，VID 05AC PID 0265 bcdDevice 0871 bMaxPacketSize0 64 */
    in_xfer_t x = get_desc(&s, 0x01, 0, 0, 64);
    CHECK(x.res == MT2_EP0_TX, "GET DEVICE returns TX");
    CHECK(x.len == 18 && memcmp(x.data, mt2_device_desc, 18) == 0, "device desc 18B exact (len=%d)", x.len);
    CHECK(x.packets == 1 && x.zlps == 0, "device desc one short packet (packets=%d zlps=%d)", x.packets, x.zlps);
    CHECK(x.data[8] == 0xAC && x.data[9] == 0x05 && x.data[10] == 0x65 && x.data[11] == 0x02 &&
          x.data[12] == 0x71 && x.data[13] == 0x08 && x.data[7] == 0x40,
          "device desc identity bytes");
    CHECK(!s.ep0.tx_active, "tx inactive after transfer");

    /* DEVICE wLength 8：截断到 8 */
    x = get_desc(&s, 0x01, 0, 0, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 8 && memcmp(x.data, mt2_device_desc, 8) == 0,
          "device desc truncated to wLength 8 (len=%d)", x.len);

    /* DEVICE wLength 0：TX 状态，ZLP */
    x = get_desc(&s, 0x01, 0, 0, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 0 && x.zlps == 1, "wLength=0 -> ZLP (zlps=%d)", x.zlps);

    /* DEVICE idx != 0 → STALL */
    CHECK(get_desc(&s, 0x01, 1, 0, 64).res == MT2_EP0_STALL, "DEVICE idx=1 STALL");

    /* CONFIG：wLength 64 → 第一包 64B（66>64 截到 wLength=64，无 ZLP） */
    x = get_desc(&s, 0x02, 0, 0, 64);
    CHECK(x.res == MT2_EP0_TX, "GET CONFIG TX");
    CHECK(x.len == 64 && memcmp(x.data, mt2_config_desc, 64) == 0, "config first 64B (len=%d)", x.len);
    CHECK(x.packets == 1 && x.zlps == 0, "config wLength=64 exactly one full packet (no ZLP)");

    /* CONFIG 完整：wLength 255 → 64 + 2 两包，共 66B */
    x = get_desc(&s, 0x02, 0, 0, 255);
    CHECK(x.res == MT2_EP0_TX && x.len == MT2_CONFIG_DESC_LEN &&
          memcmp(x.data, mt2_config_desc, MT2_CONFIG_DESC_LEN) == 0,
          "config full 66B (len=%d)", x.len);
    CHECK(x.packets == 2 && x.zlps == 0, "config 66B -> 64+2 packets (packets=%d zlps=%d)",
          x.packets, x.zlps);
    CHECK(get_desc(&s, 0x02, 1, 0, 255).res == MT2_EP0_STALL, "CONFIG idx=1 STALL");

    /* STRING 0：LANGID 0x0409 */
    x = get_desc(&s, 0x03, 0, 0, 255);
    CHECK(x.res == MT2_EP0_TX && x.len == 4 && x.data[0] == 0x04 && x.data[1] == 0x03 &&
          x.data[2] == 0x09 && x.data[3] == 0x04, "string 0 LANGID 0409");
    /* STRING 1：Apple Inc. */
    {
        uint8_t exp[64];
        int el = mt2_hid_string_desc(mt2_str_manufacturer, exp, 64);
        x = get_desc(&s, 0x03, 1, 0, 255);
        CHECK(x.res == MT2_EP0_TX && x.len == el && memcmp(x.data, exp, (size_t)el) == 0,
              "string 1 Apple Inc. (len=%d exp=%d)", x.len, el);
        CHECK(x.data[0] == 0x16 && x.data[1] == 0x03 && x.data[2] == 'A' && x.data[3] == 0x00,
              "string 1 header/UTF16LE");
    }
    /* STRING 2：Magic Trackpad；STRING 4 同一内容；STRING 5：Actuator */
    {
        uint8_t e2[64], e5[64];
        int l2 = mt2_hid_string_desc(mt2_str_product, e2, 64);
        int l5 = mt2_hid_string_desc(mt2_str_actuator, e5, 64);
        x = get_desc(&s, 0x03, 2, 0, 255);
        CHECK(x.res == MT2_EP0_TX && x.len == l2 && memcmp(x.data, e2, (size_t)l2) == 0,
              "string 2 Magic Trackpad");
        x = get_desc(&s, 0x03, 4, 0, 255);
        CHECK(x.res == MT2_EP0_TX && x.len == l2 && memcmp(x.data, e2, (size_t)l2) == 0,
              "string 4 same as product (if0 iInterface)");
        x = get_desc(&s, 0x03, 5, 0, 255);
        CHECK(x.res == MT2_EP0_TX && x.len == l5 && memcmp(x.data, e5, (size_t)l5) == 0,
              "string 5 Magic Trackpad Actuator");
        /* STRING 3：序列号（CH585M EVT02 标识） */
        uint8_t e3[64];
        int l3 = mt2_hid_string_desc(mt2_str_serial, e3, 64);
        x = get_desc(&s, 0x03, 3, 0, 255);
        CHECK(x.res == MT2_EP0_TX && x.len == l3 && memcmp(x.data, e3, (size_t)l3) == 0,
              "string 3 serial (%s len=%d)", mt2_str_serial, x.len);
        CHECK(x.data[0] == l3 && x.data[1] == 0x03, "serial desc length byte");
    }
    /* STRING 截断 wLength 10 */
    x = get_desc(&s, 0x03, 1, 0, 10);
    CHECK(x.res == MT2_EP0_TX && x.len == 10 && memcmp(x.data, "\x16\x03", 2) == 0,
          "string 1 truncated to 10 (len=%d)", x.len);
    /* STRING 未知索引 → STALL */
    CHECK(get_desc(&s, 0x03, 6, 0, 255).res == MT2_EP0_STALL, "string idx 6 STALL");

    /* 两板均只运行在全速，未提供高速配置。 */
    CHECK(get_desc(&s, 0x06, 0, 0, 10).res == MT2_EP0_STALL, "FS qualifier STALL");
    CHECK(get_desc(&s, 0x07, 0, 0, 255).res == MT2_EP0_STALL, "FS other speed STALL");

    /* HID 描述符（0x21）：if0 @18 / if1 @43，各 9B */
    x = get_desc(&s, 0x21, 0, 0, 64);
    CHECK(x.res == MT2_EP0_TX && x.len == 9 && memcmp(x.data, mt2_config_desc + 18, 9) == 0,
          "HID desc if0 9B (len=%d)", x.len);
    CHECK(x.data[2] == 0x11 && x.data[3] == 0x01 && x.data[5] == 0x01 && x.data[7] == 0x6E,
          "HID desc if0 bcdHID 1.11 / report len 110");
    x = get_desc(&s, 0x21, 0, 1, 64);
    CHECK(x.res == MT2_EP0_TX && x.len == 9 && memcmp(x.data, mt2_config_desc + 43, 9) == 0,
          "HID desc if1 9B (len=%d)", x.len);
    CHECK(x.data[7] == 0x24, "HID desc if1 report len 36");
    CHECK(get_desc(&s, 0x21, 0, 2, 64).res == MT2_EP0_STALL, "HID desc iface 2 STALL");

    /* REPORT 描述符（0x22）：if0 110B（64+46）/ if1 36B */
    x = get_desc(&s, 0x22, 0, 0, 128);
    CHECK(x.res == MT2_EP0_TX && x.len == MT2_REPORT_DESC_LEN &&
          memcmp(x.data, mt2_report_desc_if0, MT2_REPORT_DESC_LEN) == 0,
          "report desc if0 110B (len=%d)", x.len);
    CHECK(x.packets == 2 && x.zlps == 0, "report desc if0 64+46 (packets=%d zlps=%d)", x.packets, x.zlps);
    x = get_desc(&s, 0x22, 0, 1, 128);
    CHECK(x.res == MT2_EP0_TX && x.len == MT2_ACTUATOR_REPORT_DESC_LEN &&
          memcmp(x.data, mt2_report_desc_if1, MT2_ACTUATOR_REPORT_DESC_LEN) == 0,
          "report desc if1 36B (len=%d)", x.len);
    x = get_desc(&s, 0x22, 0, 0, 64);
    CHECK(x.res == MT2_EP0_TX && x.len == 64 && memcmp(x.data, mt2_report_desc_if0, 64) == 0 &&
          x.zlps == 0, "report desc if0 wLength 64 -> exactly 64B no ZLP");
    CHECK(get_desc(&s, 0x22, 0, 2, 128).res == MT2_EP0_STALL, "report desc iface 2 STALL");
    CHECK(get_desc(&s, 0x99, 0, 0, 64).res == MT2_EP0_STALL, "unknown desc type STALL");
    /* 方向错（OUT 的 GET_DESCRIPTOR）→ STALL */
    CHECK(ctrl_nodata(&s, 0x00, 0x06, 0x0100, 0) == MT2_EP0_STALL, "GET_DESCRIPTOR OUT dir STALL");
    /* SET_DESCRIPTOR → STALL */
    CHECK(ctrl_nodata(&s, 0x00, 0x07, 0x0100, 0) == MT2_EP0_STALL, "SET_DESCRIPTOR STALL");
}

/* ===================================================================== */
/* 2. 地址 / 配置 / 接口 / 状态 / 端点 HALT / 不支持请求                      */
/* ===================================================================== */

static void test_ep0_standard_requests(void)
{
    sim_t s;
    sim_init(&s);
    in_xfer_t x;

    /* SET_ADDRESS */
    uint8_t addr = 0;
    CHECK(!mt2_usb_ep0_take_addr(&s.ep0, &addr), "no pending addr initially");
    CHECK(ctrl_nodata(&s, 0x00, 0x05, 0x0012, 0) == MT2_EP0_TX, "SET_ADDRESS TX status");
    CHECK(s.ep0.addr == 0x12 && s.ep0.addr_pending, "addr recorded 0x12 pending");
    CHECK(mt2_usb_ep0_take_addr(&s.ep0, &addr) && addr == 0x12, "take_addr -> 0x12");
    CHECK(!s.ep0.addr_pending && !mt2_usb_ep0_take_addr(&s.ep0, &addr), "take_addr once only");
    CHECK(ctrl_nodata(&s, 0x00, 0x05, 0x0080, 0) == MT2_EP0_STALL, "SET_ADDRESS 0x80 STALL");
    CHECK(ctrl_nodata(&s, 0x00, 0x05, 0x0000, 0) == MT2_EP0_TX && s.ep0.addr == 0, "SET_ADDRESS 0 ok");
    (void)mt2_usb_ep0_take_addr(&s.ep0, &addr);

    /* GET/SET_CONFIGURATION */
    x = ctrl_in(&s, 0x80, 0x08, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0, "GET_CONFIG default 0");
    CHECK(ctrl_nodata(&s, 0x00, 0x09, 0x0001, 0) == MT2_EP0_TX, "SET_CONFIG 1 ok");
    CHECK(s.ep0.config == 1 && s.ep0.configured == 1, "config=1 configured");
    x = ctrl_in(&s, 0x80, 0x08, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 1, "GET_CONFIG -> 1");
    CHECK(ctrl_nodata(&s, 0x00, 0x09, 0x0002, 0) == MT2_EP0_STALL, "SET_CONFIG 2 STALL");
    CHECK(s.ep0.config == 1, "config stays 1 after rejected SET_CONFIG");
    CHECK(ctrl_nodata(&s, 0x00, 0x09, 0x0000, 0) == MT2_EP0_TX, "SET_CONFIG 0 ok");
    CHECK(s.ep0.config == 0 && s.ep0.configured == 0, "config=0");

    /* GET/SET_INTERFACE */
    x = ctrl_in(&s, 0x81, 0x0A, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0, "GET_INTERFACE if0 alt 0");
    x = ctrl_in(&s, 0x81, 0x0A, 0, 1, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0, "GET_INTERFACE if1 alt 0");
    CHECK(ctrl_in(&s, 0x81, 0x0A, 0, 2, 1, 0).res == MT2_EP0_STALL, "GET_INTERFACE if2 STALL");
    CHECK(ctrl_nodata(&s, 0x01, 0x0B, 0, 1) == MT2_EP0_TX, "SET_INTERFACE if1 alt0 ok");
    CHECK(ctrl_nodata(&s, 0x01, 0x0B, 1, 0) == MT2_EP0_STALL, "SET_INTERFACE alt1 STALL");
    CHECK(ctrl_nodata(&s, 0x01, 0x0B, 0, 2) == MT2_EP0_STALL, "SET_INTERFACE if2 STALL");

    /* GET_STATUS */
    x = ctrl_in(&s, 0x80, 0x00, 0, 0, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 2 && x.data[0] == 0 && x.data[1] == 0, "GET_STATUS device 0");
    x = ctrl_in(&s, 0x81, 0x00, 0, 1, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 2 && x.data[0] == 0 && x.data[1] == 0, "GET_STATUS if1 0");
    CHECK(ctrl_in(&s, 0x81, 0x00, 0, 2, 2, 0).res == MT2_EP0_STALL, "GET_STATUS if2 STALL");
    x = ctrl_in(&s, 0x82, 0x00, 0, 0x81, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 2 && x.data[0] == 0 && x.data[1] == 0, "GET_STATUS ep81 0");
    CHECK(ctrl_in(&s, 0x82, 0x00, 0, 0x83, 2, 0).res == MT2_EP0_STALL, "GET_STATUS unknown ep STALL");

    /* 端点 HALT：SET_FEATURE / GET_STATUS / CLEAR_FEATURE */
    CHECK(!mt2_usb_ep0_ep_halted(&s.ep0, 0x81), "ep81 not halted");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0000, 0x81) == MT2_EP0_TX, "SET_FEATURE halt ep81");
    CHECK(mt2_usb_ep0_ep_halted(&s.ep0, 0x81) && !mt2_usb_ep0_ep_halted(&s.ep0, 0x02),
          "ep81 halted only");
    x = ctrl_in(&s, 0x82, 0x00, 0, 0x81, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.data[0] == 1 && x.data[1] == 0, "GET_STATUS ep81 -> halt 1");
    x = ctrl_in(&s, 0x82, 0x00, 0, 0x02, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.data[0] == 0, "GET_STATUS ep02 still 0");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0000, 0x82) == MT2_EP0_TX && mt2_usb_ep0_ep_halted(&s.ep0, 0x82),
          "SET_FEATURE halt ep82");
    CHECK(ctrl_nodata(&s, 0x02, 0x01, 0x0000, 0x81) == MT2_EP0_TX && !mt2_usb_ep0_ep_halted(&s.ep0, 0x81),
          "CLEAR_FEATURE halt ep81");
    x = ctrl_in(&s, 0x82, 0x00, 0, 0x81, 2, 0);
    CHECK(x.res == MT2_EP0_TX && x.data[0] == 0, "GET_STATUS ep81 back to 0");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0000, 0x00) == MT2_EP0_STALL, "halt EP0 STALL");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0000, 0x83) == MT2_EP0_STALL, "halt unknown ep STALL");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0002, 0x81) == MT2_EP0_STALL, "endpoint sel 2 STALL");
    CHECK(ctrl_nodata(&s, 0x01, 0x03, 0x0000, 0) == MT2_EP0_STALL, "interface feature STALL");

    /* 设备未声明 REMOTE_WAKEUP；TEST_MODE STALL */
    CHECK(ctrl_nodata(&s, 0x00, 0x03, 0x0001, 0) == MT2_EP0_STALL, "SET_FEATURE remote wakeup STALL");
    CHECK(ctrl_nodata(&s, 0x00, 0x01, 0x0001, 0) == MT2_EP0_STALL, "CLEAR_FEATURE remote wakeup STALL");
    CHECK(ctrl_nodata(&s, 0x00, 0x03, 0x0002, 0) == MT2_EP0_STALL, "SET_FEATURE test mode STALL");
    CHECK(ctrl_nodata(&s, 0x00, 0x00, 0, 0) == MT2_EP0_STALL, "GET_STATUS with OUT dir STALL");
}

/* ===================================================================== */
/* 3. HID 类控制：IDLE / PROTOCOL / 不支持的类请求                         */
/* ===================================================================== */

static void test_ep0_hid_class_basic(void)
{
    sim_t s;
    sim_init(&s);
    in_xfer_t x;

    /* SET_IDLE / GET_IDLE per interface */
    CHECK(ctrl_nodata(&s, 0x21, 0x0A, 0x2500, 0) == MT2_EP0_TX, "SET_IDLE if0 0x25 ok");
    CHECK(s.ep0.idle[0] == 0x25 && s.ep0.idle[1] == 0, "idle[0]=0x25 idle[1]=0");
    x = ctrl_in(&s, 0xA1, 0x02, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0x25, "GET_IDLE if0 -> 0x25");
    CHECK(ctrl_nodata(&s, 0x21, 0x0A, 0x0A00, 1) == MT2_EP0_TX && s.ep0.idle[1] == 0x0A, "SET_IDLE if1 0x0A");
    x = ctrl_in(&s, 0xA1, 0x02, 0, 1, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0x0A, "GET_IDLE if1 -> 0x0A");
    CHECK(s.ep0.class_sets == 2 && s.ep0.class_gets == 2, "class counters (sets=%u gets=%u)",
          s.ep0.class_sets, s.ep0.class_gets);

    /* SET_PROTOCOL / GET_PROTOCOL */
    x = ctrl_in(&s, 0xA1, 0x03, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 1, "GET_PROTOCOL default report(1)");
    CHECK(ctrl_nodata(&s, 0x21, 0x0B, 0x0001, 0) == MT2_EP0_TX && s.ep0.protocol[0] == 1, "SET_PROTOCOL 1");
    x = ctrl_in(&s, 0xA1, 0x03, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.data[0] == 1, "GET_PROTOCOL -> report(1)");
    CHECK(ctrl_nodata(&s, 0x21, 0x0B, 0x0002, 0) == MT2_EP0_STALL, "SET_PROTOCOL 2 STALL");
    CHECK(ctrl_nodata(&s, 0x21, 0x0B, 0x0000, 1) == MT2_EP0_TX && s.ep0.protocol[1] == 0, "SET_PROTOCOL if1 0");

    /* 参数/方向/接口非法 */
    CHECK(ctrl_nodata(&s, 0x21, 0x0A, 0x1000, 2) == MT2_EP0_STALL, "SET_IDLE if2 STALL");
    CHECK(ctrl_nodata(&s, 0x21, 0x0B, 0x0001, 2) == MT2_EP0_STALL, "SET_PROTOCOL if2 STALL");
    CHECK(ctrl_in(&s, 0xA1, 0x02, 0, 2, 1, 0).res == MT2_EP0_STALL, "GET_IDLE if2 STALL");
    CHECK(ctrl_in(&s, 0xA1, 0x03, 0, 2, 1, 0).res == MT2_EP0_STALL, "GET_PROTOCOL if2 STALL");
    CHECK(ctrl_nodata(&s, 0x20, 0x0A, 0x2500, 0) == MT2_EP0_STALL, "class recipient device STALL");
    CHECK(ctrl_nodata(&s, 0x21, 0x0F, 0, 0) == MT2_EP0_STALL, "unknown class req STALL");
    CHECK(ctrl_nodata(&s, 0x21, 0x03, 0, 0) == MT2_EP0_STALL, "GET_PROTOCOL with OUT dir STALL");
    CHECK(ctrl_in(&s, 0xA1, 0x0A, 0x2500, 0, 0, 0).res == MT2_EP0_STALL, "SET_IDLE with IN dir STALL");
    /* vendor / 未知标准请求 */
    uint32_t st0 = s.ep0.stalls;
    CHECK(ctrl_in(&s, 0xC0, 0x01, 0, 0, 4, 0).res == MT2_EP0_STALL, "vendor IN STALL");
    CHECK(ctrl_nodata(&s, 0x40, 0x01, 0, 0) == MT2_EP0_STALL, "vendor OUT STALL");
    CHECK(ctrl_nodata(&s, 0x00, 0x0C, 0, 0) == MT2_EP0_STALL, "SYNCH_FRAME STALL");
    CHECK(ctrl_nodata(&s, 0x80, 0x0C, 0, 0) == MT2_EP0_STALL, "standard unknown 0x0C STALL");
    CHECK(s.ep0.stalls == st0 + 4, "stall counter +4 (got %u)", s.ep0.stalls - st0);
}

/* ===================================================================== */
/* 4. Apple 私有 Feature GET（含 Report ID 前插规则）                       */
/* ===================================================================== */

static void test_ep0_feature_get(void)
{
    sim_t s;
    sim_init(&s);
    in_xfer_t x;

    /* F00（rid=0）：不插 ID，响应仅 1 字节 0x01 */
    x = get_report(&s, 0, 0x03, 0x00, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0x01, "GET F00 -> {01} (len=%d)", x.len);
    CHECK(x.packets == 1 && x.zlps == 0, "GET F00 one packet");

    /* F01 默认 {99,00,02,00}：前插 rid=01 → [01 99 00 02 00] */
    x = get_report(&s, 0, 0x03, 0x01, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 5, "GET F01 len 5 (len=%d)", x.len);
    CHECK(x.data[0] == 0x01 && x.data[1] == 0x99 && x.data[2] == 0x00 &&
          x.data[3] == 0x02 && x.data[4] == 0x00, "GET F01 default with prefix");
    /* wLength 截断：wLength=3 → rid + 2B payload */
    x = get_report(&s, 0, 0x03, 0x01, 3);
    CHECK(x.res == MT2_EP0_TX && x.len == 3 && x.data[0] == 0x01 && x.data[1] == 0x99 &&
          x.data[2] == 0x00, "GET F01 wLength 3 -> [01 99 00]");
    /* TinyUSB 单字节特例，跳过 ID 返回 1B 负载 */
    x = get_report(&s, 0, 0x03, 0x01, 1);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == 0x99, "GET F01 wLength 1 -> [99]");

    /* F02 默认 0：前插 02 → [02 00] */
    x = get_report(&s, 0, 0x03, 0x02, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 2 && x.data[0] == 0x02 && x.data[1] == 0x00,
          "GET F02 -> [02 00]");

    /* FDB 75B：前插 DB → 76B，跨两包 64+12 */
    x = get_report(&s, 0, 0x03, 0xDB, 80);
    CHECK(x.res == MT2_EP0_TX && x.len == 1 + MT2_FEATURE_DB_LEN, "GET FDB len 76 (len=%d)", x.len);
    CHECK(x.data[0] == 0xDB && memcmp(x.data + 1, mt2_feature_db_if1, MT2_FEATURE_DB_LEN) == 0,
          "GET FDB payload = mt2_feature_db_if1");
    CHECK(x.packets == 2 && x.zlps == 0, "GET FDB 64+12 (packets=%d zlps=%d)", x.packets, x.zlps);
    /* 主机 wLength 只给 64：rid + 前 63B */
    x = get_report(&s, 0, 0x03, 0xDB, 64);
    CHECK(x.res == MT2_EP0_TX && x.len == 64 && x.data[0] == 0xDB &&
          memcmp(x.data + 1, mt2_feature_db_if1, 63) == 0 && x.zlps == 0,
          "GET FDB wLength 64 -> 64B no ZLP");

    /* F99 默认 {0,0} → [99 00 00] */
    x = get_report(&s, 0, 0x03, 0x99, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 3 && x.data[0] == 0x99 && x.data[1] == 0 && x.data[2] == 0,
          "GET F99 -> [99 00 00]");

    /* iface1 F21..F24 空：仅 ID 字节 */
    for (int rid = 0x21; rid <= 0x24; rid++) {
        x = get_report(&s, 1, 0x03, (uint8_t)rid, 8);
        CHECK(x.res == MT2_EP0_TX && x.len == 1 && x.data[0] == (uint8_t)rid,
              "GET if1 F%02X empty -> [id] (res=%d len=%d)", rid, (int)x.res, x.len);
    }

    /* 未支持：F55 if0 → app 返回 -1 → STALL；iface0 F21 也 STALL */
    CHECK(get_report(&s, 0, 0x03, 0x55, 8).res == MT2_EP0_STALL, "GET F55 if0 STALL");
    CHECK(strstr(s.app.log, "GET unsupported if0 rid=55") != NULL, "app logged unsupported GET");
    CHECK(get_report(&s, 0, 0x03, 0x21, 8).res == MT2_EP0_STALL, "GET F21 if0 STALL");
    CHECK(get_report(&s, 0, 0x03, 0x56, 8).res == MT2_EP0_STALL, "GET F56 if0 STALL");
    CHECK(get_report(&s, 0, 0x03, 0x57, 8).res == MT2_EP0_STALL, "GET F57 if0 STALL");
    CHECK(get_report(&s, 1, 0x03, 0x58, 8).res == MT2_EP0_STALL, "GET F58 if1 STALL");
    /* 非 FEATURE 类型（Input=1 / Output=2）→ STALL */
    CHECK(get_report(&s, 0, 0x01, 0x02, 8).res == MT2_EP0_STALL, "GET_REPORT Input type STALL");
    CHECK(get_report(&s, 0, 0x02, 0x02, 8).res == MT2_EP0_STALL, "GET_REPORT Output type STALL");
    /* 接口 2 / 方向错 / wLength 0 */
    CHECK(get_report(&s, 2, 0x03, 0x01, 8).res == MT2_EP0_STALL, "GET_REPORT iface 2 STALL");
    CHECK(ctrl_in(&s, 0x21, 0x01, 0x0301, 0, 8, 0).res == MT2_EP0_STALL, "GET_REPORT OUT dir request STALL");
    x = get_report(&s, 0, 0x03, 0x01, 0);
    CHECK(x.res == MT2_EP0_TX && x.len == 0, "GET_REPORT wLength 0 -> no data");

    /* FEE 日志：先通过 FEF 设偏移 0，再读（前置 ID FE，后 60B payload） */
    {
        uint8_t ef[3] = { 0xEF, 0x00, 0x00 };
        CHECK(set_report(&s, 0, 0x03, 0xEF, ef, 3, 0), "SET FEF {EF,0,0}");
    }
    CHECK(s.app.log_len > 60, "log has data (len=%u)", s.app.log_len);
    x = get_report(&s, 0, 0x03, 0xEE, 70);
    CHECK(x.res == MT2_EP0_TX && x.len == 61 && x.data[0] == 0xEE &&
          memcmp(x.data + 1, s.app.log, 60) == 0, "GET FEE -> [FE]+log[0..60) (len=%d)", x.len);
    /* 偏移 11：if1 读同一份日志 */
    {
        uint8_t ef[3] = { 0xEF, 11, 0 };
        CHECK(set_report(&s, 1, 0x03, 0xEF, ef, 3, 0), "SET if1 FEF {EF,11,0}");
    }
    CHECK(s.app.log_off == 11, "log_off=11");
    x = get_report(&s, 1, 0x03, 0xEE, 70);
    CHECK(x.res == MT2_EP0_TX && x.len == 61 && x.data[0] == 0xEE &&
          memcmp(x.data + 1, s.app.log + 11, 60) == 0, "GET if1 FEE from off 11");
}

/* ===================================================================== */
/* 5. Apple 私有 Feature SET（Report ID 剥离、两接口、多包 OUT、E1 命令）     */
/* ===================================================================== */

static void test_ep0_feature_set(void)
{
    sim_t s;
    sim_init(&s);
    in_xfer_t x;
    mt2_ep0_res_t r;

    uint8_t single = 1;
    CHECK(set_report(&s, 0, 3, 1, &single, 1, 0), "SET F01 [01]");
    CHECK(s.app.feat01[0] == 1 && s.ep0.class_sets == 1, "single selector kept, counted once");

    /* F01 2B 选择器 [01 DB] → 剥 01 → {DB} → feat01={DB,00,4B,00} */
    {
        uint8_t d[2] = { 0x01, 0xDB };
        CHECK(set_report(&s, 0, 0x03, 0x01, d, 2, 0), "SET F01 [01 DB] complete");
    }
    CHECK(s.app.feat01[0] == 0xDB && s.app.feat01[2] == 75 && s.app.feat01[3] == 0,
          "F01 after [01 DB]: %02X %02X %02X %02X", s.app.feat01[0], s.app.feat01[1],
          s.app.feat01[2], s.app.feat01[3]);
    x = get_report(&s, 0, 0x03, 0x01, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 5 && x.data[0] == 0x01 && x.data[1] == 0xDB &&
          x.data[2] == 0x00 && x.data[3] == 0x4B && x.data[4] == 0x00, "GET F01 after DB");

    /* F01 1B 形态 [DB]（主机没带 ID）：不剥，仍按 1B 选择器处理 */
    {
        uint8_t d[1] = { 0x99 };
        CHECK(set_report(&s, 0, 0x03, 0x01, d, 1, 0), "SET F01 [99] complete");
    }
    CHECK(s.app.feat01[0] == 0x99 && s.app.feat01[2] == 2, "F01 after [99]: len 2");

    /* F01 raw 4B（首字节非 0x01）：[02 33 44 55] 原样写入 */
    {
        uint8_t d[4] = { 0x02, 0x33, 0x44, 0x55 };
        CHECK(set_report(&s, 0, 0x03, 0x01, d, 4, 0), "SET F01 raw 4B");
    }
    CHECK(s.app.feat01[0] == 0x02 && s.app.feat01[1] == 0x33 &&
          s.app.feat01[2] == 0x44 && s.app.feat01[3] == 0x55, "F01 raw = 02 33 44 55");
    x = get_report(&s, 0, 0x03, 0x01, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 5 && x.data[1] == 0x02 && x.data[4] == 0x55,
          "GET F01 reflects raw");

    /* F02 启用：[02 01] → 剥 02 → MT on；GET F02 → [02 01] */
    {
        uint8_t d[2] = { 0x02, 0x01 };
        CHECK(set_report(&s, 0, 0x03, 0x02, d, 2, 0), "SET F02 [02 01]");
    }
    CHECK(mt2_emu_mt_enabled(&s.app.emu), "MT enabled via EP0");
    x = get_report(&s, 0, 0x03, 0x02, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 2 && x.data[0] == 0x02 && x.data[1] == 0x01,
          "GET F02 -> [02 01]");

    /* F99：不带 ID 形态 [98 3A]（首字节 != 0x99，不剥）→ feat99={98,3A} */
    {
        uint8_t d[2] = { 0x98, 0x3A };
        CHECK(set_report(&s, 0, 0x03, 0x99, d, 2, 0), "SET F99 [98 3A]");
    }
    CHECK(s.app.feat99[0] == 0x98 && s.app.feat99[1] == 0x3A, "F99 = 98 3A");
    x = get_report(&s, 0, 0x03, 0x99, 8);
    CHECK(x.res == MT2_EP0_TX && x.len == 3 && x.data[1] == 0x98 && x.data[2] == 0x3A,
          "GET F99 -> [99 98 3A]");

    /* if1 F21：带 ID [21 + 16B] → 剥 21 → 存 16B；GET → [21 + 16B] */
    {
        uint8_t d[17];
        d[0] = 0x21;
        for (int i = 0; i < 16; i++) d[1 + i] = (uint8_t)(0x40 + i);
        CHECK(set_report(&s, 1, 0x03, 0x21, d, 17, 0), "SET if1 F21 17B");
        CHECK(s.app.actuator_len[0] == 16 && s.app.actuator[0][0] == 0x40 &&
              s.app.actuator[0][15] == 0x4F, "F21 stored 16B");
        x = get_report(&s, 1, 0x03, 0x21, 32);
        CHECK(x.res == MT2_EP0_TX && x.len == 17 && x.data[0] == 0x21 && x.data[1] == 0x40 &&
              x.data[16] == 0x4F, "GET if1 F21 -> [21]+16B");
    }
    /* if1 F22：不带 ID 形态 [10..1F] 16B（首字节 0x10 != 0x22，不剥） */
    {
        uint8_t d[16];
        for (int i = 0; i < 16; i++) d[i] = (uint8_t)(0x10 + i);
        CHECK(set_report(&s, 1, 0x03, 0x22, d, 16, 0), "SET if1 F22 no-id 16B");
        CHECK(s.app.actuator_len[1] == 16 && s.app.actuator[1][15] == 0x1F, "F22 stored 16B");
    }
    /* if1 F24 多包 OUT（wLength 130 → 64+64+2）：带 ID + 129B，只存前 16B payload */
    {
        uint8_t d[130];
        d[0] = 0x24;
        for (int i = 1; i < 130; i++) d[i] = (uint8_t)(i & 0xFF);
        CHECK(set_report(&s, 1, 0x03, 0x24, d, 130, 0), "SET if1 F24 130B multi-packet OUT");
        CHECK(s.app.actuator_len[3] == 16 && s.app.actuator[3][0] == 1 && s.app.actuator[3][15] == 16,
              "F24 stored first 16B of payload");
        CHECK(strstr(s.app.log, "ACT SET F24 n=129") != NULL, "log ACT SET F24 n=129");
    }
    /* if0 F21：SET 忽略不报错（app 返回 0），GET 则 STALL */
    {
        uint8_t d[5] = { 0x21, 1, 2, 3, 4 };
        CHECK(set_report(&s, 0, 0x03, 0x21, d, 5, 0), "SET if0 F21 ignored but accepted");
    }
    CHECK(get_report(&s, 0, 0x03, 0x21, 8).res == MT2_EP0_STALL, "GET if0 F21 STALL");

    /* E1 mode 8：注入 20B 帧 [E1 08 + frame] → 剥 E1 → app mode 8 n=20 ok=1 */
    {
        uint8_t f[MT2_FRAME_LEN];
        uint16_t xs[5] = { 1000, 0, 0, 0, 0 }, ys[5] = { 2000, 0, 0, 0, 0 };
        mt2_pack_frame(0x33, 0, 0x01, 0x01, xs, ys, f);
        uint8_t d[1 + 1 + MT2_FRAME_LEN];
        d[0] = 0xE1; d[1] = 8;
        memcpy(d + 2, f, MT2_FRAME_LEN);
        uint32_t rx0 = s.app.rx_frames;
        CHECK(set_report(&s, 0, 0x03, 0xE1, d, (uint16_t)sizeof(d), 50), "SET E1 mode8");
        CHECK(s.app.rx_frames == rx0 + 1 && s.app.snap_valid && s.app.snap.seq == 0x33 &&
              s.app.snap.x[0] == 1000 && s.app.snap.y[0] == 2000, "E1 mode8 injected frame -> snapshot");
        CHECK(strstr(s.app.log, "REQ inject n=20 ok=1 bad=0") != NULL, "log REQ inject ok");
    }
    /* E1 mode 11：8B 鼠标注入 [E1 0B 01 10 F0] → cap 收到 8B 报告 */
    {
        uint8_t d[5] = { 0xE1, 11, 0x01, 0x10, 0xF0 };
        uint8_t exp[8];
        mt2_hid_build_mouse8(0x01, 16, -16, exp);
        int before = s.cap.count;
        CHECK(set_report(&s, 0, 0x03, 0xE1, d, 5, 60), "SET E1 mode11");
        CHECK(s.cap.count == before + 1 && s.cap.len[before] == 8 &&
              memcmp(s.cap.data[before], exp, 8) == 0, "E1 mode11 emitted 8B mouse wire");
    }
    /* E1 mode 1：reboot_req=1 */
    {
        uint8_t d[2] = { 0xE1, 1 };
        CHECK(set_report(&s, 0, 0x03, 0xE1, d, 2, 70), "SET E1 mode1");
        CHECK(s.app.reboot_req == 1, "reboot_req=1");
    }

    /* 不带 ID 的 E1（wValue rid=E1，但 payload 首字节不是 E1）→ app 看到 mode=11? 这里测 SET_REPORT 方向与空负载 */
    /* wLength=0 的 SET_REPORT(F02)：直接交空负载 → MT 关闭（TX 状态 ZLP） */
    r = ctrl_nodata(&s, 0x21, 0x09, 0x0302, 0);
    CHECK(r == MT2_EP0_TX && !mt2_emu_mt_enabled(&s.app.emu), "SET F02 wLength 0 -> MT off");

    /* OUTPUT 类型（2）：收下数据并完成，不影响 Feature 态 */
    {
        uint8_t d[4] = { 0x02, 0xAA, 0xBB, 0xCC };
        uint16_t f99 = s.app.feat99[0];
        CHECK(set_report(&s, 0, 0x02, 0x02, d, 4, 80), "SET_REPORT OUTPUT accepted");
        CHECK(s.app.feat99[0] == f99 && s.app.feat01[0] == 0x02, "OUTPUT report ignored by app");
    }
    /* Input 类型（1）：同样不崩、不交给 Feature 态 */
    {
        uint8_t d[2] = { 0x01, 0xFF };
        CHECK(set_report(&s, 0, 0x01, 0x01, d, 2, 80), "SET_REPORT Input type tolerated");
        CHECK(s.app.feat01[0] == 0x02, "Input report not treated as Feature");
    }
    /* wLength > 160 → STALL；方向错 → STALL；接口 2 → STALL */
    {
        uint8_t setup[8];
        make_setup(setup, 0x21, 0x09, 0x0301, 0, 200);
        CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_STALL, "SET_REPORT wLength 200 STALL");
        make_setup(setup, 0xA1, 0x09, 0x0301, 0, 2);
        CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_STALL, "SET_REPORT IN dir STALL");
        make_setup(setup, 0x21, 0x09, 0x0301, 2, 2);
        CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_STALL, "SET_REPORT iface 2 STALL");
    }

    /* OUT 分两包：[FEF, 60, 0] 拆成 1B + 2B（控制写允许小包） */
    {
        uint8_t setup[8];
        make_setup(setup, 0x21, 0x09, 0x03EF, 0, 3);
        CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_RX, "SET FEF RX");
        CHECK(!mt2_usb_ep0_out_packet(&s.ep0, (const uint8_t *)"\xEF", 1, 0), "OUT pkt1 1B not complete");
        CHECK(!s.ep0.out_done && s.ep0.out_got == 1, "out_got=1");
        CHECK(mt2_usb_ep0_out_packet(&s.ep0, (const uint8_t *)"\x3C\x00", 2, 0), "OUT pkt2 2B completes");
        CHECK(s.ep0.out_done && s.app.log_off == 60, "FEF split across packets -> log_off=60");
        /* 收齐后再塞包：被忽略 */
        CHECK(mt2_usb_ep0_out_packet(&s.ep0, (const uint8_t *)"\x99\x99", 2, 0), "extra OUT ignored");
        CHECK(s.app.log_off == 60, "log_off unchanged by extra OUT");
    }
}

/* ===================================================================== */
/* 6. 复位（总线复位 / 卸载）与请求中止                                    */
/* ===================================================================== */

static void test_ep0_reset_and_abort(void)
{
    sim_t s;
    sim_init(&s);
    in_xfer_t x;

    /* 建立各种状态 */
    CHECK(ctrl_nodata(&s, 0x00, 0x05, 0x0025, 0) == MT2_EP0_TX, "SET_ADDRESS 0x25");
    CHECK(ctrl_nodata(&s, 0x00, 0x09, 0x0001, 0) == MT2_EP0_TX, "SET_CONFIG 1");
    CHECK(ctrl_nodata(&s, 0x21, 0x0A, 0x2500, 0) == MT2_EP0_TX, "SET_IDLE if0");
    CHECK(ctrl_nodata(&s, 0x21, 0x0B, 0x0001, 0) == MT2_EP0_TX, "SET_PROTOCOL if0 1");
    CHECK(ctrl_nodata(&s, 0x02, 0x03, 0x0000, 0x81) == MT2_EP0_TX, "HALT ep81");
    {
        uint8_t on[2] = { 0x02, 0x01 };
        CHECK(set_report(&s, 0, 0x03, 0x02, on, 2, 0), "MT on");
    }
    uint32_t setups0 = s.ep0.setups, stalls0 = s.ep0.stalls;

    /* 发出一个 IN 传输但不取完（挂起）后复位 */
    uint8_t setup[8];
    make_setup(setup, 0x80, 0x06, 0x0200, 0, 255);
    CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_TX && s.ep0.tx_active, "config IN pending");
    uint8_t pkt[64];
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, pkt, 64) == 64, "first packet 64");
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, pkt, 64) == 2, "second packet 2");
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, pkt, 64) == -1, "done -1");

    /* 新 SETUP 打断未完成传输 */
    make_setup(setup, 0x80, 0x06, 0x0100, 0, 18);
    CHECK(mt2_usb_ep0_setup(&s.ep0, setup, 0) == MT2_EP0_TX, "new SETUP aborts previous");
    CHECK(s.ep0.tx_pos == 0, "tx_pos reset by new SETUP");
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, pkt, 64) == 18, "new SETUP serves device desc 18");
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, pkt, 64) == -1, "done");

    /* 总线复位同步清应用。 */
    uint8_t addr = 0;
    mt2_usb_ep0_reset(&s.ep0);
    CHECK(s.ep0.addr == 0 && !s.ep0.addr_pending && s.ep0.config == 0 && !s.ep0.configured,
          "reset: addr/config cleared");
    CHECK(s.ep0.idle[0] == 0 && s.ep0.idle[1] == 0, "reset: idle cleared");
    CHECK(s.ep0.protocol[0] == 1 && s.ep0.protocol[1] == 1, "reset: report protocol");
    CHECK(s.ep0.ep_halt == 0, "reset: ep_halt cleared");
    CHECK(!s.ep0.tx_active && !s.ep0.out_active && !s.ep0.out_done, "reset: data phases idle");
    CHECK(s.ep0.setups == setups0 + 2 && s.ep0.stalls == stalls0, "reset keeps diagnostic counters");
    CHECK(!mt2_usb_ep0_take_addr(&s.ep0, &addr), "reset: no pending addr");
    CHECK(!mt2_emu_mt_enabled(&s.app.emu), "reset: app session cleared immediately");

    /* 复位后仍可正常枚举 */
    x = get_desc(&s, 0x01, 0, 0, 64);
    CHECK(x.res == MT2_EP0_TX && x.len == 18, "after EP0 reset: GET DEVICE works");
    x = ctrl_in(&s, 0x80, 0x08, 0, 0, 1, 0);
    CHECK(x.res == MT2_EP0_TX && x.data[0] == 0, "after EP0 reset: config 0");
    x = get_report(&s, 0, 0x03, 0x02, 8);
    CHECK(x.res == MT2_EP0_TX && x.data[1] == 0, "after EP0 reset: app F02 cleared");

    CHECK(ctrl_nodata(&s, 0, 5, 73, 0) == MT2_EP0_TX, "deferred SET_ADDRESS");
    CHECK(ctrl_nodata(&s, 0, 9, 1, 0) == MT2_EP0_TX, "replace pending address");
    CHECK(!mt2_usb_ep0_take_addr(&s.ep0, &addr), "aborted SET_ADDRESS discarded");
    CHECK(ctrl_nodata(&s, 2, 3, 0, 0x81) == MT2_EP0_TX &&
          s.ep0.ep_sync == MT2_EP_SYNC_81, "HALT hardware sync mask");
    uint8_t enable[2] = {2, 1};
    CHECK(set_report(&s, 0, 3, 2, enable, 2, 10), "enable MT before unplug");
    CHECK(ctrl_nodata(&s, 0, 9, 0, 0) == MT2_EP0_TX && !s.ep0.ep_halt &&
          !mt2_emu_mt_enabled(&s.app.emu), "unconfigure clears MT & halt");
    CHECK(ctrl_nodata(&s, 0, 9, 0x101, 0) == MT2_EP0_STALL, "bad config high byte");
    CHECK(ctrl_nodata(&s, 2, 3, 0, 0x181) == MT2_EP0_STALL, "bad endpoint high byte");

    /* tx_next 参数保护 */
    CHECK(mt2_usb_ep0_tx_next(NULL, pkt, 64) == -1, "tx_next NULL -1");
    CHECK(mt2_usb_ep0_tx_next(&s.ep0, NULL, 64) == -1, "tx_next NULL out -1");
    CHECK(mt2_usb_ep0_setup(NULL, setup, 0) == MT2_EP0_STALL, "setup NULL STALL");
    CHECK(!mt2_usb_ep0_out_packet(NULL, pkt, 1, 0), "out_packet NULL false");
}

int main(void)
{
    test_ep0_descriptors();
    test_ep0_standard_requests();
    test_ep0_hid_class_basic();
    test_ep0_feature_get();
    test_ep0_feature_set();
    test_ep0_reset_and_abort();
    printf("mt2_ep0_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
