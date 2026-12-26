/*
 * 阶段二 · 设备侧应用粘合层（纯 C）。逐条对应阶段一 touch_probe_main.c 的 Feature 回调与
 * probe_task 挂载/心跳逻辑；底层协议/状态机由 mt2_frame / mt2_hid / mt2_emu 完成。
 */
#include "mt2_app.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ---------------- 调试日志（对应阶段一 s_log / s_log_len / s_log_off） ---------------- */

static void app_log(mt2_app_t *a, const char *fmt, ...)
{
    char tmp[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(tmp) - 1) n = (int)sizeof(tmp) - 1;
    if ((int)a->log_len + n + 2 > MT2_APP_LOG_CAP) return;
    memcpy(a->log + a->log_len, tmp, (size_t)n);
    a->log_len = (uint16_t)(a->log_len + n);
    a->log[a->log_len++] = '\n';
    a->log[a->log_len] = '\0';
}

/* ---------------- 最近快照（对应阶段一 phone 快照） ---------------- */

static void ingest_snapshot(mt2_app_t *a, const mt2_snapshot_t *snap, uint32_t now_ms)
{
    a->snap = *snap;
    a->snap_valid = true;
    a->snap_ms = now_ms;
    a->rx_frames++;
}

bool mt2_app_feed_frame(mt2_app_t *a, const uint8_t p[MT2_FRAME_LEN], uint32_t now_ms)
{
    mt2_snapshot_t snap;
    if (!mt2_frame_parse(p, &snap)) {
        a->rx_bad++;
        return false;
    }
    ingest_snapshot(a, &snap, now_ms);
    return true;
}

typedef struct {
    mt2_app_t *a;
    uint32_t   now_ms;
} feed_ctx_t;

static void feed_cb(void *ctx, const mt2_snapshot_t *snap)
{
    feed_ctx_t *fc = (feed_ctx_t *)ctx;
    ingest_snapshot(fc->a, snap, fc->now_ms);
}

int mt2_app_feed_bytes(mt2_app_t *a, const uint8_t *buf, int len, uint32_t now_ms)
{
    feed_ctx_t fc = { a, now_ms };
    uint32_t bad0 = a->parser.bad_count;
    int got = mt2_parser_feed(&a->parser, buf, len, feed_cb, &fc);
    a->rx_bad += a->parser.bad_count - bad0;   /* 与 feed_frame/单帧计数口径一致 */
    return got;
}

/* ---------------- 周期调度（对应 probe_task 的 10ms 触摸 tick + 20ms 空闲心跳） ---------------- */

bool mt2_app_tick(mt2_app_t *a, uint32_t now_ms)
{
    mt2_emu_input_t in;
    memset(&in, 0, sizeof(in));
    if (a->snap_valid) {
        in.nf = a->snap.nf;
        for (int i = 0; i < (int)a->snap.nf && i < MT2_EMU_MAX_FINGERS; i++) {
            in.id[i] = a->snap.id[i];
            in.x[i] = a->snap.x[i];
            in.y[i] = a->snap.y[i];
        }
        in.button = a->snap.button ? 1 : 0;
        in.rx_ms = a->snap_ms;
        in.rx_count = a->rx_frames;
    }
    bool busy = mt2_emu_tick(&a->emu, now_ms, &in);
    if (!mt2_emu_mt_enabled(&a->emu) && !busy) {
        mt2_emu_heartbeat(&a->emu, now_ms);   /* MT 未启用时发 GONE 叫醒驱动；启用后自动静默 */
    }
    return busy;
}

/* ---------------- Feature 0xE1 主机命令（阶段二保留 mode 8/9/10/11） ---------------- */

static void selftest(mt2_app_t *a)
{
    uint16_t x[5] = { 1000, 0, 0, 0, 0 };
    uint16_t y[5] = { 2000, 0, 0, 0, 0 };
    uint8_t f[MT2_FRAME_LEN];
    mt2_snapshot_t s;
    mt2_pack_frame(1, 0, 0x01, 0x01, x, y, f);
    bool ok = mt2_frame_parse(f, &s) && s.nf == 1 && s.seq == 1 && s.button == 0 &&
              s.id[0] == 0 && s.x[0] == 1000 && s.y[0] == 2000;
    uint8_t bad[MT2_FRAME_LEN];
    memcpy(bad, f, sizeof(bad));
    bad[0] = 0xA0;
    ok = ok && !mt2_frame_parse(bad, &s);
    bad[0] = 0xA1;
    bad[2] = 0x02;   /* flags 保留位非 0 */
    ok = ok && !mt2_frame_parse(bad, &s);
    app_log(a, "SELFTEST %s", ok ? "ok" : "FAIL");
}

static void handle_host_cmd(mt2_app_t *a, const uint8_t *buffer, int bufsize, uint32_t now_ms)
{
    uint8_t mode = (bufsize >= 1) ? buffer[0] : 0;
    if (mode == 8) {
        /* 主机注入 20B 帧字节流（阶段一无第二块板/手机时的回归通道）；n=0 也记一条日志便于排查 */
        int n = (bufsize >= 2) ? (bufsize - 1) : 0;
        mt2_frame_parser_t ps;
        mt2_parser_init(&ps);
        feed_ctx_t fc = { a, now_ms };
        if (n > 0) mt2_parser_feed(&ps, buffer + 1, n, feed_cb, &fc);
        a->rx_bad += ps.bad_count;
        app_log(a, "REQ inject n=%d ok=%u bad=%u", n,
                (unsigned)ps.rx_count, (unsigned)ps.bad_count);
    } else if (mode == 9) {
        selftest(a);
    } else if (mode == 10) {
        bool on = (bufsize >= 2) ? (buffer[1] != 0) : false;
        mt2_emu_set_drag3(&a->emu, on);
        app_log(a, "REQ drag3=%d", on ? 1 : 0);
    } else if (mode == 11) {
        /* 直接发一帧 8B Mouse collection 报告：buffer[1]=buttons buffer[2]=dx(s8) buffer[3]=dy(s8) */
        uint8_t buttons = (bufsize >= 2) ? buffer[1] : 0;
        int dx = (bufsize >= 3) ? (int)(int8_t)buffer[2] : 0;
        int dy = (bufsize >= 4) ? (int)(int8_t)buffer[3] : 0;
        uint8_t wire[8];
        mt2_hid_build_mouse8(buttons, dx, dy, wire);
        a->emu.mouse_buttons = buttons;
        if (a->emu.emit) a->emu.emit(a->emu.ctx, wire, 8);
        app_log(a, "REQ mouse8 b=%02X dx=%d dy=%d", buttons, dx, dy);
    } else if (mode == 1 || mode == 2) {
        a->reboot_req = mode;   /* 平台层可自行重启/进下载；不强制 */
        app_log(a, "REQ reboot mode=%u", mode);
    } else {
        /* mode 3..6 为阶段一 BOOT 演示手势，阶段二不移植 */
        app_log(a, "REQ mode %u ignored", mode);
    }
}

/* ---------------- Feature GET / SET ---------------- */

static int copy_min(const uint8_t *src, int slen, uint8_t *buf, int reqlen)
{
    if (reqlen <= 0) return 0;
    int n = (slen < reqlen) ? slen : reqlen;
    if (n > 0) memcpy(buf, src, (size_t)n);
    return n;
}

static int log_read(mt2_app_t *a, uint8_t *buf, int reqlen)
{
    int n = (reqlen < 60) ? reqlen : 60;
    for (int i = 0; i < n; i++) {
        int p = (int)a->log_off + i;
        buf[i] = (p < (int)a->log_len) ? (uint8_t)a->log[p] : 0;
    }
    return n;
}

static void log_off_set(mt2_app_t *a, const uint8_t *data, int len)
{
    a->log_off = (uint16_t)((len >= 2) ? (data[0] | (data[1] << 8)) : (len ? data[0] : 0));
}

int mt2_app_feature_get(mt2_app_t *a, uint8_t iface, uint8_t report_id,
                        uint8_t *buf, int reqlen, uint32_t now_ms)
{
    (void)now_ms;
    if (reqlen <= 0) return 0;
    if (iface == 0) {
        switch (report_id) {
        case 0x00: buf[0] = 0x01; return 1;
        case 0x01: return copy_min(a->feat01, 4, buf, reqlen);
        case 0x02: buf[0] = mt2_emu_mt_enabled(&a->emu) ? 0x01 : 0x00; return 1;
        case 0xDB: return copy_min(mt2_feature_db_if1, MT2_FEATURE_DB_LEN, buf, reqlen);
        case 0x99: return copy_min(a->feat99, 2, buf, reqlen);
        case 0xEE: return log_read(a, buf, reqlen);
        default: break;
        }
    } else if (iface == 1) {
        if (report_id == 0xEE) return log_read(a, buf, reqlen);
        if (report_id >= 0x21 && report_id <= 0x24) {
            int idx = report_id - 0x21;
            return copy_min(a->actuator[idx], a->actuator_len[idx], buf, reqlen);
        }
    }
    app_log(a, "GET unsupported if%u rid=%02X", iface, report_id);
    return -1;
}

int mt2_app_feature_set(mt2_app_t *a, uint8_t iface, uint8_t report_id,
                        const uint8_t *data, int len, uint32_t now_ms)
{
    if (len < 0) len = 0;
    if (iface == 0) {
        switch (report_id) {
        case 0x01: {
            /* macOS SET F01 两种形态：1 字节 [sub]（TinyUSB 剥掉 ID 后）或 2 字节 [0x01, sub]；
             * 其余按 raw 4B 写入（阶段一 2026-12-16 修正：旧代码只认 2 字节导致 FDB 长度报成 2）。 */
            uint8_t sub = 0;
            bool is_sel = false;
            if (len == 1) {
                sub = data[0];
                is_sel = true;
            } else if (len >= 2 && data[0] == 0x01) {
                sub = data[1];
                is_sel = true;
            }
            if (is_sel) {
                uint16_t data_len = (sub == 0xDB) ? (uint16_t)MT2_FEATURE_DB_LEN
                                  : ((sub == 0x99) ? (uint16_t)2 : (uint16_t)0);
                a->feat01[0] = sub;
                a->feat01[1] = 0x00;
                a->feat01[2] = (uint8_t)(data_len & 0xFF);
                a->feat01[3] = (uint8_t)(data_len >> 8);
                app_log(a, "SET F01 sel sub=%02X len=%u", sub, (unsigned)data_len);
            } else {
                int n = (len < 4) ? len : 4;
                memcpy(a->feat01, data, (size_t)n);
                app_log(a, "SET F01 raw n=%d", len);
            }
            return 0;
        }
        case 0x02: {
            bool en = (len >= 1 && data[0] != 0);
            mt2_emu_set_mt_enabled(&a->emu, en, now_ms);
            app_log(a, "SET F02 -> MT %d", en ? 1 : 0);
            return 0;
        }
        case 0x99: {
            int n = (len < 2) ? len : 2;
            if (n > 0) memcpy(a->feat99, data, (size_t)n);
            app_log(a, "SET F99 n=%d", len);
            return 0;
        }
        case 0xEF:
            log_off_set(a, data, len);
            return 0;
        case 0xE1:
            handle_host_cmd(a, data, len, now_ms);
            return 0;
        default:
            app_log(a, "SET ignored if0 rid=%02X n=%d", report_id, len);
            return 0;
        }
    }
    if (iface == 1) {
        if (report_id == 0xEF) {
            log_off_set(a, data, len);
            return 0;
        }
        if (report_id == 0xE1) {
            handle_host_cmd(a, data, len, now_ms);
            return 0;
        }
        if (report_id >= 0x21 && report_id <= 0x24) {
            int idx = report_id - 0x21;
            int n = (len < 16) ? len : 16;
            memset(a->actuator[idx], 0, 16);
            if (n > 0) memcpy(a->actuator[idx], data, (size_t)n);
            a->actuator_len[idx] = (uint8_t)n;
            app_log(a, "ACT SET F%02X n=%d", report_id, len);
            return 0;
        }
    }
    app_log(a, "SET ignored if%u rid=%02X n=%d", iface, report_id, len);
    return 0;
}

/* ---------------- 生命周期 ---------------- */

void mt2_app_init(mt2_app_t *a, mt2_emu_emit_fn emit, void *ctx)
{
    memset(a, 0, sizeof(*a));
    mt2_emu_init(&a->emu, emit, ctx);
    mt2_parser_init(&a->parser);
    a->feat01[0] = 0x99;
    a->feat01[1] = 0x00;
    a->feat01[2] = 0x02;
    a->feat01[3] = 0x00;
}

static void clear_snapshot(mt2_app_t *a)
{
    memset(&a->snap, 0, sizeof(a->snap));
    a->snap_valid = false;
    a->snap_ms = 0;
}

void mt2_app_cancel_input(mt2_app_t *a, uint32_t now_ms)
{
    clear_snapshot(a);
    a->parser.len = 0;
    memset(a->parser.buf, 0, sizeof(a->parser.buf));
    mt2_emu_cancel_input(&a->emu, now_ms);
}

void mt2_app_reset(mt2_app_t *a)
{
    mt2_emu_reset(&a->emu);
    clear_snapshot(a);
    memset(a->feat01, 0, sizeof(a->feat01));
    a->feat01[0] = 0x99;
    a->feat01[2] = 0x02;
    memset(a->feat99, 0, sizeof(a->feat99));
    memset(a->actuator, 0, sizeof(a->actuator));
    memset(a->actuator_len, 0, sizeof(a->actuator_len));
    a->log_off = 0;
    a->reboot_req = 0;
    mt2_parser_init(&a->parser);
}
