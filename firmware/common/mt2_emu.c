/*
 * 阶段二 · 设备侧触摸会话状态机（纯 C）。移植自阶段一 touch_probe_main.c（v0.4.4 验收版）。
 * 与原件逐条对应：phone_map_x/y、phone_frame_inc、phone_collect、phone_lift_begin/tick、
 * phone_tap_tick、drag3_release/move/tick、phone_end_session、phone_slot_update、phone_touch_tick、
 * send_wire/gf_send_ts/phone_heartbeat。
 */
#include "mt2_emu.h"

#include <string.h>

/* ---------------- 输出 ---------------- */

static void emu_emit(mt2_emu_t *e, const uint8_t *wire, int len)
{
    if (e->emit) e->emit(e->ctx, wire, len);
    e->last_tx_ms = e->now_ms;   /* 对应原件 send_wire() 成功后 s_last_tx = now */
}

static void send_gone(mt2_emu_t *e)
{
    uint8_t r[MT2_GONE_LEN];
    mt2_hid_build_gone(e->ts, r);
    e->ts = (uint16_t)(e->ts + 32);
    emu_emit(e, r, MT2_GONE_LEN);
}

/* gf_send_ts：发 n 指触摸报告，时间戳按 ts_inc 推进（n 钳制 0..5） */
static void emu_send_touch(mt2_emu_t *e, const mt2_gfinger_t *f, int n, uint8_t button, int ts_inc)
{
    uint8_t rep[64];
    if (n < 0) n = 0;
    if (n > 5) n = 5;
    int len = mt2_hid_build_touch(f, n, button, e->ts, rep);
    e->ts = (uint16_t)(e->ts + ts_inc);
    emu_emit(e, rep, len);
}

static void emu_mouse8(mt2_emu_t *e, uint8_t buttons, int dx, int dy)
{
    uint8_t r[8];
    mt2_hid_build_mouse8(buttons, dx, dy, r);
    e->mouse_buttons = buttons;
    emu_emit(e, r, 8);
}

/* ---------------- 坐标映射 ---------------- */

static int16_t phone_map_x(uint16_t nx)
{
    if (nx > 4095) nx = 4095;
    return (int16_t)(((int32_t)nx * MT2_COORD_SPAN) / 4095 - MT2_COORD_CENTER);
}

static int16_t phone_map_y(uint16_t ny)
{
    if (ny > 4095) ny = 4095;
    return (int16_t)(MT2_COORD_CENTER - ((int32_t)ny * MT2_COORD_SPAN) / 4095);
}

/* 帧时间戳增量（真实经过毫秒 ×8，1..60ms 截断），并更新 frame_ms */
static int phone_frame_inc(mt2_emu_t *e, uint32_t now)
{
    int dt = (int)(now - e->frame_ms);
    if (dt < 1) dt = 1;
    if (dt > 60) dt = 60;
    e->frame_ms = now;
    return dt * 8;
}

/* 收集当前槽位为 gfinger 数组；include_released=1 时把已抬起手指以 STOP 一并带上 */
static int phone_collect(mt2_emu_t *e, mt2_gfinger_t *out, bool include_released)
{
    int n = 0;
    for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
        mt2_emu_slot_t *sl = &e->slot[s];
        if (!sl->used) continue;
        if (sl->released && !include_released) continue;
        mt2_gfinger_t *g = &out[n++];
        g->x = sl->x;
        g->y = sl->y;
        g->type = (uint8_t)(2 + s);
        g->id = (uint8_t)(5 + s);
        if (sl->released) g->state = MT2_GF_STOP;
        else g->state = (sl->start_cnt > 0) ? MT2_GF_START : MT2_GF_ACTIVE;
    }
    return n;
}

/* ---------------- 抬手序列（非阻塞） ---------------- */

static void phone_lift_begin(mt2_emu_t *e, uint32_t now)
{
    memset(&e->lift, 0, sizeof(e->lift));
    int n = 0;
    for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
        mt2_emu_slot_t *sl = &e->slot[s];
        if (!sl->used) continue;
        mt2_gfinger_t *g = &e->lift.f[n++];
        g->x = sl->x;
        g->y = sl->y;
        g->type = (uint8_t)(2 + s);
        g->id = (uint8_t)(5 + s);
        g->state = MT2_GF_STOP;
    }
    memset(e->slot, 0, sizeof(e->slot));
    e->lift.n = (uint8_t)n;
    e->lift.active = (n > 0);
    e->lift.phase = 0;
    e->lift.empty_left = 0;
    e->lift.last_tick_ms = now;
}

/* STOP×2 → 清首指 type/state → 空头 → 30 帧空头尾帧（与原件 gf_lift 时序一致） */
static void phone_lift_tick(mt2_emu_t *e, uint32_t now)
{
    if (!e->lift.active) return;
    int inc = phone_frame_inc(e, now);
    switch (e->lift.phase) {
    case 0:
        emu_send_touch(e, e->lift.f, e->lift.n, 0, inc);
        e->lift.phase = 1;
        e->lift.last_tick_ms = now;
        break;
    case 1:
        if (now - e->lift.last_tick_ms >= 9) {
            emu_send_touch(e, e->lift.f, e->lift.n, 0, inc);
            e->lift.phase = 2;
            e->lift.last_tick_ms = now;
        }
        break;
    case 2:
        if (now - e->lift.last_tick_ms >= 9) {
            uint8_t t0 = e->lift.f[0].type, s0 = e->lift.f[0].state;
            e->lift.f[0].type = 0;
            e->lift.f[0].state = 0;
            emu_send_touch(e, e->lift.f, e->lift.n, 0, inc);
            e->lift.f[0].type = t0;
            e->lift.f[0].state = s0;
            e->lift.phase = 3;
            e->lift.last_tick_ms = now;
        }
        break;
    case 3:
        if (now - e->lift.last_tick_ms >= 9) {
            emu_send_touch(e, e->lift.f, 0, 0, inc);
            e->lift.empty_left = 30;
            e->lift.phase = 4;
            e->lift.last_tick_ms = now;
        }
        break;
    default:
        if (e->lift.empty_left == 0) {
            e->lift.active = false;
            break;
        }
        if (now - e->lift.last_tick_ms >= 8) {
            emu_send_touch(e, e->lift.f, 0, 0, inc);
            e->lift.last_tick_ms = now;
            if (--e->lift.empty_left == 0) e->lift.active = false;
        }
        break;
    }
}

/* ---------------- 轻点点击（45ms 保持） ---------------- */

static void phone_tap_tick(mt2_emu_t *e, uint32_t now)
{
    if (e->tap_stage == 1 && (now - e->tap_last_ms) >= MT2_TAP_HOLD_MS) {
        emu_mouse8(e, 0, 0, 0);
        e->tap_stage = 0;
    }
}

/* ---------------- 三指拖移复刻（V0.4.1） ---------------- */

static void drag3_release(mt2_emu_t *e, bool send_up)
{
    if (!e->d3.armed && !e->d3.active) return;
    if (e->d3.active) {
        if (send_up) {
            emu_mouse8(e, 0, 0, 0);
            emu_mouse8(e, 0, 0, 0);
        }
    }
    memset(&e->d3, 0, sizeof(e->d3));
}

/* 发送带左键按住的相对位移；超过 ±127 counts 自动拆成多帧 */
static void drag3_move(mt2_emu_t *e, int dx, int dy)
{
    while (dx != 0 || dy != 0) {
        int sx = dx > 127 ? 127 : (dx < -127 ? -127 : dx);
        int sy = dy > 127 ? 127 : (dy < -127 ? -127 : dy);
        emu_mouse8(e, 1, sx, sy);
        dx -= sx;
        dy -= sy;
        e->d3.total_x += sx;
        e->d3.total_y += sy;
    }
}

/* 返回 true=已按三指拖移逻辑处理；false=交给原 phone_slot_update */
static bool phone_drag3_tick(mt2_emu_t *e, const mt2_emu_input_t *in, uint32_t now)
{
    if (!e->d3.armed && !e->d3.active) {
        if (in->nf != 3) return false;
        e->d3.armed = true;
        int sx = 0, sy = 0;
        for (int i = 0; i < 3; i++) {
            e->d3.id[i] = in->id[i];
            sx += in->x[i];
            sy += in->y[i];
        }
        e->d3.sum0_x = e->d3.sum_x = sx;
        e->d3.sum0_y = e->d3.sum_y = sy;
        return true;
    }
    int sx = 0, sy = 0, found = 0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < in->nf; j++) {
            if (in->id[j] != e->d3.id[i]) continue;
            sx += in->x[j];
            sy += in->y[j];
            found++;
            break;
        }
    }
    if (found < 3) {
        drag3_release(e, true);
        return false;   /* 剩余手指交给正常触摸管线（如 3->2 指转滚动） */
    }
    if (!e->d3.active) {
        int ddx = sx - e->d3.sum0_x, ddy = sy - e->d3.sum0_y;
        int ax = ddx < 0 ? -ddx : ddx, ay = ddy < 0 ? -ddy : ddy;
        if (ax < MT2_DRAG3_START_RAW * 3 && ay < MT2_DRAG3_START_RAW * 3) return true;
        e->d3.active = true;
        e->d3.t0_ms = now;
        e->d3.acc_x = e->d3.acc_y = 0;
        e->d3.total_x = e->d3.total_y = 0;
        e->d3.frames = 0;
        e->d3.sum_x = e->d3.sum0_x;
        e->d3.sum_y = e->d3.sum0_y;
        emu_mouse8(e, 1, 0, 0);
    }
    int dsx = sx - e->d3.sum_x, dsy = sy - e->d3.sum_y;
    e->d3.sum_x = sx;
    e->d3.sum_y = sy;
    if (dsx || dsy) {
        e->d3.acc_x += dsx * MT2_DRAG3_COUNTS_PER_RAW_NUM;
        e->d3.acc_y += dsy * MT2_DRAG3_COUNTS_PER_RAW_NUM;
        int cx = (int)(e->d3.acc_x / MT2_DRAG3_FP_DEN);
        int cy = (int)(e->d3.acc_y / MT2_DRAG3_FP_DEN);
        e->d3.acc_x -= cx * MT2_DRAG3_FP_DEN;
        e->d3.acc_y -= cy * MT2_DRAG3_FP_DEN;
        if (cx || cy) drag3_move(e, cx, cy);
        e->d3.frames++;
    }
    return true;
}

/* ---------------- 会话结束 / 槽位更新 ---------------- */

static void phone_end_session(mt2_emu_t *e, uint32_t now, bool tap_ok)
{
    drag3_release(e, true);
    int dur = (int)(now - e->session_t0_ms);
    bool tap_ok_move = (dur >= 10) && (dur <= MT2_TAP_MAX_MS) &&
                       (e->xmax - e->xmin) <= MT2_TAP_SLOP &&
                       (e->ymax - e->ymin) <= MT2_TAP_SLOP;
    bool tap_left  = tap_ok && tap_ok_move && e->phone_nf_max == 1 && e->phone_n >= 1;
    bool tap_right = tap_ok && tap_ok_move && e->phone_nf_max == 2 && e->phone_n >= 1;
    e->session = false;
    phone_lift_begin(e, now);
    phone_lift_tick(e, now);
    if (tap_left || tap_right) {
        emu_mouse8(e, tap_left ? 1 : 2, 0, 0);   /* 左键：buttons bit0；右键：buttons bit1 */
        e->tap_stage = 1;
        e->tap_last_ms = now;                    /* 45ms 后由 phone_tap_tick 抬起 */
    }
}

static void phone_slot_update(mt2_emu_t *e, const mt2_emu_input_t *in, uint32_t now)
{
    /* 1) 匹配已有槽位，未出现的标记 released */
    for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
        mt2_emu_slot_t *sl = &e->slot[s];
        if (!sl->used) continue;
        bool found = false;
        for (int i = 0; i < in->nf; i++) {
            if (in->id[i] == sl->pid) {
                sl->x = phone_map_x(in->x[i]);
                sl->y = phone_map_y(in->y[i]);
                sl->released = false;
                found = true;
                break;
            }
        }
        if (!found) sl->released = true;
    }
    /* 2) 新手指分配空槽位 */
    for (int i = 0; i < in->nf; i++) {
        bool known = false;
        for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
            if (e->slot[s].used && e->slot[s].pid == in->id[i]) { known = true; break; }
        }
        if (known) continue;
        int slot = -1;
        for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
            if (!e->slot[s].used) { slot = s; break; }
        }
        if (slot < 0) continue;
        mt2_emu_slot_t *sl = &e->slot[slot];
        sl->used = true;
        sl->pid = in->id[i];
        sl->x = phone_map_x(in->x[i]);
        sl->y = phone_map_y(in->y[i]);
        sl->start_cnt = 2;
        sl->released = false;
    }

    /* 3) 有手指抬起 */
    bool any_released = false, any_active = false;
    for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
        if (!e->slot[s].used) continue;
        if (e->slot[s].released) any_released = true;
        else any_active = true;
    }
    if (any_released && !any_active) {
        phone_end_session(e, now, false);
        return;
    }
    int dt = (int)(now - e->frame_ms);
    if (dt > e->max_dt_ms) e->max_dt_ms = dt;
    int inc = phone_frame_inc(e, now);
    mt2_gfinger_t g[MT2_EMU_MAX_FINGERS];
    int n;
    uint8_t btn = in->button ? 1 : 0;
    if (any_released) {
        /* 过渡帧：已抬起手指 STOP 带上，其它手指正常；发完即摘除已抬起槽位 */
        n = phone_collect(e, g, true);
        emu_send_touch(e, g, n, btn, inc);
        e->frames++;
        for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
            if (!e->slot[s].used) continue;
            if (e->slot[s].released) e->slot[s].used = false;
            else if (e->slot[s].start_cnt > 0) e->slot[s].start_cnt--;
        }
        return;
    }
    n = phone_collect(e, g, false);
    if (n <= 0) return;
    emu_send_touch(e, g, n, btn, inc);
    e->frames++;
    for (int s = 0; s < MT2_EMU_MAX_FINGERS; s++) {
        if (e->slot[s].used && !e->slot[s].released && e->slot[s].start_cnt > 0) e->slot[s].start_cnt--;
    }
}

/* ---------------- 对外接口 ---------------- */

void mt2_emu_init(mt2_emu_t *e, mt2_emu_emit_fn emit, void *ctx)
{
    memset(e, 0, sizeof(*e));
    e->emit = emit;
    e->ctx = ctx;
    e->ts = 10000;
}

static void clear_input_session(mt2_emu_t *e)
{
    e->mouse_buttons = 0;
    e->tap_stage = 0;
    e->tap_last_ms = 0;
    e->session = false;
    memset(&e->lift, 0, sizeof(e->lift));
    memset(e->slot, 0, sizeof(e->slot));
    memset(&e->d3, 0, sizeof(e->d3));
}

void mt2_emu_reset(mt2_emu_t *e)
{
    e->mt_enabled = false;
    e->mt_enabled_at_ms = 0;
    clear_input_session(e);
}

void mt2_emu_cancel_input(mt2_emu_t *e, uint32_t now_ms)
{
    e->now_ms = now_ms;
    /* 切档后旧输出可能不再收到 tick，松键和抬手都要在本次调用中提交。 */
    if (e->mouse_buttons) emu_mouse8(e, 0, 0, 0);
    if (e->session) {
        /* 直接结束所有已上报的触点，跳过轻点判定。STOP 同时释放机械键。 */
        phone_lift_begin(e, now_ms);
        phone_lift_tick(e, now_ms);
    }
    if (e->lift.active) {
        emu_send_touch(e, NULL, 0, 0, phone_frame_inc(e, now_ms));
    }
    clear_input_session(e);
}

void mt2_emu_set_mt_enabled(mt2_emu_t *e, bool en, uint32_t now_ms)
{
    if (en != e->mt_enabled) {
        e->mt_enabled = en;
        if (en) e->mt_enabled_at_ms = now_ms;
    }
}

bool mt2_emu_mt_enabled(const mt2_emu_t *e)
{
    return e->mt_enabled;
}

void mt2_emu_set_drag3(mt2_emu_t *e, bool on)
{
    e->drag3_enabled = on;
}

bool mt2_emu_drag3_enabled(const mt2_emu_t *e)
{
    return e->drag3_enabled;
}

bool mt2_emu_tick(mt2_emu_t *e, uint32_t now_ms, const mt2_emu_input_t *in)
{
    static const mt2_emu_input_t k_empty;
    if (in == NULL) in = &k_empty;
    e->now_ms = now_ms;
    phone_tap_tick(e, now_ms);

    int age = (in->rx_ms != 0) ? (int)(now_ms - in->rx_ms) : 1000000;
    bool incoming = (in->nf > 0) && (age <= MT2_LINK_TIMEOUT_MS) && e->mt_enabled;

    if (incoming) {
        if (e->lift.active) e->lift.active = false;   /* 新触摸打断抬手序列 */
        if (!e->session) {
            memset(e->slot, 0, sizeof(e->slot));
            memset(&e->d3, 0, sizeof(e->d3));
            e->session = true;
            e->session_t0_ms = now_ms;
            e->frame_ms = now_ms;
            e->frames = 0;
            e->max_dt_ms = 0;
            e->rx_at_start = in->rx_count ? (in->rx_count - 1) : 0;
            e->phone_n = 0;
            e->phone_nf_max = 0;
        }
        /* 诊断：会话内首指原始坐标轨迹（0..4095） */
        {
            int x = in->x[0], y = in->y[0];
            if (e->phone_n == 0) {
                e->x0 = e->xl = x;
                e->y0 = e->yl = y;
                e->xmin = e->xmax = x;
                e->ymin = e->ymax = y;
            } else {
                e->xl = x;
                e->yl = y;
                if (x < e->xmin) e->xmin = x;
                if (x > e->xmax) e->xmax = x;
                if (y < e->ymin) e->ymin = y;
                if (y > e->ymax) e->ymax = y;
            }
            e->phone_n++;
            if ((int)in->nf > e->phone_nf_max) e->phone_nf_max = in->nf;
        }
        if (e->drag3_enabled) {
            if (phone_drag3_tick(e, in, now_ms)) return true;
        } else if (e->d3.armed || e->d3.active) {
            drag3_release(e, true);
        }
        phone_slot_update(e, in, now_ms);
        return true;
    }
    if (e->session) {
        /* 只有真正收到 nf=0 的帧（rx_ms!=0）才算正常抬手；清空/超时不算轻点依据 */
        phone_end_session(e, now_ms, in->nf == 0 && in->rx_ms != 0);
        return true;
    }
    phone_lift_tick(e, now_ms);
    return e->lift.active;
}

bool mt2_emu_heartbeat(mt2_emu_t *e, uint32_t now_ms)
{
    e->now_ms = now_ms;
    if (e->mt_enabled) return false;
    if ((uint32_t)(now_ms - e->last_tx_ms) < MT2_HEARTBEAT_MS) return false;
    send_gone(e);
    return true;
}

uint16_t mt2_emu_ts(const mt2_emu_t *e)
{
    return e->ts;
}

bool mt2_emu_lift_active(const mt2_emu_t *e)
{
    return e->lift.active;
}
