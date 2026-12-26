/*
 * 阶段二 · 设备侧触摸会话状态机（纯 C，不依赖 WCH SDK / ESP-IDF）。
 *
 * 逐行移植自阶段一已真机验收的 `esp32s3_device_mt2/main/touch_probe_main.c`
 * 的 phone_* / drag3_* / tap / lift / 心跳 部分（2026-12-25 验收：单指轻点=左键、双指轻点=右键、
 * 三指拖移、原生多指帧全部在 Mac 上可用）。只保留「输入 20B 帧快照 → 输出 HID wire 报告」的
 * 纯逻辑，平台相关部分（TinyUSB/CH585 USB 回调、WCH 定时、GPIO、日志、BOOT 演示手势）不在本模块。
 *
 * 使用方式（CH585M 主板 / CH584F 接收器相同）：
 *   1. mt2_emu_init() 一次；
 *   2. USB 挂载后每 ~10ms 调 mt2_emu_tick(e, now_ms, &snap)；
 *   3. 空闲且 MT 未启用时每 ~20ms 调 mt2_emu_heartbeat(e, now_ms) 补 GONE 心跳（叫醒 macOS 驱动完成握手）；
 *   4. 收到 Feature SET F02 时调 mt2_emu_set_mt_enabled()；USB 卸载/总线复位调 mt2_emu_reset()。
 *
 * 时间戳单位：毫秒（阶段一 ESP32 为 1000 Hz tick，1 tick = 1 ms；WCH 端用 1 ms 节拍计数即可）。
 * 本模块不打印日志、不分配内存；emit 回调即「发送一条 HID 中断 IN 报告」。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_hid.h"

#define MT2_EMU_MAX_FINGERS        5
#define MT2_LINK_TIMEOUT_MS        500
#define MT2_COORD_SPAN             3200   /* 归一化 0..4095 → 触控板 -1600..+1600 */
#define MT2_COORD_CENTER           1600
#define MT2_TAP_MAX_MS             280
#define MT2_TAP_SLOP               28     /* 0..4095 归一化单位 */
#define MT2_TAP_HOLD_MS            45
#define MT2_DRAG3_START_RAW        24     /* 三指坐标和位移阈值：Δsum ≥ 24×3 才按下 */
#define MT2_DRAG3_COUNTS_PER_RAW_NUM 4
#define MT2_DRAG3_COUNTS_PER_RAW_DEN 10
#define MT2_DRAG3_FP_DEN           (MT2_DRAG3_COUNTS_PER_RAW_DEN * 3)
#define MT2_HEARTBEAT_MS           20

/* 输入快照：来自 20B 帧解析（或任何等价来源）。rx_ms=0 表示无帧/已清空 */
typedef struct {
    uint8_t  nf;                          /* 有效触点数 0..5 */
    uint8_t  id[MT2_EMU_MAX_FINGERS];     /* 槽位号 0..4 */
    uint16_t x[MT2_EMU_MAX_FINGERS];      /* 0..4095，x 向右 */
    uint16_t y[MT2_EMU_MAX_FINGERS];      /* 0..4095，y 向下 */
    uint8_t  button;                      /* 机械左键 */
    uint32_t rx_ms;                       /* 最近一次有效触摸帧时刻（ms，0=无） */
    uint32_t rx_count;                    /* 累计有效帧数（诊断用） */
} mt2_emu_input_t;

/* HID 中断 IN 报告输出（wire 含 Report ID 首字节） */
typedef void (*mt2_emu_emit_fn)(void *ctx, const uint8_t *wire, int len);

typedef struct {
    bool     used;
    uint8_t  pid;          /* 输入槽位号 */
    int16_t  x, y;         /* 触控板坐标（+x 右，+y 上） */
    uint8_t  start_cnt;    /* 还需发几帧 START */
    bool     released;     /* 本次更新中已从输入触点里消失 */
} mt2_emu_slot_t;

typedef struct {
    bool          active;
    uint8_t       phase;
    uint8_t       n;
    uint8_t       empty_left;
    mt2_gfinger_t f[MT2_EMU_MAX_FINGERS];
    uint32_t      last_tick_ms;
} mt2_emu_lift_t;

typedef struct {
    bool     armed, active;
    uint8_t  id[3];
    int      sum0_x, sum0_y;
    int      sum_x, sum_y;
    int32_t  acc_x, acc_y;
    int32_t  total_x, total_y;
    int      frames;
    uint32_t t0_ms;
} mt2_emu_drag3_t;

typedef struct {
    mt2_emu_emit_fn emit;
    void           *ctx;

    bool     mt_enabled;
    uint32_t mt_enabled_at_ms;
    uint16_t ts;               /* 报告时间戳，起始 10000 */
    uint32_t last_tx_ms;       /* 最近一次成功发报告的时刻 */
    uint32_t now_ms;           /* 当前时刻（tick/heartbeat 入口设置） */
    uint32_t frame_ms;         /* 上一触摸帧时刻（时间戳增量用） */

    bool           drag3_enabled;           /* 默认 false；平台可按设置打开 */
    mt2_emu_slot_t slot[MT2_EMU_MAX_FINGERS];
    bool     session;
    uint32_t session_t0_ms;
    int      frames;
    int      max_dt_ms;
    uint32_t rx_at_start;

    /* 会话诊断（首指轨迹范围 / 最大触点数） */
    int phone_n, phone_nf_max;
    int x0, y0, xl, yl, xmin, xmax, ymin, ymax;

    mt2_emu_lift_t  lift;
    uint8_t         mouse_buttons; /* 最近一帧 8B 鼠标按键，含 E1 mode 11 */
    uint8_t         tap_stage;     /* 1 = 轻点左/右键按下中，45ms 后抬起 */
    uint32_t        tap_last_ms;
    mt2_emu_drag3_t d3;
} mt2_emu_t;

/* 初始化（ts=10000，其余全 0；drag3 默认关） */
void mt2_emu_init(mt2_emu_t *e, mt2_emu_emit_fn emit, void *ctx);

/* USB 卸载 / 总线复位：MT 启用态、轻点、会话、抬手、槽位、三指拖移全部归零（等价重插冷启动） */
void mt2_emu_reset(mt2_emu_t *e);

/* 输入源丢失或切换：同步松键、结束触摸、清掉尾帧，保留 MT、拖移开关与报告时间戳。 */
void mt2_emu_cancel_input(mt2_emu_t *e, uint32_t now_ms);

/* Feature SET F02（MT 启用开关）；启用瞬间记录时刻 */
void mt2_emu_set_mt_enabled(mt2_emu_t *e, bool en, uint32_t now_ms);
bool mt2_emu_mt_enabled(const mt2_emu_t *e);

/* 三指拖移开关（对应阶段一 Feature 0xE1 mode=10） */
void mt2_emu_set_drag3(mt2_emu_t *e, bool on);
bool mt2_emu_drag3_enabled(const mt2_emu_t *e);

/*
 * 每 ~10ms 调一次。返回 true 表示触摸会话或抬手序列进行中（phone_busy）。
 * 注意：MT 未启用时 incoming 恒为 false；此时若残留会话会按链路失效收尾。
 */
bool mt2_emu_tick(mt2_emu_t *e, uint32_t now_ms, const mt2_emu_input_t *in);

/* 空闲心跳：仅 MT 未启用且距上次发送 ≥20ms 时发一帧 GONE。返回 true 表示本次发了 */
bool mt2_emu_heartbeat(mt2_emu_t *e, uint32_t now_ms);

uint16_t mt2_emu_ts(const mt2_emu_t *e);
bool mt2_emu_lift_active(const mt2_emu_t *e);
