/*
 * 阶段二 · 共享协议核心（纯 C，不依赖 WCH SDK / ESP-IDF）：bcm5974 报告解析 + 坐标归一化 + 稳定槽位 + 20B 帧打包。
 *
 * 来源：从阶段一已验收的 `esp32s3_host_a1466/main/mt2_core.c` 逐字移植（行为不变，
 *       2026-12-25 验收：64/64 自测通过、真机 9 万+ 帧 parse/len/xfer errs = 0）。
 *       阶段二 CH585M 主板的 USBFS Host 读 A1466 后直接调用本模块；接收器不需要。
 * 依据：Linux 驱动 drivers/input/mouse/bcm5974.c。
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#define MT2_FRAME_LEN   20
#define MT2_FRAME_MAGIC 0xA1
#define MT2_MAX_SLOTS   5
#define MT2_MAX_FINGERS 16

/* 板间 20B 帧 / 无线包的发送节拍（与阶段一 probe_task 10ms tick 一致） */
#define MT2_TICK_MS 10

typedef enum {
    MT2_KIND_NONE = 0,
    MT2_KIND_TYPE3,   /* WELLSPRING8: PID 0x0290/0x0291/0x0292, 486B, 按键字节 23 */
    MT2_KIND_TYPE4,   /* WELLSPRING9: PID 0x0272/0x0273/0x0274, 526B, 按键字节 31 */
} mt2_kind_t;

/* 解析后的当前触摸状态（槽位 0..4 为稳定槽位，present 位图与之对应） */
typedef struct {
    uint8_t  present;                 /* bit s = 槽位 s 有触点 */
    uint8_t  button;                  /* 0/1：机械左键（原始值，未去抖） */
    uint16_t x[MT2_MAX_SLOTS];        /* 0..4095，x 向右 */
    uint16_t y[MT2_MAX_SLOTS];        /* 0..4095，y 向下 */
    uint8_t  fingers;                 /* 本报告有效指数量（touch_major != 0，0..16） */
} mt2_touch_state_t;

/* 解析器跨报告保持的槽位跟踪状态（用于落指/抬手时槽位号稳定） */
typedef struct {
    uint8_t  slot_used;               /* 上一份报告占用的槽位位图 */
    uint16_t slot_x[MT2_MAX_SLOTS];
    uint16_t slot_y[MT2_MAX_SLOTS];
} mt2_tracker_t;

/* 帧发送状态（seq、上一次 present、按键去抖） */
typedef struct {
    uint8_t seq;
    uint8_t last_present;
    uint8_t button_stable;
    uint8_t button_cnt;
} mt2_tx_state_t;

/* PID -> 报告格式；不认识的 PID 返回 MT2_KIND_NONE */
mt2_kind_t mt2_kind_from_pid(uint16_t pid);

/* 整包长度（486 / 526），未知格式返回 0 */
int mt2_report_total(mt2_kind_t kind);

/*
 * 解析一份组装好的 bcm5974 中断 IN 报告（整包或只含部分指块都行）。
 * 返回有效指数量（>=0，最多 16）；参数/长度非法返回负值：
 *   -1 参数错；-2 格式未知；-3 长度 < header 或 (len-header) % fsize != 0；-4 指块数 > 16
 * out_x/out_y 按报告顺序给出前 min(count,16) 个有效指的 0..4095 归一化坐标；
 * out_button 为原始按键字节是否非 0。
 */
int mt2_parse_report(mt2_kind_t kind, const uint8_t *data, int len,
                     int16_t out_x[MT2_MAX_FINGERS], int16_t out_y[MT2_MAX_FINGERS],
                     uint8_t *out_button);

/*
 * 解析报告并分配到稳定槽位（最多 5 指），填充 out。
 * 返回 0 成功；<0 同 mt2_parse_report。
 */
int mt2_process_report(mt2_tracker_t *tr, mt2_kind_t kind,
                       const uint8_t *data, int len, mt2_touch_state_t *out);

/* 打包 20B 帧：present/new 低 5 位有效，new 会与 present 取交集 */
void mt2_pack_frame(uint8_t seq, uint8_t button, uint8_t present, uint8_t new_bits,
                    const uint16_t *x, const uint16_t *y, uint8_t out[MT2_FRAME_LEN]);

/*
 * 用当前状态生成下一帧（10ms tick 调用）。debounce_ticks：按键需连续多久
 * 保持不变才生效（单位 tick；2 = 至少约 10ms）。st->button 是原始值，输出里是去抖后的稳定值。
 */
void mt2_build_frame(mt2_tx_state_t *tx, const mt2_touch_state_t *st,
                     int debounce_ticks, uint8_t out[MT2_FRAME_LEN]);

/* 无触摸/未接设备时的空帧（全 0 presence、按键 0），seq 继续递增 */
void mt2_build_empty_frame(mt2_tx_state_t *tx, uint8_t out[MT2_FRAME_LEN]);
