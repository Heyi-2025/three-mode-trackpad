/*
 * 阶段二 · USB 设备 EP0 请求处理核心（纯 C，不依赖 WCH SDK / TinyUSB）。
 *
 * 目标：把「Mac 枚举 Magic Trackpad + Apple 私有 Feature 握手 + E1 主机命令」所需的
 * 全部控制传输逻辑收在一处，由 CH585M 主板（USBHS Device 对 Mac）与 CH584F 接收器
 * （USBFS Device 对 Mac）共用；平台层只做四件事：
 *   1) SETUP 包到达（8 字节）→ mt2_usb_ep0_setup()；
 *   2) 返回 MT2_EP0_TX：取第一包 mt2_usb_ep0_tx_next() 装 EP0，IN 完成后继续 tx_next 直到 -1；
 *      （setup 后若 tx_next 直接返回 -1，发一次 0 长度包完成状态阶段）
 *   3) 返回 MT2_EP0_RX：ACK OUT 数据；每包交 mt2_usb_ep0_out_packet()，done 后发 0 长度状态包；
 *   4) 返回 MT2_EP0_STALL：把 EP0 置 STALL，下一次 SETUP 自动清。
 * 总线复位 / 卸载：平台层调用 mt2_usb_ep0_reset()，同步重置应用，之后不再延迟复位。
 *
 * 请求覆盖（与阶段一 TinyUSB 已验收行为对齐；数据来自 common/mt2_hid.*）：
 *   标准：GET_DESCRIPTOR(DEVICE / CONFIG / STRING 0..5 /
 *         HID 0x21 / REPORT 0x22)、SET_ADDRESS、GET/SET_CONFIGURATION、GET/SET_INTERFACE、
 *         GET_STATUS、CLEAR_FEATURE / SET_FEATURE(ENDPOINT_HALT)；
 *   HID 类（接口 0 / 1）：GET_REPORT / SET_REPORT（仅 FEATURE=3 走 mt2_app，OUTPUT=2 忽略）、
 *         SET_IDLE / GET_IDLE、SET_PROTOCOL / GET_PROTOCOL；
 *   其他（vendor 等）一律 STALL。
 *
 * Report ID 约定（全程只在 EP0 层出现一次）：
 *   - SET_REPORT(FEATURE)：若长度 > 1、report_id != 0 且负载首字节 == report_id → 剥掉首字节再交 mt2_app；
 *   - GET_REPORT(FEATURE)：wLength > 1 且 report_id != 0 时响应前插 report_id（report_id==0 的 F00 不插）。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "mt2_app.h"

#define MT2_EP0_MPS      64     /* EP0 最大包长（设备描述符 bMaxPacketSize0=64） */
#define MT2_EP0_BUF_MAX  160    /* 单次控制传输数据缓冲（最大 110B 报告描述符；FDB 76B） */

typedef enum {
    MT2_EP0_STALL = 0,   /* 请求不支持：EP0 STALL */
    MT2_EP0_TX    = 1,   /* 数据/状态 IN 阶段：用 mt2_usb_ep0_tx_next() 取包发送 */
    MT2_EP0_RX    = 2,   /* 数据 OUT 阶段：ACK 收数据，交 mt2_usb_ep0_out_packet() */
} mt2_ep0_res_t;

/* 每次合法 SETUP 后，端口仅重配被本次请求影响的方向。 */
enum {
    MT2_EP_SYNC_81 = 1u << 0,
    MT2_EP_SYNC_02 = 1u << 1,
    MT2_EP_SYNC_82 = 1u << 2
};

typedef struct {
    mt2_app_t *app;
    uint8_t  ep_sync;

    uint8_t  addr;            /* 当前设备地址（SET_ADDRESS 后更新） */
    uint8_t  addr_pending;    /* SET_ADDRESS 已接受，等状态阶段完成后由平台 take_addr 应用 */
    uint8_t  config;          /* SET_CONFIGURATION 值（0/1） */
    volatile uint8_t configured;      /* 1 = 已收到 SET_CONFIGURATION≠0 */

    uint8_t  idle[2];         /* HID SET_IDLE 值（接口 0/1） */
    uint8_t  protocol[2];     /* HID SET_PROTOCOL：0=Boot 1=Report（接口 0/1） */

    uint32_t ep_halt;         /* ENDPOINT_HALT 位图：idx = (ep&0x0F) | ((ep&0x80)?0x10:0) */

    /* IN 数据阶段 */
    uint8_t  buf[MT2_EP0_BUF_MAX];   /* 响应数据；OUT 阶段时暂存收到的数据 */
    uint16_t tx_total;        /* 本次应返回的字节数（已按 wLength 截断） */
    uint16_t tx_pos;          /* 已交给平台的字节数 */
    uint8_t  tx_active;
    uint8_t  tx_need_zlp;     /* tx_total < wLength 且 tx_total 为 64 整数倍 → 末尾补 0 长度包 */
    uint8_t  tx_zlp_sent;

    /* OUT 数据阶段 */
    uint16_t out_total;       /* 期望收到的字节数（= wLength） */
    uint16_t out_got;
    uint8_t  out_active;
    uint8_t  out_done;        /* 1 = 已收齐并处理完毕，平台可发状态 ZLP */
    uint8_t  out_bmtype;
    uint8_t  out_iface;
    uint8_t  out_report_type; /* wValue 高字节：1=Input 2=Output 3=Feature */
    uint8_t  out_report_id;   /* wValue 低字节 */

    /* 诊断计数 */
    uint32_t setups;
    uint32_t stalls;
    uint32_t class_gets;
    uint32_t class_sets;
    uint8_t  last_setup[8];
} mt2_usb_ep0_t;

/* 初始化（绑定 app，全部状态清零） */
void mt2_usb_ep0_init(mt2_usb_ep0_t *e, mt2_app_t *app);

/* 总线复位 / 卸载：清地址、配置、HID 状态、挂起的数据阶段，并同步清应用会话 */
void mt2_usb_ep0_reset(mt2_usb_ep0_t *e);

/*
 * 处理 8 字节 SETUP 包。
 * 返回值见 mt2_ep0_res_t；now_ms 用于 Feature 0xE1（帧注入）等带时间的处理。
 */
mt2_ep0_res_t mt2_usb_ep0_setup(mt2_usb_ep0_t *e, const uint8_t setup[8], uint32_t now_ms);

/*
 * 取下一包 IN 数据（最多 MT2_EP0_MPS 字节，写入 out，cap 至少 64）。
 * 返回 >0：包长度；0：需要发一个 0 长度包（ZLP）；-1：本次控制传输已全部发完。
 */
int mt2_usb_ep0_tx_next(mt2_usb_ep0_t *e, uint8_t *out, int cap);

/* 是否还有 IN 数据包/ZLP 待发（平台调试/断言用） */
bool mt2_usb_ep0_tx_pending(const mt2_usb_ep0_t *e);

/*
 * 交一包 EP0 OUT 数据（控制写）。返回 true 表示数据已收齐并处理完毕（out_done=1）。
 * 收齐后平台发 0 长度状态包即可；后续 OUT 包（若主机违规多发）被忽略。
 */
bool mt2_usb_ep0_out_packet(mt2_usb_ep0_t *e, const uint8_t *data, int len, uint32_t now_ms);

/* SET_ADDRESS 待应用：取一次后清除 pending（平台在状态阶段完成后写入硬件地址寄存器） */
bool mt2_usb_ep0_take_addr(mt2_usb_ep0_t *e, uint8_t *addr_out);

/* 端点 halt 状态查询（GET_STATUS(ENDPOINT) 同口径） */
bool mt2_usb_ep0_ep_halted(const mt2_usb_ep0_t *e, uint8_t ep_addr);
