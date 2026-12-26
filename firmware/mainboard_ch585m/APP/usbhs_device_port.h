/*
 * EVT 02 主板（CH585M）· USBHS Device 端口（接电脑/Mac）
 *
 * 角色：USBHS 控制器 = PB13/PB12（PC_P/PC_N）= 电脑口，
 * 全速设备身份 05AC:0265（描述符全部来自 common/mt2_hid，不要在这里另写一份）。
 *
 * 本文件是「寄存器/中断 ↔ common 纯 C」的薄端口：
 *   SETUP  → mt2_usb_ep0_setup()         EP0 数据阶段搬运 ↔ mt2_usb_ep0_tx_next / out_packet
 *   EP1 IN (0x81) 触摸 HID 中断报告       ← mt2_emu emit 回调 → usbhs_dev_port_send_report()
 *   EP2 OUT (0x02) Actuator OUT          读出丢弃（阶段一只记日志）
 *   EP2 IN  (0x82) Actuator IN           永远 NAK
 *   总线复位 → mt2_usb_ep0_reset() 同步清会话
 *
 * 依据：CH585EVT_ZIP `EVT/EXAM/USB/USBHS/DEVICE/CompatibilityHID/User/ch585_usbhs_device.c`
 * （寄存器位名、EP 初始化、ISR 骨架、T_TOG/R_TOG 手动翻转约定均照它抄；芯片全速模式）。
 * 待实板验证。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_app.h"
#include "mt2_usb_ep0.h"

/* 初始化：绑定 app、清队列、配 USBHS 设备（全速）并使能 USB2_DEVICE_IRQn */
void usbhs_dev_port_init(mt2_app_t *app);

/* 发一条 HID 中断 IN wire 报告（含 Report ID）。可在主循环调用；内部 16 深队列，忙时排队，
 * 队满丢弃积压、补松键后送最新帧并计数（正常不应发生：报告最大 57B，端点单缓冲，主机 1ms 轮询）。 */
void usbhs_dev_port_send_report(const uint8_t *wire, int len);

/* 主循环以成对的短临界区保护 app 快照和 tick，可嵌套 send_report。 */
void usbhs_dev_port_lock(void);
void usbhs_dev_port_unlock(void);
bool usbhs_dev_port_suspended(void);

/* 离开 USB 档软断连，切回后再次 init。 */
void usbhs_dev_port_deinit(void);

/* 仅消费复位通知，ISR 已按序复位 app，主循环不可再次 reset。 */
bool usbhs_dev_port_take_app_reset(void);

/* 是否已 SET_CONFIGURATION 且未复位（诊断/门控用） */
bool usbhs_dev_port_configured(void);

/* 诊断计数 */
uint32_t usbhs_dev_port_irq_count(void);
uint32_t usbhs_dev_port_drop_count(void);
uint32_t usbhs_dev_port_tx_count(void);
const mt2_usb_ep0_t *usbhs_dev_port_ep0(void);
