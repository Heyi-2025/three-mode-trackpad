/*
 * EVT 02 接收器（CH584F）· USBFS Device 端口（PB11/PB10 = DP/DM，接电脑）。
 *
 * 角色：2.4G 收包 → mt2_app → mt2_emu → HID 中断 IN（0x81）伪装 05AC:0265（描述符在 common/mt2_hid）。
 * 本文件是「CH58x USBFS 设备库/中断 ↔ common 纯 C」的薄端口，复用 common/mt2_usb_ep0、mt2_app：
 *   EP0 SETUP/数据阶段 ↔ mt2_usb_ep0_setup / tx_next / out_packet
 *   EP1 IN  (0x81) 触摸/鼠标报告（mt2_emu emit → usbfs_dev_port_send_report）
 *   EP2 OUT (0x02) Actuator 数据：读出丢弃
 *   EP2 IN  (0x82) 未使用：恒 NAK
 *
 * 依据：CH585EVT_ZIP `EVT/EXAM/USB/Device/HID_CompliantDev/src/Main.c` 与 SDK `CH58x_usbdev.c`；
 *   CH584F 接收器端点配置见同目录 usbfs_device_port.c。
 *   - 不改厂商库 USB_DeviceInit()：4 组端点缓冲全部给有效地址（EP0 192B 含 EP4 别名，EP1/2/3 各 128B）；
 *   - EP1..EP3 由库置 RB_UEP_AUTO_TOG：**不要**在中断里手动翻 R_TOG/T_TOG；EP0 无 AUTO_TOG，手动翻；
 *   - EP1 单缓冲（in_busy）+ 发送队列；EP2 OUT 只丢弃；EP2 IN 保持 NAK。
 * 待实板验证。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "mt2_app.h"
#include "mt2_usb_ep0.h"

void usbfs_dev_port_init(mt2_app_t *app);

/* 发一条 HID 中断 IN wire 报告（含 Report ID）；内部 16 深队列（顺序保留，满则清积压、补松键、保最新帧并计数） */
void usbfs_dev_port_send_report(const uint8_t *wire, int len);

/* 主循环以成对的短临界区保护 app 快照和 tick，可嵌套 send_report。 */
void usbfs_dev_port_lock(void);
void usbfs_dev_port_unlock(void);
bool usbfs_dev_port_suspended(void);

/* 仅消费复位通知，ISR 已按序复位 app，主循环不可再次 reset。 */
bool usbfs_dev_port_take_app_reset(void);

bool usbfs_dev_port_configured(void);

uint32_t usbfs_dev_port_irq_count(void);
uint32_t usbfs_dev_port_drop_count(void);
uint32_t usbfs_dev_port_tx_count(void);
const mt2_usb_ep0_t *usbfs_dev_port_ep0(void);
