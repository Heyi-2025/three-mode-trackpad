/*
 * EVT 02 接收器（CH584F，QFN32）引脚定义 —— 对应本项目硬件引脚表
 *   02_接收器/网络与引脚.csv
 * 状态：纸面设计（2026-12-24 EVT 02），未回板、未上电验证。
 * 编码同主板：EVT02_PA(n)/EVT02_PB(n)，EVT02_PIN_PORT()/EVT02_PIN_NUM() 解出。
 */
#pragma once

#define EVT02_PA(n)   (0x100 | ((n) & 0xFF))
#define EVT02_PB(n)   (0x200 | ((n) & 0xFF))
#define EVT02_PIN_PORT(p) (((p) >> 8) & 0xF)
#define EVT02_PIN_NUM(p)  ((p) & 0xFF)

/* ---------------- USB（全速 Device，接电脑）：PB11 = D+，PB10 = D− ---------------- */
#define EVT02_RX_PIN_USB_DP       EVT02_PB(11)  /* DP */
#define EVT02_RX_PIN_USB_DM       EVT02_PB(10)  /* DM */
/* VBUS → U2 LDO → 3V3（无电池、无需电源使能） */

/* ---------------- 人机（低有效） ---------------- */
#define EVT02_RX_PIN_LED_R        EVT02_PB(17)  /* LED1 红阴极（R4） */
#define EVT02_RX_PIN_LED_B        EVT02_PB(16)  /* LED1 蓝阴极（R5） */
#define EVT02_RX_PIN_PAIR         EVT02_PB(6)   /* SW1 配对键（按下接地，R3 10k 上拉到 3V3） */

/* ---------------- 调试 / 下载 ---------------- */
#define EVT02_RX_PIN_BOOT         EVT02_PB(22)  /* TP6 */
#define EVT02_RX_PIN_RST          EVT02_PB(23)  /* TP5 */
#define EVT02_RX_PIN_TCK          EVT02_PB(15)  /* TP3 */
#define EVT02_RX_PIN_TIO          EVT02_PB(14)  /* TP4 */

/* ---------------- 时钟 / 射频 / 内核电源（非 GPIO） ---------------- */
/* U1.21 XO / U1.22 XI：Y1 32MHz 12pF；无 32.768kHz 晶体
 * U1.3 VSW —L1 10µH— U1.2 VDCID / U1.25 VDCIA；U1.23 VINTA
 * U1.24 ANT → R21(0Ω) → 倒 F 天线；R22(0Ω) 接地臂
 * PB9/PB8 为 NFC 复用脚，本板 NC（勿启用 NFC 占用），PB17/PB16 当普通 GPIO 驱动灯 */
