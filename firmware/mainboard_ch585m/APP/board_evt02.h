/*
 * EVT 02 主板（CH585M，QFN48）引脚定义 —— 对应本项目硬件引脚表
 *   01_主板/网络与引脚.csv
 * 上板步骤见 05_上板资料/01_首刷与配对.md。
 *
 * 状态：纸面设计（2026-12-24 EVT 02），未回板、未上电验证；所有引脚以实物核对为准。
 * 编码：EVT02_PA(n) / EVT02_PB(n) → 端口+序号（PA/PB 后数字），平台层用
 *       EVT02_PIN_PORT()/EVT02_PIN_NUM() 解出后映射到 WCH 的 GPIOA/GPIOB + GPIO_Pin_n。
 *       注意 PA6 / PB6 序号相同但端口不同，必须带端口区分。
 */
#pragma once

#define EVT02_PA(n)   (0x100 | ((n) & 0xFF))
#define EVT02_PB(n)   (0x200 | ((n) & 0xFF))
#define EVT02_PIN_PORT(p) (((p) >> 8) & 0xF)   /* 1 = PA，2 = PB */
#define EVT02_PIN_NUM(p)  ((p) & 0xFF)

/* ---------------- USB ---------------- */
/* USB2（高速，接电脑 / 有线模式 Device）：PB13 = D+，PB12 = D− */
#define EVT02_PIN_USBHS_DP        EVT02_PB(13)  /* PC_P */
#define EVT02_PIN_USBHS_DM        EVT02_PB(12)  /* PC_N */
/* USB1（全速，Host 读 A1466 触控板）：PB11 = D+，PB10 = D− */
#define EVT02_PIN_USBFS_DP        EVT02_PB(11)  /* TP_P（J1.4） */
#define EVT02_PIN_USBFS_DM        EVT02_PB(10)  /* TP_N（J1.5） */

/* ---------------- 电源使能（高有效，板上均有下拉） ---------------- */
#define EVT02_PIN_EN_3V3          EVT02_PB(4)   /* → U3 TPS22919 ON：3V3 → PAD_3V3（TP8、J1.10/15/19） */
#define EVT02_PIN_EN_5V           EVT02_PA(7)   /* → U4 TPS61240 EN：SYS 升压 → BOOST（经 R12 到 TP7、J1.14） */

/* ---------------- 人机 ---------------- */
#define EVT02_PIN_LED_R           EVT02_PA(6)   /* → LED1 红阴极（低有效，R5 串阻） */
#define EVT02_PIN_LED_B           EVT02_PB(3)   /* → LED1 蓝阴极（低有效，R6 串阻） */
#define EVT02_PIN_WAKE            EVT02_PB(1)   /* ← SW2（按下接地，R4 10k 上拉到 3V3） */
/* 三挡拨码 SW1：触点 1/2/3/4 = PA12 / PA13 / PA3 / PB6（外壳接地，导通组合待测）
 * 器件面看左=2.4G、中=USB、右=BT（文档描述，需断电万用表核实导通组合）。
 * 当前仅配置上拉输入。后续若实现切挡，需避免连通脚互推挽。 */
#define EVT02_PIN_MODE_1          EVT02_PA(12)  /* M1 */
#define EVT02_PIN_MODE_2          EVT02_PA(13)  /* M2 */
#define EVT02_PIN_MODE_3          EVT02_PA(3)   /* M3 */
#define EVT02_PIN_MODE_4          EVT02_PB(6)   /* M4 */

/* ---------------- 检测 ADC ---------------- */
#define EVT02_PIN_USB_DET         EVT02_PB(0)   /* ← VBUS 经 220k/220k 分压（≈VBUS/2） */
#define EVT02_PIN_VBAT_ADC        EVT02_PA(4)   /* A0 ← BAT 经 1M/1M 分压 + C8 100nF（≈BAT/2，常接，稳定后采样） */
/* 充电状态 LED2（红=CHG、绿=DONE）由 TP4057 直接驱动，不占 MCU 引脚 */

/* ---------------- 调试 / 下载 ---------------- */
#define EVT02_PIN_BOOT            EVT02_PB(22)  /* TP6；出厂 ISP 下载：上电时拉低 */
#define EVT02_PIN_RST             EVT02_PB(23)  /* TP5，复用脚 */
#define EVT02_PIN_TCK             EVT02_PB(15)  /* TP3 */
#define EVT02_PIN_TIO             EVT02_PB(14)  /* TP4 */

/* ---------------- 时钟 / 射频 / 内核电源（非 GPIO） ---------------- */
/* U1.31 XO / U1.32 XI：Y1 32MHz 无源晶体 12pF；无 32.768kHz 晶体（低频用内部时钟）
 * U1.2 VSW —L1 10µH— U1.1 VDCID / U1.35 VDCIA；C5 2.2µF 在 3V3
 * U1.34 ANT → R21(0Ω) → 倒 F 天线；R22(0Ω) 天线接地臂；C1/C20 不焊
 * J1 排线（A1466）：D+/D− = PB11/PB10；受控 3V3 ×3、受控 5V ×1；LID 经 R3 10k 上拉到 PAD_3V3（不进 MCU） */
