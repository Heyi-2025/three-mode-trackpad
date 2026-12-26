/*
 * EVT 02 主板（CH585M）· 板级 IO：电源使能、拨挡 SW1、WAKE 键、双色 LED、VBAT ADC、1ms 时基。
 * 引脚全部取自 board_evt02.h（网络表），不直接写 PAx/PBx 数字。
 * ⚠️ ADC 换算与 SW1 触点组合需回板标定。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* 时钟 + GPIO + TMR0 1ms 节拍（应最先调用；不会阻塞） */
void board_io_init(void);

/* 上电时序：EN_3V3 → 等 20ms → EN_5V（TPS61240 给 A1466 排线 5V）。内部用 mDelaymS，只在开机调一次 */
void board_io_power_up(void);

/* 双色灯（低有效，1=亮） */
void board_io_led(uint8_t red_on, uint8_t blue_on);

/* 1ms 节拍计数（TMR0 中断累加；溢出约 49.7 天，够用） */
uint32_t board_io_now_ms(void);

/* TMR0 中断里调用（board_io.c 的 TMR0_IRQHandler 已接好） */
void board_io_tick_1ms_isr(void);

/* WAKE 键 / 配对键（按下=接地=1） */
bool board_io_wake_pressed(void);

/* VBAT 分压 ADC（PA4，A0）：raw 为 ADC 原始码；mv 需回板按实际分压/参考标定 */
uint16_t board_io_vbat_raw(void);
