/*
 * EVT 02 接收器（CH584F）· 板级 IO：配对键 PAIR(PB6)、双色 LED（R=PB17, B=PB16，低有效）、1ms 时基。
 * 引脚全部取自 board_evt02.h；灯效与配对流程待按 05_上板资料/01_首刷与配对.md 实板确认。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* 时钟 + GPIO + TMR0 1ms 节拍（最先调用，不阻塞） */
void board_io_init(void);

/* 双色灯（低有效，1=亮） */
void board_io_led(uint8_t red_on, uint8_t blue_on);

/* 主循环 ~10ms 调：灯效（未枚举/未配对慢闪、已连接常亮、配对中快闪） */
void board_io_led_tick(uint32_t now_ms, bool usb_configured, bool rf_linked, bool pairing);

uint32_t board_io_now_ms(void);
bool board_io_pair_pressed(void);   /* 配对键按下=接地=1 */
