/* EVT 02 的 2.4 GHz 对端绑定。role 1 为主板，2 为接收器，两端均使用 6 字节原始 ID。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 无有效记录时返回 false，保持 peer 原值。读失败时允许使用另一块的有效记录。 */
bool rf_store_load(uint8_t role, const uint8_t self[6], uint8_t peer[6]);

/* 主循环在配对完成后调用，避免在射频回调或 USB ISR 中擦写。
 * 相同绑定不擦写。擦写或回读校验失败后，本次上电禁止再次擦写，仍可读取。
 * DataFlash 相对偏移 [0x5000,0x7000) 由本模块独占。 */
bool rf_store_save(uint8_t role, const uint8_t self[6], const uint8_t peer[6]);
