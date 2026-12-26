/* CH585M / CH584F 共用 WCH RF Basic 收发。单包交接，不在 ISR 解析输入。 */
#pragma once
#include "mt2_radio.h"

bool rf_wch_init(mt2_radio_t *link, uint8_t role);
/* 传回应用层新帧（可为 NULL），在下次调用前有效。取消事件由调用者取走。 */
const uint8_t *rf_wch_service(mt2_radio_t *link, uint32_t now, bool pressed);
void rf_wch_send_frame(mt2_radio_t *link, uint32_t now, const uint8_t *frame);
