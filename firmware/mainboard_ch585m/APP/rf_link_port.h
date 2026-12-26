#pragma once
#include "mt2_radio.h"

void rf_link_init(void);
void rf_link_tick(uint32_t now);
void rf_link_send_frame(uint32_t now, const uint8_t *frame);
void rf_link_led(uint32_t now, bool host_ready);
