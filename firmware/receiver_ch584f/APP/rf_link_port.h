#pragma once
#include "mt2_app.h"

void rf_link_init(mt2_app_t *app);
void rf_link_tick(uint32_t now);
void rf_link_led(uint32_t now);
