#pragma once
#include <stdint.h>
#define __INTERRUPT
#define __HIGH_CODE
#define BLE_MEMHEAP_SIZE 6144
#define PFIC_EnableIRQ(i) ((void)0)
#define PFIC_DisableIRQ(i) ((void)0)
#define HAL_Init() ((void)0)
#define CH58x_BLEInit() ((void)0)
int GetMACAddress(uint8_t *id);
