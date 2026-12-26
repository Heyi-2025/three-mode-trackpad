#pragma once
#include <stdint.h>
#define EEPROM_PAGE_SIZE  256u
#define EEPROM_BLOCK_SIZE 4096u
#define EEPROM_MAX_SIZE   0x8000u

uint32_t EEPROM_READ(uint32_t addr, void *buf, uint32_t len);
uint32_t EEPROM_WRITE(uint32_t addr, void *buf, uint32_t len);
uint32_t EEPROM_ERASE(uint32_t addr, uint32_t len);
