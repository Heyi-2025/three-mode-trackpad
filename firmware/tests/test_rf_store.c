/* 模拟相对地址、整块擦除、单向编程、掉电与回读故障。无需芯片或 WCH 工具链。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rf_store.h"
#include "ISP585.h"

#define A 0x5000u
#define B 0x6000u

static uint8_t flash[EEPROM_MAX_SIZE];
static unsigned erases, writes, passed;
static uint32_t unreadable, last_erase;
static bool damage_commit;
static const uint8_t local[6] = {1, 2, 3, 4, 5, 6};
static const uint8_t p1[6] = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16};
static const uint8_t p2[6] = {0x21, 0x22, 0x23, 0x24, 0x25, 0x26};
static const uint8_t nil[6] = {0};
static const uint8_t erased[6] = {255, 255, 255, 255, 255, 255};

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); exit(1); \
} passed++; } while (0)

static void check_io(uint32_t addr, const void *buf, uint32_t len)
{
    if (!buf || ((uintptr_t)buf & 3u) || addr < A || addr >= 0x7000u ||
        len == 0 || len > EEPROM_PAGE_SIZE || addr % EEPROM_BLOCK_SIZE + len > EEPROM_PAGE_SIZE) {
        fprintf(stderr, "invalid EEPROM access: %x + %u\n", (unsigned)addr, (unsigned)len);
        exit(1);
    }
}

uint32_t EEPROM_READ(uint32_t addr, void *buf, uint32_t len)
{
    check_io(addr, buf, len);
    if (addr == unreadable) return 1;
    memcpy(buf, flash + addr, len);
    return 0;
}

uint32_t EEPROM_ERASE(uint32_t addr, uint32_t len)
{
    if ((addr != A && addr != B) || len != EEPROM_BLOCK_SIZE) abort();
    erases++;
    last_erase = addr;
    memset(flash + addr, 0xff, len);
    return 0;
}

uint32_t EEPROM_WRITE(uint32_t addr, void *buf, uint32_t len)
{
    check_io(addr, buf, len);
    const uint8_t *data = buf;
    writes++;
    for (uint32_t i = 0; i < len; i++) flash[addr + i] &= data[i];
    if (damage_commit && addr % EEPROM_BLOCK_SIZE == 28u) flash[addr] = 0;
    return 0;
}

static bool loads(uint8_t role, const uint8_t expected[6])
{
    uint8_t peer[6];
    return rf_store_load(role, local, peer) && !memcmp(expected, peer, 6);
}

int main(void)
{
    uint8_t peer[6], first[32], second[32];
    memset(flash, 0xff, sizeof(flash));
    memcpy(peer, local, sizeof(peer));
    CHECK(!rf_store_load(1, local, peer) && !memcmp(peer, local, 6));
    CHECK(!rf_store_load(1, local, NULL));
    CHECK(!rf_store_load(1, NULL, peer));
    CHECK(!rf_store_save(0, local, p1) && !rf_store_save(3, local, p1));
    CHECK(!rf_store_save(1, local, NULL) && !rf_store_save(1, NULL, p1));
    CHECK(!rf_store_save(1, local, local) && !rf_store_save(1, nil, p1));
    CHECK(!rf_store_save(2, local, erased) && !rf_store_save(2, local, nil));
    CHECK(!erases && !writes);

    CHECK(rf_store_save(1, local, p1) && loads(1, p1));
    CHECK(last_erase == A && erases == 1 && writes == 2);
    CHECK(!rf_store_load(2, local, peer) && !rf_store_load(1, p2, peer));
    CHECK(rf_store_save(1, local, p1) && erases == 1 && writes == 2);
    memcpy(first, flash + A, 32);
    /* 已知 CRC 由独立实现 zlib.crc32 计算，含有效 CRC 的错版本/非法 ID 也必须拒绝。 */
    CHECK(!memcmp(first + 24, "\xb9\x9a\x65\xfe", 4));
    flash[A + 4] = 2;
    memcpy(flash + A + 24, "\x73\xd7\xcc\x51", 4);
    CHECK(!rf_store_load(1, local, peer));
    memcpy(flash + A, first, 32);
    memcpy(flash + A + 18, local, 6);
    memcpy(flash + A + 24, "\x7a\xf9\x19\x86", 4);
    CHECK(!rf_store_load(1, local, peer));
    memcpy(flash + A, first, 32);

    CHECK(rf_store_save(1, local, p2) && loads(1, p2));
    CHECK(erases == 2 && last_erase == B && !memcmp(flash + A, first, 32));
    memcpy(second, flash + B, 32);
    /* 第二个块只写了任意前缀便掉电。正文、CRC 或提交标记不完整时均要回退。 */
    for (size_t i = 0; i < 32; i++) {
        memset(flash + B, 0xff, 32);
        memcpy(flash + B, second, i);
        CHECK(loads(1, p1));
    }
    memcpy(flash + B, second, 32);
    for (size_t i = 0; i < 32; i++) {
        flash[B + i] ^= 1u;
        CHECK(loads(1, p1));
        flash[B + i] ^= 1u;
    }
    unreadable = B;
    CHECK(loads(1, p1));
    CHECK(!rf_store_save(1, local, p2) && erases == 2);
    unreadable = 0;
    CHECK(rf_store_save(1, local, p1) && loads(1, p1));
    CHECK(erases == 3 && last_erase == A && !memcmp(flash + B, second, 32));

    /* 第一块为 UINT32_MAX 代，第二块应写入 0 代并被认作更新。 */
    memset(flash, 0xff, sizeof(flash));
    memcpy(flash + A, first, 32);
    memset(flash + A + 8, 0xff, 4);
    memcpy(flash + A + 24, "\x82\xbf\x49\x43", 4);
    CHECK(loads(1, p1));
    CHECK(rf_store_save(1, local, p2) && loads(1, p2));
    CHECK(last_erase == B && !memcmp(flash + B + 8, nil, 4));
    CHECK(rf_store_save(1, local, p1) && last_erase == A && loads(1, p1));

    /* 接收器配对，新记录提交时发生静默损坏。校验失败后不能反复擦写。 */
    memset(flash, 0xff, sizeof(flash));
    CHECK(rf_store_save(2, local, p1) && loads(2, p1));
    damage_commit = true;
    CHECK(!rf_store_save(2, local, p2));
    damage_commit = false;
    CHECK(loads(2, p1));
    unsigned e = erases, w = writes;
    CHECK(!rf_store_save(2, local, p2) && !rf_store_save(2, local, p2));
    CHECK(rf_store_save(2, local, p1));
    CHECK(erases == e && writes == w);
    printf("rf_store_test: %u passed, 0 failed\n", passed);
    return 0;
}
