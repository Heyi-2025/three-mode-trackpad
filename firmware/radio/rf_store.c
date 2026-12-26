/* 双块轮换保存绑定，先校验记录正文，最后单独写提交标记。
 * EEPROM 接口使用 DataFlash 相对偏移，SDK 的 BLE SNV 位于 0x7000 所在块。 */
#include "rf_store.h"
#include <stddef.h>
#include <string.h>
#include "CH58x_common.h"
#include "ISP585.h"

#define SLOT_A  0x5000u
#define SLOT_B  0x6000u
#define FORMAT_VERSION 1u

/* 记录中的整数按小端序编码。ISP585 要求 RAM 缓冲区按 4 字节对齐。 */
typedef struct {
    _Alignas(4) uint8_t magic[4];
    uint8_t version, role, reserved[2];
    uint8_t generation[4];
    uint8_t self[6], peer[6];
    uint8_t crc[4];
    uint8_t commit[4];
} record_t;

#define BODY_LEN offsetof(record_t, commit)

_Static_assert(EEPROM_BLOCK_SIZE == 4096u && SLOT_A + EEPROM_BLOCK_SIZE == SLOT_B &&
               SLOT_B + EEPROM_BLOCK_SIZE <= EEPROM_MAX_SIZE, "RF DataFlash blocks");
_Static_assert(sizeof(record_t) == 32 && BODY_LEN == 28 && sizeof(record_t) <= EEPROM_PAGE_SIZE,
               "RF binding format");
_Static_assert(_Alignof(record_t) >= 4 && BODY_LEN % 4 == 0, "ISP585 buffer alignment");

static const uint32_t offset[2] = {SLOT_A, SLOT_B};
static const uint8_t magic[4] = {'M', 'T', 'R', 'F'};
static const uint8_t commit[4] = {'B', 'I', 'N', 'D'};
static bool write_fault;

static uint32_t get32(const uint8_t p[4])
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put32(uint8_t p[4], uint32_t v)
{
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

/* CRC-32/ISO-HDLC 覆盖从 magic 到 peer 的 24 字节。 */
static uint32_t record_crc(const record_t *r)
{
    const uint8_t *bytes = (const uint8_t *)r;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < offsetof(record_t, crc); i++) {
        crc ^= bytes[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0);
        }
    }
    return ~crc;
}

static bool valid_id(const uint8_t id[6])
{
    static const uint8_t zero[6] = {0};
    static const uint8_t erased[6] = {255, 255, 255, 255, 255, 255};
    return id && memcmp(id, zero, 6) != 0 && memcmp(id, erased, 6) != 0;
}

static bool valid_pair(uint8_t role, const uint8_t self[6], const uint8_t peer[6])
{
    return (role == 1 || role == 2) && valid_id(self) && valid_id(peer) &&
           memcmp(self, peer, 6) != 0;
}

static bool valid_record(const record_t *r, uint8_t role, const uint8_t self[6])
{
    return !memcmp(r->commit, commit, sizeof(commit)) &&
           !memcmp(r->magic, magic, sizeof(magic)) && r->version == FORMAT_VERSION &&
           r->role == role && !memcmp(r->self, self, 6) && valid_pair(role, self, r->peer) &&
           get32(r->crc) == record_crc(r);
}

/* 即使其中一个块读取出错，也保留可读取的最新记录供 load 回退。
 * 只有两个块都读成功，save 才能确定哪个块可以安全擦除。 */
static bool scan(uint8_t role, const uint8_t self[6], record_t slots[2], int *latest)
{
    bool readable = true;
    *latest = -1;
    for (int i = 0; i < 2; i++) {
        if (EEPROM_READ(offset[i], &slots[i], sizeof(record_t)) != 0) {
            readable = false;
            continue;
        }
        if (!valid_record(&slots[i], role, self)) continue;
        if (*latest < 0) {
            *latest = i;
        } else {
            /* 代数按 32 位循环，0 比 UINT32_MAX 新一代。 */
            uint32_t delta = get32(slots[i].generation) - get32(slots[*latest].generation);
            if (delta && delta < 0x80000000u) *latest = i;
        }
    }
    return readable;
}

bool rf_store_load(uint8_t role, const uint8_t self[6], uint8_t peer[6])
{
    if ((role != 1 && role != 2) || !valid_id(self) || !peer) return false;
    record_t slots[2];
    int latest;
    (void)scan(role, self, slots, &latest);
    if (latest < 0) return false;
    memcpy(peer, slots[latest].peer, 6);
    return true;
}

bool rf_store_save(uint8_t role, const uint8_t self[6], const uint8_t peer[6])
{
    if (!valid_pair(role, self, peer)) return false;
    record_t slots[2];
    int latest;
    if (!scan(role, self, slots, &latest)) return false;
    if (latest >= 0 && !memcmp(peer, slots[latest].peer, 6)) return true;
    if (write_fault) return false;

    const uint32_t addr = offset[latest == 0 ? 1 : 0];
    const uint32_t gen = latest < 0 ? 1u : get32(slots[latest].generation) + 1u;
    record_t next = {0}, verify;
    memcpy(next.magic, magic, sizeof(magic));
    next.version = FORMAT_VERSION;
    next.role = role;
    put32(next.generation, gen);
    memcpy(next.self, self, 6);
    memcpy(next.peer, peer, 6);
    put32(next.crc, record_crc(&next));
    memcpy(next.commit, commit, sizeof(commit));

    if (EEPROM_ERASE(addr, EEPROM_BLOCK_SIZE) != 0 ||
        EEPROM_WRITE(addr, &next, BODY_LEN) != 0 ||
        EEPROM_READ(addr, &verify, BODY_LEN) != 0 || memcmp(&verify, &next, BODY_LEN) ||
        EEPROM_WRITE(addr + BODY_LEN, next.commit, sizeof(next.commit)) != 0 ||
        EEPROM_READ(addr, &verify, sizeof(verify)) != 0 || memcmp(&verify, &next, sizeof(next))) {
        write_fault = true;
        return false;
    }
    return true;
}
