/* 2.4G 状态机双端离线测试。模拟丢包、乱序和两份独立持久化记录，不依赖 WCH SDK。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mt2_radio.h"

static unsigned passed;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #c); \
    exit(1); } ++passed; } while (0)

static const uint8_t main_id[6] = {1,2,3,4,5,6}, dongle_id[6] = {6,5,4,3,2,1};
static const uint8_t other[6] = {7,8,9,10,11,12}, zero[6] = {0};
static const uint8_t erased[6] = {255,255,255,255,255,255};
static mt2_radio_t tx, rx;
static uint8_t down[MT2_FRAME_LEN], up[MT2_FRAME_LEN];
static uint8_t flash[3][6], fail_role;
static unsigned writes[3];

static bool save(uint8_t role, const uint8_t self[6], const uint8_t peer[6])
{
    CHECK(role == MT2_TX || role == MT2_RX);
    CHECK(!memcmp(self, role == MT2_TX ? main_id : dongle_id, 6));
    CHECK(!memcmp(peer, role == MT2_TX ? dongle_id : main_id, 6));
    writes[role]++;
    if (fail_role == role) return false;
    memcpy(flash[role], peer, 6);
    return true;
}

static void reboot(void)
{
    CHECK(mt2_radio_init(&tx, MT2_TX, main_id, flash[MT2_TX], save));
    CHECK(mt2_radio_init(&rx, MT2_RX, dongle_id, flash[MT2_RX], save));
}

static void setup(bool bound)
{
    fail_role = 0;
    memset(writes, 0, sizeof(writes));
    memset(flash, 0xFF, sizeof(flash));
    if (bound) {
        memcpy(flash[MT2_TX], dongle_id, 6);
        memcpy(flash[MT2_RX], main_id, 6);
    }
    reboot();
    CHECK(tx.bound == bound && rx.bound == bound);
}

static void receive(mt2_radio_t *r, uint32_t now, const mt2_packet_t *p,
                    mt2_packet_t *reply, const uint8_t *expected)
{
    mt2_packet_t tmp;
    const uint8_t *frame = p->b; /* 要求所有返回路径都清理旧指针 */
    bool send = mt2_radio_receive(r, now, p, reply ? reply : &tmp, &frame);
    CHECK(send == (reply != NULL));
    if (expected) {
        CHECK(frame == p->b + 20);
        CHECK(!memcmp(frame, expected, MT2_FRAME_LEN));
    } else {
        CHECK(!frame);
    }
}

static void hold(mt2_radio_t *r, uint32_t now)
{
    mt2_radio_tick(r, now - MT2_PAIR_HOLD_MS - 1, false);
    mt2_radio_tick(r, now - MT2_PAIR_HOLD_MS, true);
    mt2_radio_tick(r, now - 1, true);
    CHECK(!r->pairing);
    mt2_radio_tick(r, now, true);
    CHECK(r->pairing);
}

static mt2_packet_t confirm_request(uint32_t now)
{
    mt2_packet_t d, offer, confirm;
    hold(&tx, now);
    hold(&rx, now);
    CHECK(mt2_radio_poll(&tx, now, &d));
    receive(&rx, now, &d, &offer, NULL);
    receive(&tx, now, &offer, NULL, NULL);
    CHECK(mt2_radio_poll(&tx, now, &confirm));
    return confirm;
}

static void test_window(void)
{
    CHECK(!mt2_radio_init(&rx, 0, dongle_id, NULL, NULL));
    CHECK(!mt2_radio_init(&rx, MT2_RX, NULL, NULL, NULL));
    CHECK(!mt2_radio_init(&rx, MT2_RX, zero, NULL, NULL));
    CHECK(!mt2_radio_init(&rx, MT2_RX, erased, NULL, NULL));
    CHECK(mt2_radio_init(&rx, MT2_RX, dongle_id, dongle_id, NULL) && !rx.bound);
    setup(false);
    mt2_packet_t d, again;
    CHECK(!mt2_radio_frame(&tx, 10, down, &d));
    CHECK(!mt2_radio_frame(&rx, 10, down, &d));
    CHECK(!mt2_radio_poll(&rx, 10, &d));
    uint32_t t = UINT32_MAX - 40;
    hold(&tx, t);
    CHECK(mt2_radio_poll(&tx, t, &d));
    CHECK(!memcmp(d.b + 8, zero, 6));
    receive(&rx, t, &d, NULL, NULL); /* 接收器未开配对窗口 */
    CHECK(!mt2_radio_poll(&tx, t + 79, &again));
    CHECK(mt2_radio_poll(&tx, t + 80, &again) && !memcmp(&again, &d, sizeof(d)));
    mt2_radio_tick(&tx, t + MT2_PAIR_WINDOW_MS - 1, true);
    CHECK(tx.pairing);
    mt2_radio_tick(&tx, t + MT2_PAIR_WINDOW_MS, true);
    CHECK(!tx.pairing && !tx.bound && !mt2_radio_poll(&tx, t + MT2_PAIR_WINDOW_MS, &d));
    mt2_radio_tick(&tx, t + MT2_PAIR_WINDOW_MS + 1, true);
    CHECK(!tx.pairing); /* 一直按住不应自动重开 */
    setup(false);
    d = confirm_request(4000);
    mt2_radio_tick(&rx, 4000 + MT2_PAIR_WINDOW_MS, false);
    receive(&rx, 4000 + MT2_PAIR_WINDOW_MS, &d, NULL, NULL);
    CHECK(!rx.pairing && !rx.bound && writes[MT2_RX] == 0);
    setup(true);
    hold(&tx, 3000);
    CHECK(!mt2_radio_frame(&tx, 3001, down, &d));
    mt2_radio_tick(&tx, 3000 + MT2_PAIR_WINDOW_MS, false);
    CHECK(tx.bound && mt2_radio_frame(&tx, 3000 + MT2_PAIR_WINDOW_MS, down, &d));
}

static void test_pair_and_power_loss(void)
{
    setup(false);
    uint32_t t = 7000;
    mt2_packet_t d, offer, confirm, bound, bad, again;
    hold(&tx, t);
    hold(&rx, t);
    CHECK(mt2_radio_poll(&tx, t, &d));
    receive(&rx, t, &d, &offer, NULL);
    bad = d;
    memcpy(bad.b + 2, other, 6);
    receive(&rx, t, &bad, NULL, NULL); /* 首位候选已锁定 */
    bad = offer;
    bad.b[14] ^= 1;
    receive(&tx, t, &bad, NULL, NULL);
    CHECK(!memcmp(tx.candidate, zero, 6));
    receive(&tx, t + 1, &offer, NULL, NULL);
    CHECK(mt2_radio_poll(&tx, t + 1, &confirm));
    bad = confirm;
    bad.b[14]++;
    receive(&rx, t + 1, &bad, NULL, NULL);
    CHECK(!writes[MT2_RX] && !rx.bound);
    /* 丢失第一次确认，80ms 后重发。 */
    CHECK(mt2_radio_poll(&tx, t + 81, &again) && !memcmp(&again, &confirm, sizeof(again)));
    receive(&rx, t + 81, &again, &bound, NULL);
    CHECK(rx.bound && !rx.pairing && writes[MT2_RX] == 1);
    /* BOUND 丢失，接收器在第二次确认前掉电并恢复。 */
    CHECK(mt2_radio_init(&rx, MT2_RX, dongle_id, flash[MT2_RX], save));
    CHECK(mt2_radio_poll(&tx, t + 161, &again));
    receive(&rx, t + 161, &again, &bound, NULL);
    CHECK(writes[MT2_RX] == 1);
    bad = bound;
    memcpy(bad.b + 2, other, 6);
    receive(&tx, t + 161, &bad, NULL, NULL);
    CHECK(tx.pairing && !tx.bound && !writes[MT2_TX]);
    receive(&tx, t + 162, &bound, NULL, NULL);
    receive(&tx, t + 163, &bound, NULL, NULL);
    CHECK(tx.bound && !tx.pairing && writes[MT2_TX] == 1);
    reboot();
    CHECK(tx.bound && rx.bound && !tx.linked && !rx.linked);
    CHECK(mt2_radio_frame(&tx, t + 200, down, &d));
    receive(&rx, t + 200, &d, &again, down);
    receive(&tx, t + 201, &again, NULL, NULL);
    CHECK(tx.linked && rx.linked);
    confirm = confirm_request(t + 3000);
    receive(&rx, t + 3000, &confirm, &bound, NULL);
    receive(&tx, t + 3000, &bound, NULL, NULL);
    CHECK(writes[MT2_RX] == 1 && writes[MT2_TX] == 1); /* 同一对不磨损 Flash */
}

static void test_store_failure(void)
{
    for (uint8_t role = MT2_TX; role <= MT2_RX; role++) {
        setup(false);
        memcpy(flash[role], other, 6);
        reboot();
        fail_role = role;
        mt2_radio_t *failed = role == MT2_TX ? &tx : &rx;
        mt2_packet_t confirm = confirm_request(4000), bound;
        if (role == MT2_RX) {
            receive(&rx, 4000, &confirm, NULL, NULL);
            receive(&rx, 4001, &confirm, NULL, NULL);
            CHECK(!tx.bound && tx.pairing);
        } else {
            receive(&rx, 4000, &confirm, &bound, NULL);
            receive(&tx, 4000, &bound, NULL, NULL);
            receive(&tx, 4001, &bound, NULL, NULL);
            CHECK(rx.bound);
        }
        CHECK(failed->store_error && !failed->pairing && writes[role] == 1);
        CHECK(failed->bound && !memcmp(failed->peer, other, 6));
        reboot();
        CHECK(!memcmp(failed->peer, other, 6));
        fail_role = 0;
        confirm = confirm_request(8000);
        receive(&rx, 8000, &confirm, &bound, NULL);
        receive(&tx, 8000, &bound, NULL, NULL);
        CHECK(writes[role] == 2 && !failed->store_error);
        CHECK(!memcmp(tx.peer, dongle_id, 6) && !memcmp(rx.peer, main_id, 6));
    }
}

static void test_filters(void)
{
    setup(true);
    mt2_packet_t data, bad, ack;
    CHECK(mt2_radio_frame(&tx, 5, down, &data));
    const struct { uint8_t off, mask; } corrupt[] = {
        {0,1}, {1,0x80}, {2,1}, {8,1}, {19,1}, {20,1}, {22,2}, {23,0x80}, {24,4}
    };
    for (unsigned i = 0; i < sizeof(corrupt)/sizeof(*corrupt); i++) {
        bad = data;
        bad.b[corrupt[i].off] ^= corrupt[i].mask;
        receive(&rx, 5, &bad, NULL, NULL);
        CHECK(!rx.linked && !rx.accepted && !rx.cancel);
    }
    const uint8_t *invalid[] = {zero, erased, dongle_id};
    for (unsigned i = 0; i < 3; i++) {
        bad = data;
        memcpy(bad.b + 2, invalid[i], 6);
        receive(&rx, 5, &bad, NULL, NULL);
    }
    receive(&rx, 5, &data, &ack, down);
    for (int i = 2; i <= 14; i += 6) {
        bad = ack;
        bad.b[i] ^= 1; /* 错误来源、目的或序号 */
        receive(&tx, 5, &bad, NULL, NULL);
        CHECK(tx.pending && !tx.linked);
    }
    receive(&tx, 6, &ack, NULL, NULL);
    receive(&tx, 7, &ack, NULL, NULL);
    CHECK(tx.linked && !tx.pending && tx.acks == 1 && tx.last_ms == 6);
}

static void test_retry_and_wrap(void)
{
    setup(true);
    tx.seq = UINT32_MAX - 1;
    uint32_t t = UINT32_MAX - 2;
    mt2_packet_t old, retry, ack, newer, newest;
    CHECK(mt2_radio_frame(&tx, t, down, &old) && tx.seq == UINT32_MAX);
    receive(&rx, t, &old, &ack, down);
    CHECK(!mt2_radio_poll(&tx, t + 3, &retry));
    CHECK(mt2_radio_poll(&tx, t + 4, &retry) && !memcmp(&old, &retry, sizeof(old)));
    CHECK(!mt2_radio_poll(&tx, t + 5, &retry) && tx.retries == 1);
    receive(&rx, t + 4, &retry, &ack, NULL);
    CHECK(rx.accepted == 1 && rx.repeats == 1 && rx.last_ms == t);
    CHECK(mt2_radio_frame(&tx, t + 10, up, &newer) && tx.seq == 0);
    receive(&tx, t + 11, &ack, NULL, NULL);
    CHECK(tx.pending && !tx.acks);
    receive(&rx, t + 11, &newer, &ack, up); /* 正常抬指不是断开 */
    CHECK(!mt2_radio_take_cancel(&rx) && rx.seq == 0 && rx.accepted == 2);
    receive(&rx, t + 12, &old, NULL, NULL);
    CHECK(!mt2_radio_poll(&tx, t + 18, &retry)); /* 过重发窗口 */
    CHECK(mt2_radio_frame(&tx, t + 20, down, &newest));
    receive(&rx, t + 20, &newest, &ack, down);
    receive(&rx, t + 21, &newer, NULL, NULL);
    CHECK(rx.seq == 1 && rx.accepted == 3 && rx.last_ms == t + 20);
    receive(&tx, t + 21, &ack, NULL, NULL);
    CHECK(!mt2_radio_poll(&tx, t + 24, &retry) && tx.acks == 1);
}

static void test_timeout(void)
{
    setup(true);
    tx.seq = 500;
    uint32_t t = UINT32_MAX - 60;
    mt2_packet_t data, ack;
    CHECK(mt2_radio_frame(&tx, t, down, &data));
    receive(&rx, t, &data, &ack, down);
    receive(&tx, t, &ack, NULL, NULL);
    receive(&rx, t + 79, &data, &ack, NULL);
    mt2_radio_tick(&rx, t + 79, false);
    CHECK(rx.linked && !mt2_radio_take_cancel(&rx));
    mt2_radio_tick(&rx, t + 80, false);
    mt2_radio_tick(&tx, t + 80, false);
    CHECK(!rx.linked && !tx.linked && rx.timeouts == 1 && tx.timeouts == 1);
    CHECK(mt2_radio_take_cancel(&rx) && !mt2_radio_take_cancel(&rx));
    CHECK(!mt2_radio_take_cancel(&tx));
    CHECK(mt2_radio_init(&tx, MT2_TX, main_id, flash[MT2_TX], save));
    CHECK(mt2_radio_frame(&tx, t + 90, down, &data));
    receive(&rx, t + 90, &data, &ack, down);
    CHECK(rx.linked && rx.seq == 1);
    mt2_radio_tick(&rx, t + 91, true);
    mt2_radio_tick(&rx, t + 2090, true);
    CHECK(mt2_radio_take_cancel(&rx) && !rx.pairing);
    CHECK(mt2_radio_frame(&tx, t + 2090, down, &data));
    receive(&rx, t + 2090, &data, &ack, down);
    mt2_radio_tick(&rx, t + 2091, true);
    CHECK(rx.pairing && !rx.linked && mt2_radio_take_cancel(&rx));
}

static void test_epoch(void)
{
    setup(true);
    tx.epoch = 255;
    mt2_packet_t data, ack, offline;
    CHECK(mt2_radio_frame(&tx, 10, down, &data));
    receive(&rx, 10, &data, &ack, down);
    CHECK(mt2_radio_frame(&tx, 20, NULL, &offline) && tx.epoch == 0);
    CHECK(mt2_radio_frame(&tx, 30, down, &data)); /* NO_INPUT 丢失 */
    receive(&rx, 30, &data, &ack, down);
    CHECK(mt2_radio_take_cancel(&rx) && !mt2_radio_take_cancel(&rx));
    receive(&rx, 31, &offline, NULL, NULL); /* 过时断开不应取消新会话 */
    CHECK(!mt2_radio_take_cancel(&rx));
    CHECK(mt2_radio_frame(&tx, 40, NULL, &offline));
    receive(&rx, 40, &offline, &ack, NULL);
    CHECK(mt2_radio_take_cancel(&rx) && !rx.input_active && rx.linked);
    CHECK(mt2_radio_frame(&tx, 50, NULL, &offline) && tx.epoch == 1);
    receive(&rx, 50, &offline, &ack, NULL);
    CHECK(!mt2_radio_take_cancel(&rx));
    mt2_radio_tick(&rx, 130, false);
    CHECK(!rx.linked && !mt2_radio_take_cancel(&rx));
}

static void test_one_way_loss(void)
{
    setup(true);
    mt2_packet_t data, ack;
    for (uint32_t t = 0; t < MT2_LINK_MS; t += 10) {
        mt2_radio_tick(&tx, t, false);
        mt2_radio_tick(&rx, t, false);
        CHECK(mt2_radio_frame(&tx, t, down, &data));
        receive(&rx, t, &data, &ack, down);
        if (t == 0) receive(&tx, t, &ack, NULL, NULL);
    }
    /* 仅反向 ACK 长时间丢失，TX 超时恰逢触控板断开，唯一的 NO_INPUT 也丢失。 */
    mt2_radio_tick(&tx, 80, false);
    mt2_radio_tick(&rx, 80, false);
    CHECK(!tx.linked && rx.linked);
    CHECK(mt2_radio_frame(&tx, 80, NULL, &data));
    CHECK(mt2_radio_frame(&tx, 90, down, &data));
    receive(&rx, 90, &data, &ack, down);
    CHECK(mt2_radio_take_cancel(&rx));
}

int main(void)
{
    const uint16_t x[5] = {745, 3444}, y[5] = {2190, 336};
    mt2_pack_frame(255, 1, 3, 3, x, y, down);
    mt2_pack_frame(0, 0, 0, 0, NULL, NULL, up);
    test_window();
    test_pair_and_power_loss();
    test_store_failure();
    test_filters();
    test_retry_and_wrap();
    test_timeout();
    test_epoch();
    test_one_way_loss();
    printf("mt2_radio_test: %u passed, 0 failed\n", passed);
    return 0;
}
