#include "mt2_radio.h"
#include <string.h>

/* 0 标志及版本，1 类别，2..7 源，8..13 目的，14..17 小端序号/配对流水号，
 * 18 输入代次，19 保留，20..39 原帧。物理层另加 CRC。ID 过滤不提供加密或认证。 */
enum { MAGIC = 0xD1, DISCOVER = 1, OFFER, CONFIRM, BOUND, DATA, NO_INPUT, ACK };
static const uint8_t any[6] = {0};
static const uint8_t erased[6] = {255,255,255,255,255,255};

static bool eq(const uint8_t *a, const uint8_t *b) { return memcmp(a,b,6) == 0; }
static bool valid(const uint8_t *a) { return a && !eq(a,any) && !eq(a,erased); }

static void pack(const mt2_radio_t *r, mt2_packet_t *p, uint8_t type,
                 const uint8_t *to, uint32_t seq)
{
    memset(p, 0, sizeof(*p));
    p->b[0] = MAGIC;
    p->b[1] = type;
    memcpy(p->b + 2, r->self, 6);
    memcpy(p->b + 8, to, 6);
    for (unsigned i = 0; i < 4; ++i) p->b[14+i] = (uint8_t)(seq >> (8*i));
}

bool mt2_radio_init(mt2_radio_t *r, uint8_t role, const uint8_t self[6],
                    const uint8_t peer[6], mt2_save_fn save)
{
    memset(r, 0, sizeof(*r));
    if ((role != MT2_TX && role != MT2_RX) || !valid(self)) return false;
    r->role = role;
    r->save = save;
    memcpy(r->self, self, 6);
    if (valid(peer) && !eq(self, peer)) {
        r->bound = true;
        memcpy(r->peer, peer, 6);
    }
    return true;
}

static void disconnect(mt2_radio_t *r)
{
    if (r->role == MT2_RX && r->input_active) r->cancel = true;
    if (r->role == MT2_TX && r->input_active) r->epoch++;
    r->linked = r->input_active = r->pending = false;
}

bool mt2_radio_take_cancel(mt2_radio_t *r)
{
    bool result = r->cancel;
    r->cancel = false;
    return result;
}

void mt2_radio_tick(mt2_radio_t *r, uint32_t now, bool key)
{
    if (r->linked && now - r->last_ms >= MT2_LINK_MS) {
        disconnect(r);
        r->timeouts++;
    }
    if (r->pairing && now - r->pair_ms >= MT2_PAIR_WINDOW_MS) r->pairing = false;
    if (!key) {
        r->pressing = r->latched = false;
    } else if (!r->pressing) {
        r->pressing = true;
        r->press_ms = now;
    } else if (!r->latched && now - r->press_ms >= MT2_PAIR_HOLD_MS) {
        r->latched = true;
        disconnect(r);
        r->pairing = true;
        r->pair_ms = r->next_pair = now;
        r->ticket = now ^ (r->seq * 2654435761u);
        r->store_error = false;
        memset(r->candidate, 0, 6);
    }
}

bool mt2_radio_frame(mt2_radio_t *r, uint32_t now, const uint8_t *frame, mt2_packet_t *out)
{
    if (r->role != MT2_TX || r->pairing || !r->bound) return false;
    if (!frame && r->input_active) r->epoch++;
    r->input_active = frame != NULL;
    pack(r, out, frame ? DATA : NO_INPUT, r->peer, ++r->seq);
    out->b[18] = r->epoch;
    if (frame) memcpy(out->b + 20, frame, MT2_FRAME_LEN);
    r->sent_ms = now;
    r->last_tx = *out;
    r->pending = true;
    r->retried = false;
    return true;
}

bool mt2_radio_poll(mt2_radio_t *r, uint32_t now, mt2_packet_t *out)
{
    if (r->role != MT2_TX) return false;
    if (r->pairing && (int32_t)(now - r->next_pair) >= 0) {
        pack(r, out, valid(r->candidate) ? CONFIRM : DISCOVER, r->candidate, r->ticket);
        r->next_pair = now + 80;
        return true;
    }
    if (!r->pairing && r->pending && !r->retried && now - r->sent_ms >= 4 &&
        now - r->sent_ms < 6) {
        *out = r->last_tx;
        r->retried = true;
        r->retries++;
        return true;
    }
    return false;
}

/* 保存成功后才换对端。Flash 错误中止本轮，不在循环中持续擦写。 */
static bool commit(mt2_radio_t *r, const uint8_t *peer)
{
    r->pairing = false;
    if (r->bound && eq(peer,r->peer)) return true;
    if (!r->save || !r->save(r->role, r->self, peer)) {
        r->store_error = true;
        return false;
    }
    memcpy(r->peer, peer, 6);
    r->bound = true;
    return true;
}

bool mt2_radio_receive(mt2_radio_t *r, uint32_t now, const mt2_packet_t *in,
                       mt2_packet_t *reply, const uint8_t **frame)
{
    const uint8_t *p = in->b, *src = p + 2, *dst = p + 8;
    uint8_t type = p[1];
    uint32_t n = 0;
    *frame = NULL;
    if (p[0] != MAGIC || p[19] || !valid(src) || eq(src,r->self)) return false;
    for (unsigned i=0; i<4; ++i) n |= (uint32_t)p[14+i] << (8*i);
    if (r->role == MT2_RX && r->pairing && type == DISCOVER && eq(dst,any)) {
        if (valid(r->candidate) && !eq(src,r->candidate)) return false;
        memcpy(r->candidate, src, 6);
        r->ticket = n;
        pack(r, reply, OFFER, src, n);
        return true;
    }
    if (!eq(dst,r->self)) return false;
    if (r->role == MT2_RX && type == CONFIRM) {
        if (r->pairing) {
            if (!eq(src,r->candidate) || n != r->ticket || !commit(r,src)) return false;
        } else if (!r->bound || !eq(src,r->peer)) return false;
        /* 首次 BOUND 可能因 Flash 耗时错过收窗。重复确认只回包，不重写。 */
        pack(r, reply, BOUND, src, n);
        return true;
    }
    if (r->pairing) {
        if (r->role != MT2_TX || n != r->ticket) return false;
        if (type == OFFER && !valid(r->candidate)) {
            memcpy(r->candidate, src, 6);
            r->next_pair = now;
        } else if (type == BOUND && eq(src,r->candidate)) {
            (void)commit(r,src);
        }
        return false;
    }
    if (!r->bound || !eq(src,r->peer)) return false;
    if (r->role == MT2_TX) {
        if (type == ACK && r->pending && n == r->seq) {
            r->pending = false;
            r->linked = true;
            r->last_ms = now;
            r->acks++;
        }
        return false;
    }
    if (type != DATA && type != NO_INPUT) return false;
    mt2_snapshot_t snap;
    if (type == DATA && !mt2_frame_parse(p+20, &snap)) return false;
    if (r->linked && (int32_t)(n - r->seq) < 0) return false;
    pack(r, reply, ACK, src, n);
    if (r->linked && n == r->seq) {
        r->repeats++;
        return true; /* 重发只回 ACK，既不重复输入也不延长快照寿命 */
    }
    if (r->input_active && (type == NO_INPUT || p[18] != r->last_epoch)) r->cancel = true;
    r->input_active = type == DATA;
    r->last_epoch = p[18];
    r->seq = n;
    r->linked = true;
    r->last_ms = now;
    r->accepted++;
    if (type == DATA) *frame = p + 20;
    return true;
}
