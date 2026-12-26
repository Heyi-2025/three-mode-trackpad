/* 真正的两份 rf_wch.c + 接收器 APP + 共享桥接和手势，模拟无线中断与 DMA。
 * 只验证软件交接和字节序列，不模拟天线、电气特性或芯片库的真实时序。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "wchrf.h"
#include "mt2_bridge.h"
#include "mt2_radio.h"
#include "rf_link_port.h"

bool tx_init(mt2_radio_t *, uint8_t);
void tx_frame(mt2_radio_t *, uint32_t, const uint8_t *);
const uint8_t *tx_service(mt2_radio_t *, uint32_t, bool);
void tx_buffers(uint8_t **, uint8_t **);
void rx_buffers(uint8_t **, uint8_t **);

static struct {
    pfnRfRoleProcess irq;
    uint8_t *tx, *rx;
    bool sending, listening;
} node[3];
static int role, locks, saved, stopped;
static bool key, suspended;
static mt2_radio_t sender;
static mt2_app_t app;
static mt2_bridge_t bridge;
static unsigned reports[64], mouse[3];
static uint32_t addr, crc;

int GetMACAddress(uint8_t *id) { memset(id, role, 6); return 0; }
bool rf_store_load(uint8_t r, const uint8_t *s, uint8_t *p)
{ (void)s; (void)p; assert(r == role); return false; }
bool rf_store_save(uint8_t r, const uint8_t *s, const uint8_t *p)
{ assert(!locks && r == role && s[0] == role && p[0] == 3-role); ++saved; return true; }
bool board_io_pair_pressed(void) { return key; }
void board_io_led(uint8_t r, uint8_t b) { (void)r; (void)b; }
void board_io_led_tick(uint32_t t, bool a, bool b, bool c) { (void)t; (void)a; (void)b; (void)c; }
bool usbfs_dev_port_configured(void) { return true; }
bool usbfs_dev_port_suspended(void) { return suspended; }
void usbfs_dev_port_lock(void) { assert(!locks); locks++; }
void usbfs_dev_port_unlock(void) { assert(locks == 1); locks--; }
void BB_IRQLibHandler(void) {}
void TMOS_SystemProcess(void) { assert(!locks); }
int8_t RFIP_ReadRssi(void) { return -52; }
bStatus_t RFRole_BasicInit(rfRoleConfig_t *conf)
{
    assert(conf->processMask == (RF_STATE_RX | RF_STATE_RX_CRCERR | RF_STATE_TX_FINISH | RF_STATE_TIMEOUT));
    node[role].irq = conf->rfProcessCB;
    return 0;
}
bStatus_t RFRole_SetParam(rfRoleParam_t *p)
{
    if (!addr) { addr = p->accessAddress; crc = p->crcInit; }
    assert(p->accessAddress == addr && p->crcInit == crc && p->properties == LLE_MODE_PHY_2M);
    assert(p->sendTime && p->sendInterval);
    return 0;
}
bStatus_t RFRole_Stop(void)
{
    ++stopped;
    node[role].sending = node[role].listening = false;
    return 0;
}
bStatus_t RFIP_SetTxStart(void)
{
    assert(!node[role].sending && !node[role].listening);
    node[role].sending = true;
    return 0;
}
bStatus_t RFIP_SetTxParm(rfipTx_t *p)
{
    assert(node[role].sending && p->sendCount == 1 && p->frequency == 16);
    assert(p->txDMA == (uint32_t)(uintptr_t)node[role].tx && !(p->txDMA & 3));
    assert(p->accessAddress == addr && p->crcInit == crc && p->properties == LLE_MODE_PHY_2M);
    return 0;
}
bStatus_t RFIP_SetRx(rfipRx_t *p)
{
    assert(!node[role].sending && !node[role].listening);
    assert(p->rxMaxLen == MT2_RF_LEN && p->frequency == 16);
    assert(p->rxDMA == (uint32_t)(uintptr_t)node[role].rx && !(p->rxDMA & 3));
    assert(p->accessAddress == addr && p->crcInit == crc && p->properties == LLE_MODE_PHY_2M);
    assert(p->timeOut == (role == MT2_TX ? 4200 : 60000));
    node[role].listening = true;
    return 0;
}
static void emit(void *ctx, const uint8_t *p, int len)
{
    (void)ctx;
    assert(len >= 8 && len < 64);
    reports[len]++;
    if (len == 8) { assert(p[0] == 2 && p[1] < 3); mouse[p[1]]++; }
}
static void tx_step(uint32_t t) { role = MT2_TX; assert(!tx_service(&sender,t,key)); }
static void rx_step(uint32_t t) { role = MT2_RX; rf_link_tick(t); assert(!locks); }
static void wire(int from, unsigned status)
{
    role = from;
    assert(node[from].sending);
    uint8_t *data = node[from].tx;
    assert(data[0] == 0x55 && data[1] == MT2_RF_LEN);
    node[from].sending = false;
    node[from].irq(RF_STATE_TX_FINISH,0);
    int to = 3 - from;
    role = to;
    assert(node[to].listening);
    memcpy(node[to].rx, data, MT2_RF_LEN + 2);
    node[to].listening = false;
    node[to].irq(status,0);
}
static void exchange(uint32_t t, unsigned ack)
{
    wire(MT2_TX,RF_STATE_RX);
    rx_step(t);
    wire(MT2_RX,ack);
    tx_step(t);
}
static void sample(uint32_t t, unsigned mask)
{
    mt2_touch_state_t touch = {.present = mask, .x = {2000,2400}, .y = {2000,2400}};
    uint8_t f[MT2_FRAME_LEN];
    mt2_bridge_update(&bridge,&touch);
    mt2_bridge_tick(&bridge,NULL,t,f);
    tx_step(t);
    tx_frame(&sender,t,f);
    assert(!memcmp(node[1].tx + 22,f,sizeof(f)));
}
int main(void)
{
    tx_buffers(&node[1].tx,&node[1].rx);
    rx_buffers(&node[2].tx,&node[2].rx);
    mt2_bridge_init(&bridge);
    mt2_app_init(&app,emit,NULL);
    uint8_t on = 1;
    assert(!mt2_app_feature_set(&app,0,2,&on,1,0));
    role = MT2_TX;
    assert(tx_init(&sender,MT2_TX));
    role = MT2_RX;
    rf_link_init(&app);
    key = true;
    rx_step(0); tx_step(0);
    role = MT2_RX;
    node[2].listening = false;
    node[2].irq(RF_STATE_TIMEOUT,0);
    rx_step(30);
    assert(node[2].listening);
    rx_step(2000); tx_step(2000);
    assert(stopped == 1 && node[2].listening); /* 故意漏掉监听回调后重开 */
    key = false;
    exchange(2000,RF_STATE_RX);
    exchange(2001,RF_STATE_RX);
    assert(saved == 2 && sender.bound && !sender.pairing);
    tx_step(2010); tx_frame(&sender,2010,NULL); exchange(2010,RF_STATE_RX);
    assert(sender.linked && !app.snap_valid);

    sample(2020,1);
    uint32_t pending_seq = sender.seq;
    tx_frame(&sender,2020,NULL);
    assert(sender.seq == pending_seq && sender.pending);
    exchange(2020,RF_STATE_TIMEOUT);
    mt2_app_tick(&app,2020);
    assert(app.rx_frames == 1 && reports[21] == 1);
    tx_step(2024); exchange(2024,RF_STATE_RX);
    assert(app.rx_frames == 1 && sender.retries == 1);
    for (uint32_t t=2030; t<=2400; t+=10) {
        sample(t,t<2060 ? 1 : t>=2220 && t<2270 ? 3 : 0);
        exchange(t,RF_STATE_RX);
        mt2_app_tick(&app,t);
    }
    assert(mouse[1] == 1 && mouse[2] == 1 && mouse[0] == 2 && reports[30]);
    sample(2410,1); exchange(2410,RF_STATE_RX); mt2_app_tick(&app,2410);
    rx_step(2490); mt2_app_tick(&app,2490);
    assert(!app.snap_valid && mouse[1] == 1 && mt2_emu_mt_enabled(&app.emu));

    unsigned previous_stops = (unsigned)stopped;
    sample(2500,1); wire(MT2_TX,RF_STATE_RX_CRCERR); rx_step(2500);
    assert(!app.snap_valid && node[2].listening);
    /* 模拟主板未收到中断：超出 6ms 由看门狗回到空闲，下一帧可继续。 */
    tx_step(2507); assert((unsigned)stopped == previous_stops + 1);
    sample(2510,1); exchange(2510,RF_STATE_RX); assert(app.snap_valid);
    suspended = true; rx_step(2511); assert(!app.snap_valid);
    sample(2520,1); exchange(2520,RF_STATE_RX); assert(!app.snap_valid);
    suspended = false; sample(2530,1); exchange(2530,RF_STATE_RX); assert(app.snap_valid);
    tx_step(2540); tx_frame(&sender,2540,NULL); exchange(2540,RF_STATE_RX);
    assert(!app.snap_valid && !locks && saved == 2);
    sample(2550,31); exchange(2550,RF_STATE_RX); mt2_app_tick(&app,2550);
    assert(app.snap.nf == 5 && reports[57] == 1);
    puts("PASS rf_pipeline: dual RF DMA, pairing, ACK retry, HID left/right, cancel, resume");
}
