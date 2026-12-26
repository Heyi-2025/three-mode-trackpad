/* EVT 02，参考 WCH 的 SpeedTest_RF_Basic_Tx/Rx。主板发包后短收窗等 ACK，
 * 接收器收包后由主循环决定是否应答。每次 DMA 结束后才重新使用相应缓冲区。 */
#include "HAL.h"
#include "wchrf.h"
#include "rf_wch.h"
#include "rf_store.h"
#include <string.h>

#define ACCESS_ADDR 0xA63D79C5u
#define CRC_INIT    0xB17C35u
#define RF_CHANNEL  16u
#define BARRIER()   __asm__ volatile ("" ::: "memory")

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];
static __attribute__((aligned(4))) uint8_t tx_buf[264], rx_buf[264];
static rfipRx_t rx;
static rfipTx_t tx;
static mt2_packet_t inbox;
enum state { IDLE, TX, RX, RECEIVED };
static volatile enum state state;
static bool receiver;
static volatile uint32_t started;
static volatile struct {
    uint32_t tx_ok, rx_ok, bad_crc, bad_length, timeouts, errors, resets, busy, listen_windows;
    int8_t rssi;
} stats;

__INTERRUPT __HIGH_CODE
void BB_IRQHandler(void) { BB_IRQLibHandler(); }

__HIGH_CODE
static void listen(void)
{
    state = RX;
    if (RFIP_SetRx(&rx)) {
        stats.errors++;
        state = IDLE;
    }
}

__HIGH_CODE
static void radio_irq(rfRole_States_t flags, uint8_t id)
{
    (void)id;
    if (state == TX && (flags & RF_STATE_TX_FINISH)) {
        stats.tx_ok++;
        listen(); /* 立刻切到收 ACK（主板）或下一帧（接收器） */
    } else if (state == RX && (flags & RF_STATE_RX_CRCERR)) {
        stats.bad_crc++;
        state = IDLE;
    } else if (state == RX && (flags & RF_STATE_RX)) {
        BARRIER();
        if (rx_buf[1] == MT2_RF_LEN) {
            stats.rssi = RFIP_ReadRssi();
            stats.rx_ok++;
            memcpy(inbox.b, rx_buf + 2, MT2_RF_LEN);
            BARRIER();
            state = RECEIVED;
        } else {
            stats.bad_length++;
            state = IDLE;
        }
    } else if ((state == TX || state == RX) && (flags & RF_STATE_TIMEOUT)) {
        if (state == RX && receiver) stats.listen_windows++;
        else stats.timeouts++;
        state = IDLE;
    }
}

static void send_packet(const mt2_packet_t *p, uint32_t now)
{
    if (state != IDLE) return;
    tx_buf[0] = 0x55;
    tx_buf[1] = MT2_RF_LEN;
    memcpy(tx_buf + 2, p->b, MT2_RF_LEN);
    BARRIER();
    started = now;
    state = TX;
    if (RFIP_SetTxStart() || RFIP_SetTxParm(&tx)) {
        (void)RFRole_Stop();
        stats.errors++;
        state = IDLE;
    }
}

bool rf_wch_init(mt2_radio_t *link, uint8_t role)
{
    __attribute__((aligned(4))) uint8_t self[8] = {0};
    uint8_t peer[6];
    if (GetMACAddress(self)) return false;
    bool bound = rf_store_load(role, self, peer);
    if (!mt2_radio_init(link, role, self, bound ? peer : NULL, rf_store_save)) return false;
    receiver = role == MT2_RX;
    CH58x_BLEInit();
    HAL_Init();
    rfRoleConfig_t conf = {0};
    conf.TxPower = LL_TX_PWR_4_DBM;
    conf.rfProcessCB = radio_irq;
    conf.processMask = RF_STATE_TX_FINISH | RF_STATE_RX | RF_STATE_RX_CRCERR | RF_STATE_TIMEOUT;
    if (RFRole_BasicInit(&conf)) return false;
    rfRoleParam_t param = {0};
    param.accessAddress = ACCESS_ADDR;
    param.crcInit = CRC_INIT;
    param.properties = LLE_MODE_PHY_2M;
    param.sendInterval = 1999 * 2;
    param.sendTime = 20 * 2;
    if (RFRole_SetParam(&param)) return false;

    rx.accessAddress = tx.accessAddress = ACCESS_ADDR;
    rx.crcInit = tx.crcInit = CRC_INIT;
    rx.frequency = tx.frequency = RF_CHANNEL;
    rx.properties = tx.properties = LLE_MODE_PHY_2M;
    rx.rxDMA = (uint32_t)(uintptr_t)rx_buf;
    rx.rxMaxLen = MT2_RF_LEN;
    rx.timeOut = receiver ? 60000 : 4200; /* 0.5us 单位，接收器 30ms 轮换，主板等 2.1ms */
    tx.txDMA = (uint32_t)(uintptr_t)tx_buf;
    tx.sendCount = 1;
    state = IDLE;
    PFIC_EnableIRQ(BLEB_IRQn);
    PFIC_EnableIRQ(BLEL_IRQn);
    return true;
}

static bool overdue(uint32_t now)
{
    enum state current = state;
    if (current != TX && current != RX) return false;
    return now - started >= (receiver && current == RX ? 40u : 6u);
}

const uint8_t *rf_wch_service(mt2_radio_t *link, uint32_t now, bool pressed)
{
    TMOS_SystemProcess();
    mt2_radio_tick(link, now, pressed);
    const uint8_t *frame = NULL;
    mt2_packet_t reply;
    /* 正常收窗由中断结束。若回调丢失，停掉本轮，解除永久忙态。 */
    if (overdue(now)) {
        PFIC_DisableIRQ(BLEB_IRQn);
        PFIC_DisableIRQ(BLEL_IRQn);
        if (overdue(now)) {
            (void)RFRole_Stop();
            state = IDLE;
            stats.resets++;
        }
        PFIC_EnableIRQ(BLEL_IRQn);
        PFIC_EnableIRQ(BLEB_IRQn);
    }
    if (state == RECEIVED) {
        /* ISR 在下一次收窗可能覆盖 inbox，应用看到的是独立副本。 */
        static mt2_packet_t packet;
        BARRIER();
        packet = inbox;
        state = IDLE;
        if (mt2_radio_receive(link, now, &packet, &reply, &frame)) send_packet(&reply, now);
    }
    if (state == IDLE) {
        if (receiver) {
            started = now;
            listen();
        } else if (mt2_radio_poll(link, now, &reply)) send_packet(&reply, now);
    }
    return frame;
}

void rf_wch_send_frame(mt2_radio_t *link, uint32_t now, const uint8_t *frame)
{
    /* 忙时保留前一包的序号和 ACK 状态，下一节拍重新采集最新快照。 */
    if (state != IDLE) {
        stats.busy++;
        return;
    }
    mt2_packet_t out;
    if (mt2_radio_frame(link, now, frame, &out)) send_packet(&out, now);
}
