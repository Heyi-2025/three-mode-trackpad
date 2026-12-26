/* sh tests/usb_device_stub/run.sh
 * 在两种端口上回放相同事件。只检查端口与 EP0 核心的交互，无法代替实物枚举。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "CH58x_common.h"

uint32_t board_io_now_ms(void) { return 100; }

#ifdef TEST_HS
#include "usbhs_device_port.c"
#define PORT(name) usbhs_dev_port_##name
#define BUF0 s_ep0_buf
#define BUF1 s_ep1_tx_buf
#define LEN0 R16_U2EP0_T_LEN
#define LEN1 R16_U2EP1_T_LEN
#define ADDR R8_USB2_DEV_AD
#define TX1 (R8_U2EP1_TX_CTRL & USBHS_UEP_T_RES_MASK)
#define STALL USBHS_UEP_T_RES_STALL
#define ACK USBHS_UEP_T_RES_ACK
#define NAK USBHS_UEP_T_RES_NAK
#else
#include "usbfs_device_port.c"
uint8_t *pEP0_RAM_Addr, *pEP1_RAM_Addr, *pEP2_RAM_Addr, *pEP3_RAM_Addr;
void USB_DeviceInit(void) {}
void DevEP1_IN_Deal(uint8_t n)
{
    R8_UEP1_T_LEN = n;
    R8_UEP1_CTRL = (R8_UEP1_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_ACK;
}
#define PORT(name) usbfs_dev_port_##name
#define BUF0 pEP0_DataBuf
#define BUF1 pEP1_IN_DataBuf
#define LEN0 R8_UEP0_T_LEN
#define LEN1 R8_UEP1_T_LEN
#define ADDR R8_USB_DEV_AD
#define TX1 (R8_UEP1_CTRL & MASK_UEP_T_RES)
#define STALL UEP_T_RES_STALL
#define ACK UEP_T_RES_ACK
#define NAK UEP_T_RES_NAK

static void fs_transfer(uint8_t st, int clears)
{
    fg_accesses = 0;
    usb_flags = RB_UIF_TRANSFER;
    R8_USB_INT_ST = st;
    USB_IRQHandler();
    assert(fg_accesses == 1 + clears);  /* 一次读，单独事件只应写一次 */
}
#endif

static void setup(uint8_t bm, uint8_t req, uint16_t val, uint8_t idx, uint8_t len)
{
    uint8_t pkt[8] = {bm, req, val & 255, val >> 8, idx, 0, len, 0};
    memcpy(BUF0, pkt, 8);
#ifdef TEST_HS
    R8_USB2_INT_FG = USBHS_UDIF_TRANSFER;
    R8_USB2_INT_ST = 0;
    R8_U2EP0_RX_CTRL = USBHS_UEP_R_SETUP_IS | USBHS_UEP_R_DONE;
    USB2_DEVICE_IRQHandler();
    assert(!(R8_U2EP0_RX_CTRL & USBHS_UEP_R_DONE));
#else
    fs_transfer(RB_UIS_SETUP_ACT | MASK_UIS_TOKEN, 1);
#endif
    assert(!memcmp(s_ep0.last_setup, pkt, 8));
}

static void out(uint8_t len, int match)
{
#ifdef TEST_HS
    R8_USB2_INT_FG = USBHS_UDIF_TRANSFER;
    R8_USB2_INT_ST = 0;
    R8_U2EP0_RX_CTRL = (R8_U2EP0_RX_CTRL & USBHS_UEP_R_TOG_DATA1) |
        USBHS_UEP_R_DONE | (match ? USBHS_UEP_R_TOG_MATCH : 0);
    R16_U2EP0_RX_LEN = len;
    USB2_DEVICE_IRQHandler();
    assert(!(R8_U2EP0_RX_CTRL & USBHS_UEP_R_DONE));
#else
    R8_USB_RX_LEN = len;
    fs_transfer(UIS_TOKEN_OUT | (match ? RB_UIS_TOG_OK : 0), 1);
#endif
}

static void complete(uint8_t ep)
{
#ifdef TEST_HS
    R8_USB2_INT_FG = USBHS_UDIF_TRANSFER;
    R8_USB2_INT_ST = USBHS_UDIS_EP_DIR | ep;
    if (ep) R8_U2EP1_TX_CTRL |= USBHS_UEP_T_DONE;
    else R8_U2EP0_TX_CTRL |= USBHS_UEP_T_DONE;
    USB2_DEVICE_IRQHandler();
    assert(!((ep ? R8_U2EP1_TX_CTRL : R8_U2EP0_TX_CTRL) & USBHS_UEP_T_DONE));
#else
    fs_transfer(UIS_TOKEN_IN | ep, 1);
#endif
}

static void suspend_bus(bool sleep)
{
#ifdef TEST_HS
    R8_USB2_INT_FG = USBHS_UDIF_SUSPEND;
    R8_USB2_MIS_ST = sleep ? USBHS_UDMS_SUSPEND : 0;
    USB2_DEVICE_IRQHandler();
#else
    usb_flags = RB_UIF_SUSPEND;
    R8_USB_MIS_ST = sleep ? RB_UMS_SUSPEND : 0;
    USB_IRQHandler();
#endif
    assert(PORT(suspended)() == sleep);
}

static void check_release(void)
{
    assert(TX1 == ACK && LEN1 == 8 && BUF1[1] == 0);
    complete(1);
    assert(TX1 == ACK && LEN1 == MT2_GONE_LEN && BUF1[1] == 0);
    complete(1);
}

int main(void)
{
    mt2_app_t app;
    mt2_app_init(&app, NULL, NULL);
    PORT(init)(&app);
    assert(irq_enabled);
#ifdef TEST_HS
    R8_USB2_INT_FG = USBHS_UDIF_BUS_RST;
    USB2_DEVICE_IRQHandler();
#else
    usb_flags = RB_UIF_BUS_RST;
    USB_IRQHandler();
#endif
    setup(0x80, 6, 0x0100, 0, 18);
    assert(LEN0 == 18 && !memcmp(BUF0, mt2_device_desc, 18));
    complete(0);
    out(0, 1);
    setup(0, 5, 11, 0, 0);
    assert(!ADDR);
    complete(0);
    assert(ADDR == 11);
    setup(0, 9, 1, 0, 0);
    complete(0);
    assert(PORT(configured)());

    setup(0xA1, 1, 0x03DB, 0, 76);
    assert(LEN0 == 64 && BUF0[0] == 0xDB);
    complete(0);
    assert(LEN0 == 12 && !memcmp(BUF0, mt2_feature_db_if1 + 63, 12));
    complete(0);
    out(0, 1);

    setup(0x21, 9, 0x0321, 1, 76);
    memset(BUF0, 0x23, 64);
    BUF0[0] = 0x21;
    out(64, 1);
    assert(s_ep0.out_got == 64);
    out(64, 0);
    assert(s_ep0.out_got == 64 && !s_ep0.out_done);
    out(12, 1);
    assert(s_ep0.out_got == 76 && s_ep0.out_done && LEN0 == 0);
    complete(0);
    setup(0x21, 9, 0x0302, 0, 2);
    BUF0[0] = 2; BUF0[1] = 1;
    out(2, 1);
    complete(0);
    assert(PORT(take_app_reset)() && !PORT(take_app_reset)());
    assert(mt2_emu_mt_enabled(&app.emu));

    uint8_t down[8] = {2, 1}, up[8] = {2, 0};
    PORT(lock)();
    PORT(send_report)(down, 8);
    assert(!irq_enabled && TX1 == ACK && BUF1[1] == 1);
    PORT(unlock)();
    assert(irq_enabled);
    setup(2, 3, 0, 0x81, 0);
    complete(0);
    PORT(send_report)(down, 8);
    assert(TX1 == STALL && !s_q_count);
    setup(2, 1, 0, 0x81, 0);
    complete(0);
#ifdef TEST_HS
    assert(!(R8_U2EP1_TX_CTRL & USBHS_UEP_T_TOG_MASK));
#else
    assert(!(R8_UEP1_CTRL & RB_UEP_T_TOG));
#endif
    check_release();
    assert(TX1 == NAK);
    PORT(send_report)(down, 8);
    suspend_bus(true);
    for (int i = 0; i < 20; ++i) PORT(send_report)(down, 8);
    assert(TX1 == NAK && !s_q_count);
    suspend_bus(false);
    check_release();

    for (int i = 0; i < 17; ++i) PORT(send_report)(down, 8);
    PORT(send_report)(up, 8);
    assert(PORT(drop_count)() == 16);
    complete(1);
    check_release();
    assert(TX1 == ACK && BUF1[1] == 0 && LEN1 == 8);
    complete(1);
    assert(TX1 == NAK);
    setup(0, 9, 0, 0, 0);
    complete(0);
    assert(!PORT(configured)() && !mt2_emu_mt_enabled(&app.emu));
#ifdef TEST_HS
    usbhs_dev_port_deinit();
    assert(!irq_enabled && !(R16_PIN_CONFIG & RB_PIN_USB2_EN));
    PORT(init)(&app);
    assert(irq_enabled && (R16_PIN_CONFIG & RB_PIN_USB2_EN));
    puts("USBHS device ISR: PASS");
#else
    uint8_t cmd[8] = {0x80,6,0,1,0,0,18,0};
    memcpy(BUF0, cmd, 8);
    fs_transfer(RB_UIS_SETUP_ACT | UIS_TOKEN_IN | 1, 2);
    assert(LEN0 == 18 && !memcmp(BUF0, mt2_device_desc, 18));
    puts("USBFS device ISR: PASS");
#endif
    return 0;
}
