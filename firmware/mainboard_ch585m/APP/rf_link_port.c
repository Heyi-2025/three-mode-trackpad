/* CH585M：SW2 长按发起配对，发送完整触摸快照。 */
#include "rf_link_port.h"
#include "rf_wch.h"
#include "board_io.h"

static mt2_radio_t link;
static bool ready;

void rf_link_init(void)
{
    board_io_led(1, 0); /* 厂商库初始化若停在错误循环，保留红灯 */
    ready = rf_wch_init(&link, MT2_TX);
}

void rf_link_tick(uint32_t now)
{
    if (ready) (void)rf_wch_service(&link, now, board_io_wake_pressed());
}

void rf_link_send_frame(uint32_t now, const uint8_t *frame)
{
    if (ready) rf_wch_send_frame(&link, now, frame);
}

void rf_link_led(uint32_t now, bool host_ready)
{
    uint8_t fast = (now / 100) & 1u, slow = (now / 500) & 1u;
    if (!ready || link.store_error) board_io_led(1, 0);
    else if (link.pairing) board_io_led(fast, fast);
    else if (!link.linked) board_io_led(slow, 0);
    else board_io_led(!host_ready, 1);
}
