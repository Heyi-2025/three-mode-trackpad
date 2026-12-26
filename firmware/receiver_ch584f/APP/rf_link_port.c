/* CH584F：无线协议和 Flash 在 USB 临界区外运行，只有新帧进入 HID 状态机。 */
#include "rf_link_port.h"
#include "rf_wch.h"
#include "usbfs_device_port.h"
#include "board_io.h"

static mt2_radio_t link;
static mt2_app_t *app;
static bool ready, asleep;

void rf_link_init(mt2_app_t *target)
{
    app = target;
    board_io_led(1, 0); /* 厂商库初始化若停在错误循环，保留红灯 */
    ready = rf_wch_init(&link, MT2_RX);
}

void rf_link_tick(uint32_t now)
{
    if (!ready) return;
    const uint8_t *frame = rf_wch_service(&link, now, board_io_pair_pressed());
    bool cancel = mt2_radio_take_cancel(&link);
    if (!frame && !cancel && asleep == usbfs_dev_port_suspended()) return;
    usbfs_dev_port_lock();
    bool paused = usbfs_dev_port_suspended();
    if (cancel || (paused && !asleep)) mt2_app_cancel_input(app, now);
    asleep = paused;
    if (frame && !paused && usbfs_dev_port_configured())
        (void)mt2_app_feed_frame(app, frame, now);
    usbfs_dev_port_unlock();
}

void rf_link_led(uint32_t now)
{
    if (!ready || link.store_error) board_io_led(1, 0);
    else board_io_led_tick(now, usbfs_dev_port_configured(), link.linked, link.pairing);
}
