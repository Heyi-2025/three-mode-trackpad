/* CH584F 接收器。收到 2.4G 快照后按本地时钟驱动同一套手势与 USB 报告。 */
#include "board_io.h"
#include "usbfs_device_port.h"
#include "rf_link_port.h"

static mt2_app_t app;

static void emit(void *ctx, const uint8_t *wire, int len)
{
    (void)ctx;
    usbfs_dev_port_send_report(wire, len);
}

int main(void)
{
    board_io_init();
    mt2_app_init(&app, emit, 0);
    rf_link_init(&app);
    usbfs_dev_port_init(&app);
    uint32_t next_frame = board_io_now_ms();
    while (1) {
        uint32_t now = board_io_now_ms();
        rf_link_tick(now);
        if ((int32_t)(now - next_frame) >= 0) {
            next_frame = now + 10;
            usbfs_dev_port_lock();
            if (usbfs_dev_port_configured() && !usbfs_dev_port_suspended())
                (void)mt2_app_tick(&app, now);
            usbfs_dev_port_unlock();
            rf_link_led(now);
        }
    }
}
