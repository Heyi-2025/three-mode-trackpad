/* EVT 02 主板。两种构建共用 USBFS Host 与 10ms 快照，输出互斥。
 * 无线版不打开 USBHS 设备端，避免接电脑供电时出现第二个同身份触控板。 */
#include "mt2_bridge.h"
#include "board_io.h"
#include "usbhs_device_port.h"
#include "usbfs_host_port.h"
#include "rf_link_port.h"
#include "board_app.h"

static mt2_bridge_t bridge;
static usbfs_host_port_t host;
static uint32_t next_frame;
#ifdef MT2_USB_ONLY
static mt2_app_t app;
static bool asleep;
static void emit(void *ctx, const uint8_t *wire, int len)
{
    (void)ctx;
    usbhs_dev_port_send_report(wire, len);
}
#endif

void board_app_init(void)
{
    board_io_init();
    board_io_power_up();
    mt2_bridge_init(&bridge);
#ifdef MT2_USB_ONLY
    mt2_app_init(&app, emit, NULL);
    usbhs_dev_port_init(&app);
#else
    rf_link_init();
#endif
    usbfs_host_port_init(&host, &bridge);
    next_frame = board_io_now_ms();
}

void board_app_task(void)
{
    uint32_t now = board_io_now_ms();
#ifdef MT2_USB_ONLY
    bool had_input = bridge.connected;
#else
    rf_link_tick(now);
#endif
    usbfs_host_port_task(&host, now);
    now = board_io_now_ms();
    bool due = (int32_t)(now - next_frame) >= 0;
    if (due) next_frame = now + 10;
#ifdef MT2_USB_ONLY
    /* 总线复位由端口 ISR 处理，不能再次清掉刚刚收到的 F02。 */
    usbhs_dev_port_lock();
    bool paused = usbhs_dev_port_suspended();
    if ((had_input && !bridge.connected) || (paused && !asleep))
        mt2_app_cancel_input(&app, now);
    asleep = paused;
    if (due) {
        bool active = usbhs_dev_port_configured() && !paused;
        (void)mt2_bridge_tick(&bridge, active && bridge.connected ? &app : NULL, now, NULL);
        if (active) (void)mt2_app_tick(&app, now);
    }
    usbhs_dev_port_unlock();
    if (due) board_io_led(usbfs_host_port_ready(&host),
                          usbhs_dev_port_configured() || ((now / 100) & 1));
#else
    if (due) {
        uint8_t frame[MT2_FRAME_LEN];
        (void)mt2_bridge_tick(&bridge, NULL, now, frame);
        /* 空闲零指帧是正常抬手，掉线另发 NO_INPUT，即使裸板也能测试配对。 */
        rf_link_send_frame(now, bridge.connected ? frame : NULL);
        rf_link_led(now, usbfs_host_port_ready(&host));
    }
#endif
}
