/* 使用真实主板 Host 驱动、纯 C 解析和桥接，仅模拟 WCH 硬件事务。
 * clang -std=c11 -Wall -Wextra -Werror -O2 -Itests/host_stub -Imainboard_ch585m/APP -Icommon \
 *   tests/test_usbfs_host_port.c mainboard_ch585m/APP/usbfs_host_port.c common/mt2_*.c -lm -o /tmp/host_port
 */
#include "CH58x_common.h"
#include "usbfs_host_port.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)
#define NAK (ERR_USB_TRANSFER | USB_PID_NAK)
#define STALL (ERR_USB_TRANSFER | USB_PID_STALL)

root_dev_t ThisUsbDev;
uint16_t R16_PIN_CONFIG;
uint8_t R8_USB_RX_LEN, R8_UH_TX_LEN, R8_USB_INT_FG, R8_UHOST_CTRL, R8_USB_MIS_ST;
uint8_t *pHOST_RX_RAM_Addr, *pHOST_TX_RAM_Addr;
static uint8_t dev[18], cfg[USBFS_HOST_CFG_CAP], setup[8], report[486];
static unsigned cfg_len, ctrl_off, data_tog, int_tog, report_len, report_off;
static unsigned address, tokens, cfg_requests, idle_requests;
static bool stall_int, nak_ctrl, stall_idle;
static uint32_t ms;
static usbfs_host_port_t host;
static mt2_bridge_t bridge;

void USB_HostInit(void) { R8_UHOST_CTRL = 0; R8_USB_INT_FG = 0; }
void SetHostUsbAddr(uint8_t addr) { address = addr; }
void SetUsbSpeed(uint8_t speed) { CHECK(speed == 1); }
uint8_t EnableRootHubPort(void) { R8_UHOST_CTRL |= RB_UH_PORT_EN; return 0; }
void DisableRootHubPort(void) { ThisUsbDev = (root_dev_t){0}; }

uint8_t USBHostTransact(uint8_t ep_pid, uint8_t tog, uint32_t timeout)
{
    CHECK(++tokens == 1 && timeout == 0 && (R8_UHOST_CTRL & RB_UH_PORT_EN));
    R8_USB_RX_LEN = 0;
    if (ep_pid == 0x93) {
        CHECK(address == 2 && tog == int_tog);
        if (stall_int) return STALL;
        if (report_len == report_off) return NAK;
        unsigned n = report_len - report_off;
        if (n > 64) n = 64;
        memcpy(pHOST_RX_RAM_Addr, report + report_off, n);
        R8_USB_RX_LEN = (uint8_t)n;
        report_off += n;
        int_tog ^= RB_UH_R_TOG;
        return ERR_SUCCESS;
    }
    if (nak_ctrl) return NAK;
    if (ep_pid == 0xD0) {
        CHECK(R8_UH_TX_LEN == 8 && tog == 0);
        memcpy(setup, pHOST_TX_RAM_Addr, 8);
        ctrl_off = 0;
        data_tog = RB_UH_R_TOG;
        if (setup[1] == 6) {
            CHECK(setup[0] == 0x80 && (setup[3] == 1 || setup[3] == 2));
            CHECK(address == (setup[3] == 2 ? 2u : 0u));
            if (setup[3] == 2) cfg_requests++;
        } else if (setup[1] == 5) {
            CHECK(address == 0 && setup[2] == 2);
        } else if (setup[1] == 9) {
            CHECK(address == 2 && setup[2] == cfg[5]);
            int_tog = 0;
        } else {
            CHECK(setup[1] == 10 && setup[0] == 0x21 && setup[4] == 2 && setup[3] == 25);
            idle_requests++;
        }
        return ERR_SUCCESS;
    }
    if (ep_pid == 0x10) {
        CHECK(setup[1] == 6 && R8_UH_TX_LEN == 0 && tog == RB_UH_T_TOG);
        return ERR_SUCCESS;
    }
    CHECK(ep_pid == 0x90);
    if (setup[1] != 6) {
        CHECK(tog == RB_UH_R_TOG);
        return setup[1] == 10 && stall_idle ? STALL : ERR_SUCCESS;
    }
    CHECK(tog == data_tog);
    data_tog ^= RB_UH_R_TOG;
    unsigned len = setup[6] | (unsigned)setup[7] << 8;
    const uint8_t *p = setup[3] == 1 ? dev : cfg;
    unsigned size = setup[3] == 1 ? sizeof(dev) : cfg_len;
    if (len > size) len = size;
    CHECK(ctrl_off <= len);
    unsigned n = len - ctrl_off;
    if (n > dev[7]) n = dev[7];
    CHECK(n <= 64);
    memcpy(pHOST_RX_RAM_Addr, p + ctrl_off, n);
    ctrl_off += n;
    R8_USB_RX_LEN = n;
    return ERR_SUCCESS;
}

static void fixture(uint16_t pid)
{
    memset(dev, 0, sizeof(dev));
    dev[0] = 18; dev[1] = 1; dev[7] = 64; dev[8] = 0xAC; dev[9] = 5;
    dev[10] = (uint8_t)pid; dev[11] = (uint8_t)(pid >> 8); dev[17] = 1;
    /* 300 B 配置故意跨越 128 和 255。第一个 IN 是键盘，最后一个才是触控。 */
    const uint8_t config[] = {9,2,44,1,2,3,0,128,50, 9,4,1,0,1,3,1,1,0, 7,5,0x82,3,8,0,1};
    const uint8_t mouse[] = {9,4,2,0,1,3,1,2,0, 7,5,0x83,3,64,0,1};
    memset(cfg, 0, sizeof(cfg));
    memcpy(cfg, config, sizeof(config));
    cfg[25] = 200; cfg[26] = 0x24;
    cfg[225] = 59; cfg[226] = 0x24;
    memcpy(cfg + 284, mouse, sizeof(mouse));
    cfg_len = 300;
    cfg_requests = idle_requests = report_len = report_off = address = int_tog = 0;
    stall_idle = nak_ctrl = stall_int = false;
    R16_PIN_CONFIG = RB_PIN_USB2_EN | RB_UDP_PU_EN;
    R8_USB_MIS_ST = RB_UMS_DEV_ATTACH;
    mt2_bridge_init(&bridge);
    usbfs_host_port_init(&host, &bridge);
    CHECK(R16_PIN_CONFIG == (RB_PIN_USB2_EN | RB_PIN_USB_EN));
    CHECK(!usbfs_host_port_ready(&host) && !bridge.connected);
}

static void step(void)
{
    tokens = 0;
    usbfs_host_port_task(&host, ms++);
}

static void steps(unsigned n) { while (n--) step(); }

static void await_ready(void)
{
    for (unsigned i = 0; i < 4000 && !usbfs_host_port_ready(&host); ++i) step();
    CHECK(usbfs_host_port_ready(&host));
    CHECK(host.rx.kind == MT2_KIND_TYPE3 && !host.rx.auto_kind);
    CHECK(host.int_in_ep == 0x83 && host.int_in_iface == 2 && host.interval_ms == 1);
    CHECK(host.ep_tog == 0 && int_tog == 0);
}

static void touch(unsigned fingers)
{
    memset(report, 0, sizeof(report));
    for (unsigned i = 0; i < fingers; ++i) report[38 + 28*i + 16] = 100;
    report_len = 38 + fingers * 28;
    report_off = 0;
    steps((report_len + 63) / 64);
    CHECK(bridge.connected && bridge.latest.fingers == fingers);
    CHECK(host.rx.last_len == (int)report_len);
}

static void test_stream(void)
{
    fixture(0x0291);
    ms = UINT32_MAX - 90; /* 消抖和枚举跨越时钟回绕 */
    steps(201);
    CHECK(host.state == USBFS_HOST_RESET);
    R8_USB_MIS_ST = 0; /* SE0 */
    steps(15);
    R8_USB_MIS_ST = RB_UMS_DEV_ATTACH;
    await_ready();
    CHECK(host.enum_ok == 1 && cfg_requests == 2 && idle_requests == 1);
    steps(10); /* NAK 不翻转 */
    CHECK(host.pkt_nak == 10);
    touch(1); touch(1); touch(1); touch(2); touch(0); touch(3); touch(5); touch(16);
    CHECK(host.rx.reports == 8 && host.parse_errs == 0);
    touch(0);
    steps(1000);
    CHECK(host.enum_ok == 1 && host.stale_releases == 0);
    touch(1);
    steps(499);
    CHECK(bridge.connected);
    step();
    CHECK(!bridge.connected && host.stale_releases == 1 && host.disconnects == 1);
    await_ready();
    touch(2);
    R8_USB_MIS_ST = 0; /* 不依赖 DETECT */
    step();
    CHECK(host.state == USBFS_HOST_WAIT && !bridge.connected);
    R8_USB_MIS_ST = RB_UMS_DEV_ATTACH;
    await_ready();
    touch(1);
    stall_int = true;
    step();
    CHECK(host.state == USBFS_HOST_RETRY && !bridge.connected);
    stall_int = false;
    await_ready();
    touch(0);
    CHECK(host.enum_ok == 4 && host.host_errs == 1);
}

static void test_enumeration(void)
{
    fixture(0x0290);
    dev[7] = 8;
    stall_idle = true;
    await_ready();
    CHECK(host.idle_stalls == 1);
    touch(1);
    fixture(0x0292);
    nak_ctrl = true;
    steps(850);
    CHECK(host.enum_fail == 1 && !usbfs_host_port_ready(&host));
    nak_ctrl = false;
    await_ready();
    touch(1);
    const uint16_t rejected[] = {0x0265, 0x0272, 0x0273, 0x0274, 0x0293};
    for (unsigned i = 0; i < sizeof(rejected)/sizeof(*rejected); ++i) {
        fixture(rejected[i]);
        steps(500);
        CHECK(host.enum_fail == 1 && cfg_requests == 0 && !bridge.connected);
    }
    fixture(0x0291);
    dev[8] = 0;
    steps(500);
    CHECK(host.enum_fail == 1 && cfg_requests == 0);
    fixture(0x0291);
    cfg[2] = 1; cfg[3] = 2; /* 513，禁止二次请求 */
    steps(500);
    CHECK(host.enum_fail == 1 && cfg_requests == 1);
    fixture(0x0291);
    cfg_len = 299; /* 声明 300，实际短包 */
    steps(500);
    CHECK(host.enum_fail == 1 && cfg_requests == 2 && idle_requests == 0);
    fixture(0x0291);
    cfg[225] = 0;
    steps(500);
    CHECK(host.enum_fail == 1 && idle_requests == 0);
    fixture(0x0291);
    cfg[291] = 1; /* 只有键盘 */
    steps(500);
    CHECK(host.enum_fail == 1 && idle_requests == 0);
}

int main(void)
{
    test_stream();
    test_enumeration();
    puts("usbfs_host_port: enumeration, DATA0, TYPE3, timeout, detach and recovery passed");
    return 0;
}
