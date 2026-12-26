/*
 * EVT 02 主板 USBFS Host。仿照 WCH HostEnum 的寄存器时序，拆分复位、
 * 地址生效及 EP0 事务，让主循环在每次事务间继续处理无线和 USBHS。
 */
#include "CH58x_common.h"
#include "usbfs_host_port.h"
#include <string.h>

static uint8_t s_rx_buf[64] __attribute__((aligned(4)));
static uint8_t s_tx_buf[64] __attribute__((aligned(4)));

#define HOST_ADDR             2u
#define HOST_DEBOUNCE_MS    200u
#define HOST_CTRL_TIMEOUT   500u
#define HOST_NAK            (ERR_USB_TRANSFER | USB_PID_NAK)
#define HOST_STALL          (ERR_USB_TRANSFER | USB_PID_STALL)
#define HOST_BAD_LIMIT        3u

enum { DEV_PREFIX, DEV_FULL, SET_ADDR, CFG_HEADER, CFG_FULL, SET_CFG, HID_IDLE };
enum { CTRL_SETUP, CTRL_IN, CTRL_STATUS };

static uint16_t read_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static bool due(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static void stop_stream(usbfs_host_port_t *h)
{
    if (h->state == USBFS_HOST_READY) h->disconnects++;
    R8_UHOST_CTRL &= ~(RB_UH_PORT_EN | RB_UH_BUS_RESET);
    DisableRootHubPort();
    h->dev_addr = h->int_in_ep = h->ep_cand_n = 0;
    h->input_active = false;
    mt2_host_rx_reset_stream(&h->rx);
    mt2_bridge_disconnect(h->bridge);
}

static void retry(usbfs_host_port_t *h, uint32_t now)
{
    if (h->state != USBFS_HOST_READY) h->enum_fail++;
    stop_stream(h);
    /* 仍接在线上也能恢复；反复失败时上限 2s，防止无休止紧密复位。 */
    h->state = USBFS_HOST_RETRY;
    h->due_ms = now + (250u << h->retry_level);
    if (h->retry_level < 3) h->retry_level++;
}

/* 仅选择当前备用设置 0 的 HID Mouse，避开同一块板上的键盘和其它 HID。
 * 优先阶段一实测的 if2/0x83；TYPE3 报告的端点要求 64B 全速中断 IN。 */
static bool select_endpoint(usbfs_host_port_t *h)
{
    const uint8_t *d = h->descriptor;
    uint16_t total = h->ctrl_got;
    if (total < 9 || d[0] != 9 || d[1] != 2 || read_le16(d + 2) != total ||
        d[5] != h->config_value) return false;

    uint8_t iface = 0;
    bool mouse = false;
    for (uint16_t pos = 9; pos < total; ) {
        const uint8_t *p = d + pos;
        if (total - pos < 2 || p[0] < 2 || p[0] > total - pos) return false;
        if (p[1] == 4) {
            if (p[0] < 9) return false;
            iface = p[2];
            mouse = p[3] == 0 && p[5] == 3 && p[7] == 2;
        } else if (p[1] == 5) {
            if (p[0] < 7) return false;
            uint8_t ep = p[2];
            uint16_t mps = read_le16(p + 4);
            if (mouse && (ep & 0xF0u) == 0x80 && (ep & USB_ENDP_ADDR_MASK) &&
                (p[3] & 3u) == 3 && mps == sizeof(s_rx_buf) && p[6] != 0) {
                if (h->ep_cand_n < USBFS_HOST_MAX_CAND) {
                    uint8_t k = h->ep_cand_n++;
                    h->ep_cand_ep[k] = ep;
                    h->ep_cand_if[k] = iface;
                    h->ep_cand_mps[k] = mps;
                }
                if (!h->int_in_ep || (iface == 2 && ep == 0x83)) {
                    h->int_in_ep = ep;
                    h->int_in_iface = iface;
                    h->int_in_mps = mps;
                    h->interval_ms = p[6];
                }
            }
        }
        pos += p[0];
    }
    return h->int_in_ep != 0;
}

/* 本机只需控制读和无数据控制写。len 来自定长请求或已验证的配置总长。 */
static void start_control(usbfs_host_port_t *h, uint32_t now, uint8_t req,
                          uint8_t request, uint16_t value, uint16_t len)
{
    uint8_t *s = s_tx_buf;
    s[0] = req == HID_IDLE ? 0x21 : (len ? 0x80 : 0);
    s[1] = request;
    s[2] = (uint8_t)value;
    s[3] = (uint8_t)(value >> 8);
    s[4] = req == HID_IDLE ? h->int_in_iface : 0;
    s[5] = 0;
    s[6] = (uint8_t)len;
    s[7] = (uint8_t)(len >> 8);
    h->ctrl_req = req;
    h->ctrl_len = len;
    h->ctrl_got = 0;
    h->ctrl_stage = CTRL_SETUP;
    h->ctrl_tog = RB_UH_R_TOG;
    h->ctrl_deadline_ms = now + HOST_CTRL_TIMEOUT;
    h->due_ms = now;
    h->state = USBFS_HOST_CONTROL;
}

static void ready(usbfs_host_port_t *h, uint32_t now)
{
    h->ep_tog = 0;             /* 配置完成后第一个中断 IN 必须期望 DATA0 */
    h->rx.mps = h->int_in_mps;
    /* 486 是最大长度。0291 的首份单指报告常为 64 + 2。 */
    mt2_host_rx_set_kind(&h->rx, mt2_kind_from_pid(h->pid));
    ThisUsbDev.DeviceStatus = ROOT_DEV_SUCCESS;
    h->consecutive_bad = 0;
    h->state = USBFS_HOST_READY;
    h->due_ms = now;
    h->enum_ok++;
}

static void control_done(usbfs_host_port_t *h, uint32_t now)
{
    const uint8_t *d = h->descriptor;
    if (h->ctrl_got != h->ctrl_len) {
        retry(h, now);
        return;
    }
    switch (h->ctrl_req) {
    case DEV_PREFIX:
        if (d[0] != 18 || d[1] != 1 ||
            (d[7] != 8 && d[7] != 16 && d[7] != 32 && d[7] != 64)) break;
        h->ep0_mps = d[7];
        start_control(h, now, DEV_FULL, 6, 0x0100, 18);
        return;
    case DEV_FULL:
        if (d[0] != 18 || d[1] != 1 || d[7] != h->ep0_mps || !d[17]) break;
        h->vid = read_le16(d + 8);
        h->pid = read_le16(d + 10);
        if (h->vid != 0x05AC || mt2_kind_from_pid(h->pid) != MT2_KIND_TYPE3) break;
        start_control(h, now, SET_ADDR, 5, HOST_ADDR, 0);
        return;
    case SET_ADDR:
        h->dev_addr = HOST_ADDR;
        SetHostUsbAddr(h->dev_addr);
        ThisUsbDev.DeviceAddress = h->dev_addr;
        h->state = USBFS_HOST_ADDRESS_WAIT;
        h->due_ms = now + 10;
        return;
    case CFG_HEADER: {
        uint16_t total = read_le16(d + 2);
        if (d[0] != 9 || d[1] != 2 || !d[5] ||
            total < 9 || total > sizeof(h->descriptor)) break;
        h->config_value = d[5];
        start_control(h, now, CFG_FULL, 6, 0x0200, total);
        return;
    }
    case CFG_FULL:
        if (!select_endpoint(h)) break;
        start_control(h, now, SET_CFG, 9, h->config_value, 0);
        return;
    case SET_CFG:
        /* HID SET_IDLE 每 25×4ms 请求更新，即使静止也希望收到保活。
         * TYPE3 不需要 Wellspring 模式切换，USB 复位默认 Report 协议。 */
        start_control(h, now, HID_IDLE, 0x0A, 25u << 8, 0);
        return;
    case HID_IDLE:
        ready(h, now);
        return;
    }
    retry(h, now);
}

static void control_step(usbfs_host_port_t *h, uint32_t now)
{
    if (due(now, h->ctrl_deadline_ms)) {
        retry(h, now);
        return;
    }
    uint8_t status;
    if (h->ctrl_stage == CTRL_SETUP) {
        R8_UH_TX_LEN = 8;
        status = USBHostTransact(USB_PID_SETUP << 4, 0, 0);
    } else if (h->ctrl_stage == CTRL_IN) {
        status = USBHostTransact(USB_PID_IN << 4, h->ctrl_tog, 0);
    } else if (h->ctrl_len) {
        R8_UH_TX_LEN = 0;
        status = USBHostTransact(USB_PID_OUT << 4, RB_UH_T_TOG, 0);
    } else {
        status = USBHostTransact(USB_PID_IN << 4, RB_UH_R_TOG, 0);
    }
    if (status == HOST_NAK) {
        h->due_ms = now + 1;
    } else if (status == HOST_STALL && h->ctrl_req == HID_IDLE) {
        h->idle_stalls++;
        ready(h, now);
    } else if (status != ERR_SUCCESS) {
        retry(h, now);
    } else if (h->ctrl_stage == CTRL_SETUP) {
        h->ctrl_stage = h->ctrl_len ? CTRL_IN : CTRL_STATUS;
    } else if (h->ctrl_stage == CTRL_IN) {
        uint8_t n = R8_USB_RX_LEN;
        if (n > h->ep0_mps || n > h->ctrl_len - h->ctrl_got ||
            (size_t)h->ctrl_got + n > sizeof(h->descriptor)) {
            retry(h, now);
            return;
        }
        memcpy(h->descriptor + h->ctrl_got, s_rx_buf, n);
        h->ctrl_got += n;
        h->ctrl_tog ^= RB_UH_R_TOG;
        if (n < h->ep0_mps || h->ctrl_got == h->ctrl_len) h->ctrl_stage = CTRL_STATUS;
    } else if (!h->ctrl_len && R8_USB_RX_LEN != 0) {
        retry(h, now);
    } else {
        control_done(h, now);
    }
}

static void poll_report(usbfs_host_port_t *h, uint32_t now)
{
    /* TYPE3 的 38+28N 绝非 64 的整数倍。未完成的分片不能粘到下次触摸。 */
    if (h->rx.len && now - h->rx.last_rx_ms >= 4u * h->interval_ms + 4u) {
        mt2_host_rx_reset_stream(&h->rx);
        h->parse_errs++;
    }
    h->due_ms = now + h->interval_ms;
    uint8_t s = USBHostTransact((USB_PID_IN << 4) | (h->int_in_ep & USB_ENDP_ADDR_MASK),
                                h->ep_tog, 0);
    if (s == HOST_NAK) {
        h->pkt_nak++;
    } else if (s != ERR_SUCCESS || R8_USB_RX_LEN > h->int_in_mps) {
        h->host_errs++;
        retry(h, now);
        return;
    } else {
        h->ep_tog ^= RB_UH_R_TOG;
        h->pkt_ok++;
        mt2_touch_state_t touch;
        int r = mt2_host_rx_packet(&h->rx, s_rx_buf, R8_USB_RX_LEN, now, &touch);
        if (r == 1) {
            h->consecutive_bad = h->retry_level = 0;
            mt2_bridge_update(h->bridge, &touch);
            h->t_last_rx_ms = now;
            h->input_active = touch.present || touch.button;
        } else if (r < 0) {
            h->parse_errs++;
            if (++h->consecutive_bad >= HOST_BAD_LIMIT) {
                retry(h, now);
                return;
            }
        }
    }
    /* 不能用每 10ms 重发的桥接帧代替真实报告时间。空闲 NAK 不触发重置。 */
    if (h->input_active && now - h->t_last_rx_ms >= MT2_LINK_TIMEOUT_MS) {
        h->stale_releases++;
        retry(h, now);
    }
}

void usbfs_host_port_init(usbfs_host_port_t *h, mt2_bridge_t *bridge)
{
    if (!h) return;
    memset(h, 0, sizeof(*h));
    h->bridge = bridge;
    mt2_host_rx_init(&h->rx, MT2_KIND_NONE, 64);
    pHOST_RX_RAM_Addr = s_rx_buf;
    pHOST_TX_RAM_Addr = s_tx_buf;
    /* 保留 PB12/13 的 USBHS 使能，主机禁止强拉 D+。 */
    R16_PIN_CONFIG = (R16_PIN_CONFIG | RB_PIN_USB_EN) & ~RB_UDP_PU_EN;
    USB_HostInit();
}

void usbfs_host_port_task(usbfs_host_port_t *h, uint32_t now)
{
    if (!h) return;
    if (R8_USB_INT_FG & RB_UIF_DETECT) R8_USB_INT_FG = RB_UIF_DETECT;
    /* 总线复位的 SE0 期间不能用 ATTACH 判定掉线。 */
    if (h->state == USBFS_HOST_RESET) {
        if (due(now, h->due_ms)) {
            R8_UHOST_CTRL &= ~RB_UH_BUS_RESET;
            h->state = USBFS_HOST_RECOVER;
            h->due_ms = now + 2;
        }
        return;
    }
    if (h->state == USBFS_HOST_RECOVER && !due(now, h->due_ms)) return;
    /* 上电时设备可能早已连上；SDK 也可能在事务中清掉 DETECT 边沿。 */
    if (!(R8_USB_MIS_ST & RB_UMS_DEV_ATTACH)) {
        if (h->state != USBFS_HOST_WAIT) {
            stop_stream(h);
            h->state = USBFS_HOST_WAIT;
            h->retry_level = 0;
        }
        return;
    }
    if (h->state == USBFS_HOST_WAIT) {
        h->t_connect_ms = now;
        h->due_ms = now + HOST_DEBOUNCE_MS;
        h->state = USBFS_HOST_DEBOUNCE;
        return;
    }
    if (h->state >= USBFS_HOST_STABLE && h->state <= USBFS_HOST_READY &&
        !(R8_UHOST_CTRL & RB_UH_PORT_EN)) {
        retry(h, now);
        return;
    }
    if (!due(now, h->due_ms)) return;
    switch (h->state) {
    case USBFS_HOST_DEBOUNCE:
    case USBFS_HOST_RETRY:
        SetHostUsbAddr(0);
        SetUsbSpeed(1);
        R8_UHOST_CTRL = RB_UH_BUS_RESET;
        h->state = USBFS_HOST_RESET;
        h->due_ms = now + 15;
        break;
    case USBFS_HOST_RECOVER:
        if ((R8_USB_MIS_ST & RB_UMS_DM_LEVEL) || EnableRootHubPort() != ERR_SUCCESS) {
            retry(h, now);
            break;
        }
        h->state = USBFS_HOST_STABLE;
        h->due_ms = now + 100;
        break;
    case USBFS_HOST_STABLE:
        h->ep0_mps = 8;
        start_control(h, now, DEV_PREFIX, 6, 0x0100, 8);
        break;
    case USBFS_HOST_ADDRESS_WAIT:
        start_control(h, now, CFG_HEADER, 6, 0x0200, 9);
        break;
    case USBFS_HOST_CONTROL:
        control_step(h, now);
        break;
    case USBFS_HOST_READY:
        poll_report(h, now);
        break;
    default:
        break;
    }
}

bool usbfs_host_port_ready(const usbfs_host_port_t *h)
{
    return h && h->state == USBFS_HOST_READY;
}
