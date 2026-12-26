/*
 * 阶段二 · USB 设备 EP0 请求处理核心（纯 C）。实现见头文件说明。
 * 请求语义对照阶段一验收固件（TinyUSB 自动处理的标准请求 + HID 类回调 + mt2_app Feature 态）。
 */
#include "mt2_usb_ep0.h"

#include <string.h>

#define R_STALL (-1)
#define R_RX    (-2)

/* ---------------- 小工具 ---------------- */

static int ep_index(uint8_t ep)
{
    return (ep & 0x0F) | ((ep & 0x80) ? 0x10 : 0x00);
}

static bool ep_known(uint8_t ep)
{
    switch (ep) {
    case 0x00: case 0x80:   /* EP0 */
    case 0x81:              /* if0 IN 触摸/鼠标 */
    case 0x02:              /* if1 OUT Actuator */
    case 0x82:              /* if1 IN */
        return true;
    default:
        return false;
    }
}

static int build_str(uint8_t *buf, const char *s)
{
    return mt2_hid_string_desc(s, buf, MT2_EP0_BUF_MAX);
}

static int build_string_desc(mt2_usb_ep0_t *e, uint8_t idx)
{
    switch (idx) {
    case 0:   /* LANGID 0x0409 */
        e->buf[0] = 0x04; e->buf[1] = 0x03; e->buf[2] = 0x09; e->buf[3] = 0x04;
        return 4;
    case 1: return build_str(e->buf, mt2_str_manufacturer);
    case 2: return build_str(e->buf, mt2_str_product);
    case 3: return build_str(e->buf, mt2_str_serial);
    case 4: return build_str(e->buf, mt2_str_product);    /* if0 iInterface 备用 */
    case 5: return build_str(e->buf, mt2_str_actuator);   /* if1 iInterface 备用 */
    default: return R_STALL;
    }
}

/* ---------------- 标准请求 ---------------- */

static int std_get_descriptor(mt2_usb_ep0_t *e, uint8_t dtype, uint8_t idx, uint16_t wIdx)
{
    switch (dtype) {
    case 0x01:   /* DEVICE */
        if (idx != 0) return R_STALL;
        memcpy(e->buf, mt2_device_desc, sizeof(mt2_device_desc));
        return (int)sizeof(mt2_device_desc);
    case 0x02:   /* CONFIGURATION */
        if (idx != 0) return R_STALL;
        memcpy(e->buf, mt2_config_desc, MT2_CONFIG_DESC_LEN);
        return MT2_CONFIG_DESC_LEN;
    case 0x03:   /* STRING */
        return build_string_desc(e, idx);
    case 0x06:   /* DEVICE_QUALIFIER */
    case 0x07:   /* OTHER_SPEED_CONFIGURATION */
        /* 接收器只有 FS；主板也只以 FS 枚举，均无另一速度的配置。 */
        return R_STALL;
    case 0x21: { /* HID descriptor（配置描述符里的 9B 块） */
        int off;
        if ((wIdx & 0xFF) == 0) off = 18;
        else if ((wIdx & 0xFF) == 1) off = 43;
        else return R_STALL;
        memcpy(e->buf, mt2_config_desc + off, 9);
        return 9;
    }
    case 0x22: { /* REPORT descriptor：if0=110B / if1=36B */
        uint8_t iface = (uint8_t)(wIdx & 0xFF);
        if (iface == 0) {
            memcpy(e->buf, mt2_report_desc_if0, MT2_REPORT_DESC_LEN);
            return MT2_REPORT_DESC_LEN;
        }
        if (iface == 1) {
            memcpy(e->buf, mt2_report_desc_if1, MT2_ACTUATOR_REPORT_DESC_LEN);
            return MT2_ACTUATOR_REPORT_DESC_LEN;
        }
        return R_STALL;
    }
    default:
        return R_STALL;
    }
}

static int handle_std(mt2_usb_ep0_t *e, uint8_t bmType, uint8_t bReq,
                      uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint32_t now_ms)
{
    (void)now_ms;

    uint8_t recip = (uint8_t)(bmType & 0x1F);
    bool in = (bmType & 0x80) != 0;

    switch (bReq) {
    case 0x00: { /* GET_STATUS */
        if (!in) return R_STALL;
        if (recip == 0) {               /* device: 总线供电、无远程唤醒 */
            e->buf[0] = 0x00; e->buf[1] = 0x00;
            return 2;
        }
        if (recip == 1) {               /* interface */
            if ((wIdx & 0xFF) > 1) return R_STALL;
            e->buf[0] = 0x00; e->buf[1] = 0x00;
            return 2;
        }
        if (recip == 2) {               /* endpoint */
            uint8_t ep = (uint8_t)(wIdx & 0xFF);
            if (!ep_known(ep)) return R_STALL;
            e->buf[0] = ((e->ep_halt >> ep_index(ep)) & 1u) ? 0x01 : 0x00;
            e->buf[1] = 0x00;
            return 2;
        }
        return R_STALL;
    }
    case 0x01:   /* CLEAR_FEATURE */
    case 0x03: { /* SET_FEATURE */
        if (in || wLen || wVal || wIdx > 0xff) return R_STALL;
        /* bmAttributes=0x80，未声明 REMOTE_WAKEUP。仅处理端点 HALT。 */
        if (recip == 2) {
            bool set = bReq == 0x03;
            uint8_t ep = (uint8_t)(wIdx & 0xFF);
            if (!ep_known(ep) || ep == 0x00 || ep == 0x80) return R_STALL;
            uint32_t bit = 1u << ep_index(ep);
            if (set) e->ep_halt |= bit; else e->ep_halt &= ~bit;
            /* 即使原来没有 HALT，CLEAR_FEATURE 也得恢复 DATA0。 */
            e->ep_sync = ep == 0x81 ? MT2_EP_SYNC_81 :
                         ep == 0x02 ? MT2_EP_SYNC_02 : MT2_EP_SYNC_82;
            return 0;
        }
        return R_STALL;
    }
    case 0x05:   /* SET_ADDRESS */
        if (in || recip || wIdx || wLen) return R_STALL;
        if ((wVal & 0xFF80) != 0) return R_STALL;
        e->addr = (uint8_t)(wVal & 0x7F);
        e->addr_pending = 1;
        return 0;
    case 0x06:   /* GET_DESCRIPTOR */
        if (!in) return R_STALL;
        return std_get_descriptor(e, (uint8_t)(wVal >> 8), (uint8_t)(wVal & 0xFF), wIdx);
    case 0x07:   /* SET_DESCRIPTOR */
        return R_STALL;
    case 0x08:   /* GET_CONFIGURATION */
        if (!in) return R_STALL;
        e->buf[0] = e->config;
        return 1;
    case 0x09: { /* SET_CONFIGURATION */
        if (in || recip || wVal > 1 || wIdx || wLen) return R_STALL;
        e->config = (uint8_t)wVal;
        e->configured = e->config;
        e->ep_halt = 0;
        e->ep_sync = MT2_EP_SYNC_81 | MT2_EP_SYNC_02 | MT2_EP_SYNC_82;
        e->protocol[0] = e->protocol[1] = 1;
        e->idle[0] = e->idle[1] = 0;
        if (e->app) mt2_app_reset(e->app);
        return 0;
    }
    case 0x0A:   /* GET_INTERFACE */
        if (!in) return R_STALL;
        if ((wIdx & 0xFF) > 1) return R_STALL;
        e->buf[0] = 0x00;
        return 1;
    case 0x0B:   /* SET_INTERFACE */
        if (in || recip != 1 || wIdx > 1 || wVal || wLen) return R_STALL;
        if (wIdx == 0) {
            e->ep_halt &= ~(1u << ep_index(0x81));
            e->ep_sync = MT2_EP_SYNC_81;
        } else {
            e->ep_halt &= ~((1u << ep_index(0x02)) | (1u << ep_index(0x82)));
            e->ep_sync = MT2_EP_SYNC_02 | MT2_EP_SYNC_82;
        }
        return 0;
    default:
        return R_STALL;
    }
}

/* ---------------- HID 类请求（接口 0 / 1） ---------------- */

static int handle_class(mt2_usb_ep0_t *e, uint8_t bmType, uint8_t bReq,
                        uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint32_t now_ms)
{
    bool in = (bmType & 0x80) != 0;
    uint8_t recip = (uint8_t)(bmType & 0x1F);
    uint8_t iface = (uint8_t)(wIdx & 0xFF);
    if (recip != 1 || wIdx > 1) return R_STALL;
    if (in) e->class_gets++; else e->class_sets++;

    switch (bReq) {
    case 0x01: { /* HID GET_REPORT */
        if (!in) return R_STALL;
        uint8_t rtype = (uint8_t)(wVal >> 8);
        uint8_t rid = (uint8_t)(wVal & 0xFF);
        if (rtype != 0x03) return R_STALL;   /* 只支持 Feature 报告（Apple 私有握手） */
        if (wLen == 0) return 0;              /* 长度为 0：空状态 */
        int prefix = rid && wLen > 1 ? 1 : 0;  /* 与 TinyUSB hid_device.c 一致 */
        if ((int)wLen < prefix) return R_STALL;
        int req = (int)wLen - prefix;
        if (req > MT2_EP0_BUF_MAX - prefix) req = MT2_EP0_BUF_MAX - prefix;
        if (prefix) e->buf[0] = rid;
        int n = mt2_app_feature_get(e->app, iface, rid, e->buf + prefix, req, now_ms);
        if (n < 0) return R_STALL;
        if (n > req) n = req;
        return n + prefix;
    }
    case 0x09: { /* HID SET_REPORT */
        if (in) return R_STALL;
        uint8_t rtype = (uint8_t)(wVal >> 8);
        uint8_t rid = (uint8_t)(wVal & 0xFF);
        if (wLen == 0) {
            /* 无数据：空负载直接交给应用（如 SET F02 长度 0 = 关闭 MT） */
            if (rtype == 0x03) mt2_app_feature_set(e->app, iface, rid, e->buf, 0, now_ms);
            return 0;
        }
        if (wLen > MT2_EP0_BUF_MAX) return R_STALL;
        e->out_iface = iface;
        e->out_report_type = rtype;
        e->out_report_id = rid;
        return R_RX;
    }
    case 0x0A:   /* HID SET_IDLE */
        if (in) return R_STALL;
        e->idle[iface] = (uint8_t)(wVal >> 8);
        return 0;
    case 0x02:   /* HID GET_IDLE */
        if (!in) return R_STALL;
        e->buf[0] = e->idle[iface];
        return 1;
    case 0x0B:   /* HID SET_PROTOCOL */
        if (in) return R_STALL;
        if (wVal > 1 || wLen) return R_STALL;
        e->protocol[iface] = (uint8_t)(wVal & 0xFF);
        return 0;
    case 0x03:   /* HID GET_PROTOCOL */
        if (!in) return R_STALL;
        e->buf[0] = e->protocol[iface];
        return 1;
    default:
        return R_STALL;
    }
}

/* ---------------- 对外接口 ---------------- */

void mt2_usb_ep0_init(mt2_usb_ep0_t *e, mt2_app_t *app)
{
    if (!e) return;
    memset(e, 0, sizeof(*e));
    e->app = app;
    e->protocol[0] = e->protocol[1] = 1;   /* HID 默认 Report 协议 */
}

void mt2_usb_ep0_reset(mt2_usb_ep0_t *e)
{
    if (!e) return;
    mt2_app_t *app = e->app;
    uint32_t setups = e->setups, stalls = e->stalls;
    uint32_t cg = e->class_gets, cs = e->class_sets;
    mt2_usb_ep0_init(e, app);
    /* 与下一次 SETUP 串行处理，避免主循环过晚清掉新会话的 F02。 */
    if (app) mt2_app_reset(app);
    e->setups = setups;
    e->stalls = stalls;
    e->class_gets = cg;
    e->class_sets = cs;
}

mt2_ep0_res_t mt2_usb_ep0_setup(mt2_usb_ep0_t *e, const uint8_t setup[8], uint32_t now_ms)
{
    if (!e || !setup) return MT2_EP0_STALL;

    /* 新 SETUP 终止任何挂起的数据阶段 */
    e->addr_pending = 0;
    e->ep_sync = 0;
    e->tx_active = 0;
    e->tx_total = 0;
    e->tx_pos = 0;
    e->tx_need_zlp = 0;
    e->tx_zlp_sent = 0;
    e->out_active = 0;
    e->out_done = 0;
    e->out_got = 0;
    e->out_total = 0;

    memcpy(e->last_setup, setup, 8);
    e->setups++;

    uint8_t bmType = setup[0];
    uint8_t bReq = setup[1];
    uint16_t wVal = (uint16_t)(setup[2] | ((uint16_t)setup[3] << 8));
    uint16_t wIdx = (uint16_t)(setup[4] | ((uint16_t)setup[5] << 8));
    uint16_t wLen = (uint16_t)(setup[6] | ((uint16_t)setup[7] << 8));
    bool in = (bmType & 0x80) != 0;

    int r;
    switch (bmType & 0x60) {
    case 0x00: r = handle_std(e, bmType, bReq, wVal, wIdx, wLen, now_ms); break;
    case 0x20: r = handle_class(e, bmType, bReq, wVal, wIdx, wLen, now_ms); break;
    default:   r = R_STALL; break;   /* vendor 等不支持 */
    }

    if (r == R_STALL) {
        e->stalls++;
        return MT2_EP0_STALL;
    }
    if (r == R_RX) {
        /* 仅 OUT + wLen>0 会走这里；out_* 请求信息已由 handle_class 填好 */
        e->out_bmtype = bmType;
        e->out_total = wLen;
        e->out_got = 0;
        e->out_done = 0;
        e->out_active = 1;
        return MT2_EP0_RX;
    }

    if (in && wLen) {
        uint16_t total = (uint16_t)r;
        if (total > wLen) total = wLen;
        e->tx_total = total;
        e->tx_pos = 0;
        e->tx_active = 1;
        e->tx_need_zlp = (total < wLen && (total % MT2_EP0_MPS) == 0) ? 1 : 0;
        e->tx_zlp_sent = 0;
    } else {
        /* 无数据 OUT：状态阶段由平台发 0 长度包（tx_next 返回 -1 表示无需数据） */
        e->tx_active = 0;
    }
    return MT2_EP0_TX;
}

int mt2_usb_ep0_tx_next(mt2_usb_ep0_t *e, uint8_t *out, int cap)
{
    if (!e || !out || cap <= 0) return -1;
    if (!e->tx_active) return -1;
    if (e->tx_pos < e->tx_total) {
        int n = (int)e->tx_total - (int)e->tx_pos;
        if (n > MT2_EP0_MPS) n = MT2_EP0_MPS;
        if (n > cap) n = cap;
        memcpy(out, e->buf + e->tx_pos, (size_t)n);
        e->tx_pos = (uint16_t)(e->tx_pos + n);
        if (e->tx_pos >= e->tx_total && !e->tx_need_zlp) e->tx_active = 0;
        return n;
    }
    if (e->tx_need_zlp && !e->tx_zlp_sent) {
        e->tx_zlp_sent = 1;
        e->tx_active = 0;
        return 0;
    }
    e->tx_active = 0;
    return -1;
}

bool mt2_usb_ep0_tx_pending(const mt2_usb_ep0_t *e)
{
    if (!e) return false;
    return e->tx_active != 0;
}

bool mt2_usb_ep0_out_packet(mt2_usb_ep0_t *e, const uint8_t *data, int len, uint32_t now_ms)
{
    if (!e) return false;
    if (!e->out_active) return e->out_done != 0;
    if (!data || len <= 0 || len > MT2_EP0_MPS || len > e->out_total - e->out_got) return false;

    memcpy(e->buf + e->out_got, data, (size_t)len);
    e->out_got = (uint16_t)(e->out_got + len);
    if (e->out_got < e->out_total) return false;

    e->out_active = 0;
    e->out_done = 1;

    uint8_t *p = e->buf;
    int n = (int)e->out_got;
    if ((e->out_bmtype & 0x60) == 0x20 && (e->out_bmtype & 0x1F) == 1) {
        if (e->out_report_type == 0x03) {
            /* FEATURE：report_id != 0 且首字节 == id 时剥掉（与 TinyUSB/阶段一一致） */
            if (e->out_report_id != 0 && n > 1 && p[0] == e->out_report_id) {
                p++;
                n--;
            }
            mt2_app_feature_set(e->app, e->out_iface, e->out_report_id, p, n, now_ms);
        }
        /* OUTPUT(0x02)：阶段一只记日志，忽略 */
    }
    return true;
}

bool mt2_usb_ep0_take_addr(mt2_usb_ep0_t *e, uint8_t *addr_out)
{
    if (!e || !e->addr_pending) return false;
    e->addr_pending = 0;
    if (addr_out) *addr_out = e->addr;
    return true;
}

bool mt2_usb_ep0_ep_halted(const mt2_usb_ep0_t *e, uint8_t ep_addr)
{
    if (!e) return false;
    return ((e->ep_halt >> ep_index(ep_addr)) & 1u) != 0;
}
