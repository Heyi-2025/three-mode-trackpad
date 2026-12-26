/*
 * EVT 02 主板 · USBHS Device 端口实现（CH585M，全速设备接电脑）。
 * 待实板验证。寄存器位名/流程照
 *    CH585 EVT `USB/USBHS/DEVICE/CompatibilityHID/User/ch585_usbhs_device.c`。
 *
 * 约定：
 *   - 端点号/方向按我们冻结的描述符：EP0、EP1 IN=0x81（HID 触摸/鼠标报告）、
 *     EP2 OUT=0x02（Actuator）、EP2 IN=0x82（Actuator IN，恒 NAK）。
 *   - T_TOG / R_TOG 手动翻转（该例程不使用硬件 AUTO_TOG 寄存器）。
 *   - 所有请求解析与回包内容都在 common/mt2_usb_ep0，本文件只搬 DMA 与状态。
 */
#include "CH58x_common.h"

#include "board_io.h"
#include "usbhs_device_port.h"

#include <string.h>

#define TXQ_DEPTH    16
#define TXQ_ITEM_MAX 64

/* ---------------- DMA 缓冲（4 字节对齐） ---------------- */
__attribute__((aligned(4))) static uint8_t s_ep0_buf[MT2_EP0_MPS];   /* EP0 setup/数据/状态共用 */
__attribute__((aligned(4))) static uint8_t s_ep1_tx_buf[64];         /* 0x81 IN */
__attribute__((aligned(4))) static uint8_t s_ep2_rx_buf[64];         /* 0x02 OUT */
__attribute__((aligned(4))) static uint8_t s_ep2_tx_buf[64];         /* 0x82 IN（不用） */

/* ---------------- 状态 ---------------- */
static mt2_usb_ep0_t s_ep0;

static volatile uint8_t s_ep1_busy;          /* EP1 IN 当前包未发完 */
static volatile uint8_t s_ep0_status_in;     /* 已发/正在发 0 长 IN 状态包（无数据请求或 OUT 数据后的状态） */
static volatile uint8_t s_ep0_rx_data;       /* EP0 OUT 数据阶段进行中 */
static volatile uint8_t s_reset_seen;        /* ISR 已复位，主循环只取通知 */
static volatile uint8_t s_suspended;
static volatile uint8_t s_running;
static volatile uint8_t s_lock_depth;

static uint8_t s_q[TXQ_DEPTH][TXQ_ITEM_MAX];
static uint8_t s_q_len[TXQ_DEPTH];
static volatile uint8_t s_q_head, s_q_tail, s_q_count;

static volatile uint32_t s_irq_count;
static volatile uint32_t s_drop_count;
static volatile uint32_t s_tx_count;

/* 仅屏蔽设备中断。主循环改 app 时可以嵌套调用 send_report。 */
void usbhs_dev_port_lock(void)
{
    PFIC_DisableIRQ(USB2_DEVICE_IRQn);
    s_lock_depth++;
    __asm__ volatile("" ::: "memory");
}

void usbhs_dev_port_unlock(void)
{
    __asm__ volatile("" ::: "memory");
    if (s_lock_depth && --s_lock_depth == 0 && s_running) PFIC_EnableIRQ(USB2_DEVICE_IRQn);
}

static void ep1_flush(void)
{
    s_q_head = s_q_tail = s_q_count = 0;
    s_ep1_busy = 0;
}

static void enqueue(const uint8_t *wire, uint8_t len)
{
    memcpy(s_q[s_q_tail], wire, len);
    s_q_len[s_q_tail] = len;
    s_q_tail = (uint8_t)((s_q_tail + 1) % TXQ_DEPTH);
    s_q_count++;
}

/* 仅用于已清空的软件队列。中断端点恢复时先清鼠标键，再清触摸。 */
static void queue_release(void)
{
    uint8_t wire[MT2_GONE_LEN];
    mt2_hid_build_mouse8(0, 0, 0, wire);
    enqueue(wire, 8);
    mt2_hid_build_gone(s_ep0.app ? mt2_emu_ts(&s_ep0.app->emu) : 0, wire);
    enqueue(wire, MT2_GONE_LEN);
}

/* ---------------- 端点初始化（USBHS 寄存器） ---------------- */

static void usbhs_endp_init(void)
{
    R16_U2EP_TX_EN = RB_EP0_EN | RB_EP1_EN | RB_EP2_EN;
    R16_U2EP_RX_EN = RB_EP0_EN | RB_EP2_EN;

    R32_U2EP0_MAX_LEN = MT2_EP0_MPS;
    R32_U2EP1_MAX_LEN = 64;
    R32_U2EP2_MAX_LEN = 64;

    R32_U2EP0_DMA    = (uint32_t)(uint8_t *)s_ep0_buf;
    R32_U2EP1_TX_DMA = (uint32_t)(uint8_t *)s_ep1_tx_buf;
    R32_U2EP2_RX_DMA = (uint32_t)(uint8_t *)s_ep2_rx_buf;
    R32_U2EP2_TX_DMA = (uint32_t)(uint8_t *)s_ep2_tx_buf;

    R8_U2EP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
    R8_U2EP0_RX_CTRL = USBHS_UEP_R_RES_ACK;
    R8_U2EP1_TX_CTRL = USBHS_UEP_T_RES_NAK;
    R8_U2EP1_RX_CTRL = USBHS_UEP_R_RES_NAK;
    R8_U2EP2_TX_CTRL = USBHS_UEP_T_RES_NAK;
    R8_U2EP2_RX_CTRL = USBHS_UEP_R_RES_NAK;
}

/* ---------------- EP1 IN 发送队列（调用者需已关 USB 中断或在 ISR 内） ---------------- */

static void ep1_kick_locked(void)
{
    if (s_ep1_busy || s_q_count == 0) return;
    if (!s_ep0.configured || s_suspended || mt2_usb_ep0_ep_halted(&s_ep0, 0x81)) return;

    uint8_t len = s_q_len[s_q_head];
    memcpy(s_ep1_tx_buf, s_q[s_q_head], len);
    s_q_head = (uint8_t)((s_q_head + 1) % TXQ_DEPTH);
    s_q_count--;

    R16_U2EP1_T_LEN = len;
    R8_U2EP1_TX_CTRL = (uint8_t)((R8_U2EP1_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK);
    s_ep1_busy = 1;
    s_tx_count++;
}

/* 只在合法 SET_CONFIGURATION、SET_INTERFACE、SET/CLEAR_FEATURE 后调用。 */
static void apply_endpoint_changes(void)
{
    uint8_t sync = s_ep0.ep_sync;
    if (!sync) return;
    bool halt = mt2_usb_ep0_ep_halted(&s_ep0, 0x81);
    if (sync & MT2_EP_SYNC_81) {
        R8_U2EP1_TX_CTRL = halt ? USBHS_UEP_T_RES_STALL : USBHS_UEP_T_RES_NAK;
        ep1_flush();
    }
    if (sync & MT2_EP_SYNC_02) {
        R8_U2EP2_RX_CTRL = !s_ep0.configured ? USBHS_UEP_R_RES_NAK :
            mt2_usb_ep0_ep_halted(&s_ep0, 0x02) ? USBHS_UEP_R_RES_STALL : USBHS_UEP_R_RES_ACK;
    }
    if (sync & MT2_EP_SYNC_82) {
        R8_U2EP2_TX_CTRL = mt2_usb_ep0_ep_halted(&s_ep0, 0x82) ?
            USBHS_UEP_T_RES_STALL : USBHS_UEP_T_RES_NAK;
    }
    if ((sync & MT2_EP_SYNC_81) && !halt && s_ep0.configured &&
        !s_suspended && s_ep0.last_setup[1] != 0x09) {
        queue_release();
        ep1_kick_locked();
    }
}

static void suspend_changed(bool asleep)
{
    if (asleep == !!s_suspended) return;
    s_suspended = asleep;
    if (!s_ep0.configured || mt2_usb_ep0_ep_halted(&s_ep0, 0x81)) return;
    /* 暂停不重置同步位，取消过时的在途包；恢复后先发松键。 */
    R8_U2EP1_TX_CTRL = (R8_U2EP1_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_NAK;
    ep1_flush();
    if (!asleep) {
        queue_release();
        ep1_kick_locked();
    }
}

/* ---------------- EP0 处理 ---------------- */

static void ep0_out_isr(void)
{
    if (R8_U2EP0_RX_CTRL & USBHS_UEP_R_SETUP_IS) {
        uint8_t setup[8];
        memcpy(setup, s_ep0_buf, 8);
        mt2_ep0_res_t r = mt2_usb_ep0_setup(&s_ep0, setup, board_io_now_ms());
        s_ep0_status_in = 0;
        s_ep0_rx_data = 0;

        if (r == MT2_EP0_STALL) {
            R8_U2EP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_STALL;
            R8_U2EP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_STALL;
            return;
        }
        apply_endpoint_changes();
        if (r == MT2_EP0_RX) {
            R8_U2EP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
            s_ep0_rx_data = 1;
            R8_U2EP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
            return;
        }
        /* MT2_EP0_TX */
        if (mt2_usb_ep0_tx_pending(&s_ep0)) {
            int n = mt2_usb_ep0_tx_next(&s_ep0, s_ep0_buf, MT2_EP0_MPS);
            if (n < 0) n = 0;
            R16_U2EP0_T_LEN = (uint16_t)n;
            R8_U2EP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
        } else {
            /* 无数据请求（SET_ADDRESS/SET_CONFIGURATION/零长 SET_REPORT…）：0 长 IN 状态包 */
            R16_U2EP0_T_LEN = 0;
            R8_U2EP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
            s_ep0_status_in = 1;
        }
        /* RX_DONE 写 0 才能释放 SETUP 中断；必须先完成 TX DMA 准备。 */
        R8_U2EP0_RX_CTRL = USBHS_UEP_R_RES_NAK;
        return;
    }

    if (!s_ep0_rx_data) {
        /* IN 数据阶段后的 OUT 状态包：ACK 收尾 */
        R8_U2EP0_RX_CTRL = USBHS_UEP_R_RES_NAK;
        return;
    }

    uint8_t rx = R8_U2EP0_RX_CTRL;
    if (!(rx & USBHS_UEP_R_TOG_MATCH)) {
        R8_U2EP0_RX_CTRL = rx & ~USBHS_UEP_R_DONE;  /* 等原 DATAx 重发 */
        return;
    }
    uint16_t len = R16_U2EP0_RX_LEN;
    if (len > MT2_EP0_MPS || len > s_ep0.out_total - s_ep0.out_got ||
        (len < MT2_EP0_MPS && s_ep0.out_got + len < s_ep0.out_total)) {
        s_ep0_rx_data = 0;
        s_ep0.out_active = 0;
        s_ep0.stalls++;
        R8_U2EP0_TX_CTRL = USBHS_UEP_T_RES_STALL;
        R8_U2EP0_RX_CTRL = USBHS_UEP_R_RES_STALL;
        return;
    }
    bool done = mt2_usb_ep0_out_packet(&s_ep0, s_ep0_buf, (int)len, board_io_now_ms());
    if (done) {
        s_ep0_rx_data = 0;
        s_ep0_status_in = 1;
        R16_U2EP0_T_LEN = 0;
        R8_U2EP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
    }
    R8_U2EP0_RX_CTRL = ((rx ^ USBHS_UEP_R_TOG_DATA1) & USBHS_UEP_R_TOG_DATA1) |
                        USBHS_UEP_R_RES_ACK;
}

static void ep0_in_isr(void)
{
    if (s_ep0_status_in) {
        uint8_t addr;
        s_ep0_status_in = 0;
        if (mt2_usb_ep0_take_addr(&s_ep0, &addr)) {
            R8_USB2_DEV_AD = (uint8_t)(addr & 0x7F);   /* 地址在状态阶段完成后生效 */
        }
        R8_U2EP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
        return;
    }
    if (mt2_usb_ep0_tx_pending(&s_ep0)) {
        int n = mt2_usb_ep0_tx_next(&s_ep0, s_ep0_buf, MT2_EP0_MPS);
        if (n >= 0) {
            uint8_t tx = R8_U2EP0_TX_CTRL;
            R16_U2EP0_T_LEN = (uint16_t)n;
            R8_U2EP0_TX_CTRL = ((tx ^ USBHS_UEP_T_TOG_DATA1) & USBHS_UEP_T_TOG_DATA1) |
                                USBHS_UEP_T_RES_ACK;
            return;
        }
    }
    R8_U2EP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
    R8_U2EP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
}

/* ---------------- USB2 设备中断 ---------------- */

__INTERRUPT
__HIGH_CODE
void USB2_DEVICE_IRQHandler(void)
{
    uint8_t intflag = R8_USB2_INT_FG;
    uint8_t intst = R8_USB2_INT_ST;

    if (intflag & USBHS_UDIF_TRANSFER) {
        uint8_t ep = (uint8_t)(intst & USBHS_UDIS_EP_ID_MASK);
        bool in = (intst & USBHS_UDIS_EP_DIR) != 0;
        s_irq_count++;

        if (!in) {                       /* SETUP / OUT */
            if (ep == 0) {
                ep0_out_isr();
            } else if (ep == 2) {        /* 0x02 Actuator OUT：只收下丢弃 */
                uint16_t len = R16_U2EP2_RX_LEN;
                (void)len;
                if (R8_U2EP2_RX_CTRL & USBHS_UEP_R_TOG_MATCH) {
                    R8_U2EP2_RX_CTRL ^= USBHS_UEP_R_TOG_DATA1;
                }
                R8_U2EP2_RX_CTRL = (uint8_t)((R8_U2EP2_RX_CTRL & ~USBHS_UEP_R_RES_MASK) |
                                             USBHS_UEP_R_RES_ACK);
                R8_U2EP2_RX_CTRL &= ~USBHS_UEP_R_DONE;
            }
        } else {                         /* IN 完成 */
            if (ep == 0) {
                ep0_in_isr();
            } else if (ep == 1) {        /* 0x81 HID 中断报告发完 */
                R8_U2EP1_TX_CTRL ^= USBHS_UEP_T_TOG_DATA1;
                R8_U2EP1_TX_CTRL = (uint8_t)((R8_U2EP1_TX_CTRL & ~USBHS_UEP_T_RES_MASK) |
                                             USBHS_UEP_T_RES_NAK);
                R8_U2EP1_TX_CTRL &= ~USBHS_UEP_T_DONE;
                s_ep1_busy = 0;
                ep1_kick_locked();
            } else if (ep == 2) {        /* 0x82 Actuator IN：未使用，恒 NAK */
                R16_U2EP2_T_LEN = 0;
                R8_U2EP2_TX_CTRL ^= USBHS_UEP_T_TOG_DATA1;
                R8_U2EP2_TX_CTRL = (uint8_t)((R8_U2EP2_TX_CTRL & ~USBHS_UEP_T_RES_MASK) |
                                             USBHS_UEP_T_RES_NAK);
                R8_U2EP2_TX_CTRL &= ~USBHS_UEP_T_DONE;
            }
        }
    } else if (intflag & USBHS_UDIF_LINK_RDY) {
        R8_USB2_INT_FG = USBHS_UDIF_LINK_RDY;
    } else if (intflag & USBHS_UDIF_SUSPEND) {
        suspend_changed((R8_USB2_MIS_ST & USBHS_UDMS_SUSPEND) != 0);
        R8_USB2_INT_FG = USBHS_UDIF_SUSPEND;
    } else if (intflag & USBHS_UDIF_BUS_RST) {
        R8_USB2_DEV_AD = 0;
        usbhs_endp_init();
        mt2_usb_ep0_reset(&s_ep0);
        s_ep0_status_in = 0;
        s_ep0_rx_data = 0;
        ep1_flush();
        s_suspended = 0;
        s_reset_seen = 1;
        R8_USB2_INT_FG = USBHS_UDIF_BUS_RST;
    } else {
        R8_USB2_INT_FG = intflag;
    }
}

/* ---------------- 对外接口 ---------------- */

void usbhs_dev_port_init(mt2_app_t *app)
{
    PFIC_DisableIRQ(USB2_DEVICE_IRQn);
    s_ep0_status_in = 0;
    s_ep0_rx_data = 0;
    s_reset_seen = 0;
    s_suspended = 0;
    s_lock_depth = 0;
    s_running = 1;
    ep1_flush();
    s_irq_count = 0;
    s_drop_count = 0;
    s_tx_count = 0;

    mt2_usb_ep0_init(&s_ep0, app);

    /* 以下顺序照 CH585 USBHS 设备例程 USBHS_Device_Init(ENABLE)，速度改全速 */
    R8_USBHS_PLL_CTRL = USBHS_PLL_EN;
    R16_PIN_CONFIG |= RB_PIN_USB2_EN;

    R8_USB2_CTRL = USBHS_UD_RST_LINK | USBHS_UD_PHY_SUSPENDM;
    R8_USB2_INT_EN = USBHS_UDIE_BUS_RST | USBHS_UDIE_SUSPEND |
                     USBHS_UDIE_TRANSFER | USBHS_UDIE_LINK_RDY;
    usbhs_endp_init();
    R8_USB2_BASE_MODE = USBHS_UD_SPEED_FULL;   /* 身份冻结：全速设备（EP0 64B、FS 描述符） */
    R8_USB2_CTRL = USBHS_UD_DEV_EN | USBHS_UD_DMA_EN | USBHS_UD_PHY_SUSPENDM;
    PFIC_EnableIRQ(USB2_DEVICE_IRQn);
}

/* 切到无线时禁止 USB 主机继续改写共享的 Feature/应用会话。 */
void usbhs_dev_port_deinit(void)
{
    if (!s_running) return;
    PFIC_DisableIRQ(USB2_DEVICE_IRQn);
    s_running = 0;
    R8_USB2_INT_EN = 0;
    R8_USB2_CTRL = USBHS_UD_RST_LINK | USBHS_UD_RST_SIE | USBHS_UD_CLR_ALL;
    R16_PIN_CONFIG &= ~RB_PIN_USB2_EN;
    R8_USBHS_PLL_CTRL &= ~USBHS_PLL_EN;
    PFIC_ClearPendingIRQ(USB2_DEVICE_IRQn);
    ep1_flush();
    s_suspended = 0;
    s_reset_seen = 0;
    mt2_usb_ep0_reset(&s_ep0);
}

void usbhs_dev_port_send_report(const uint8_t *wire, int len)
{
    if (!wire || len <= 0 || len > TXQ_ITEM_MAX || !s_running) return;
    usbhs_dev_port_lock();
    if (s_ep0.configured && !s_suspended && !mt2_usb_ep0_ep_halted(&s_ep0, 0x81)) {
        if (s_q_count == TXQ_DEPTH) {
            /* 过载只保留在途包，后面插入中性报告和最新状态，避免丢松键。 */
            s_drop_count += s_q_count;
            s_q_head = s_q_tail = s_q_count = 0;
            queue_release();
        }
        enqueue(wire, (uint8_t)len);
        ep1_kick_locked();
    }
    usbhs_dev_port_unlock();
}

bool usbhs_dev_port_take_app_reset(void)
{
    usbhs_dev_port_lock();
    bool v = s_reset_seen != 0;
    s_reset_seen = 0;
    usbhs_dev_port_unlock();
    return v;
}

bool usbhs_dev_port_suspended(void)
{
    return s_suspended != 0;
}

bool usbhs_dev_port_configured(void)
{
    return s_ep0.configured != 0;
}

uint32_t usbhs_dev_port_irq_count(void) { return s_irq_count; }
uint32_t usbhs_dev_port_drop_count(void) { return s_drop_count; }
uint32_t usbhs_dev_port_tx_count(void) { return s_tx_count; }
const mt2_usb_ep0_t *usbhs_dev_port_ep0(void) { return &s_ep0; }
