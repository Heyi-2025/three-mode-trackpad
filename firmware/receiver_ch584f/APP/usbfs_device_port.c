/*
 * EVT 02 接收器 · USBFS Device 端口实现（CH584F）。待实板验证。
 */
#include "CH58x_common.h"
#include "CH58x_usbdev.h"

#include "board_io.h"
#include "usbfs_device_port.h"

#include <string.h>

#define TXQ_DEPTH    16
#define TXQ_ITEM_MAX 64

/* 端点缓冲（4 字节对齐）。布局按历史底稿：EP0 192B 覆盖库中 EP4 OUT/IN 别名（+64/+128） */
__attribute__((aligned(4))) static uint8_t s_ep0_ram[64 + 64 + 64];
__attribute__((aligned(4))) static uint8_t s_ep1_ram[64 + 64];
__attribute__((aligned(4))) static uint8_t s_ep2_ram[64 + 64];
__attribute__((aligned(4))) static uint8_t s_ep3_ram[64 + 64];

static mt2_usb_ep0_t s_ep0;

static volatile uint8_t s_ep1_busy;          /* EP1 IN（0x81）当前包未发完 */
static volatile uint8_t s_ep0_status_in;     /* 正在等 0 长 IN 状态包完成（无数据请求 / OUT 数据之后） */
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
void usbfs_dev_port_lock(void)
{
    PFIC_DisableIRQ(USB_IRQn);
    s_lock_depth++;
    __asm__ volatile("" ::: "memory");
}

void usbfs_dev_port_unlock(void)
{
    __asm__ volatile("" ::: "memory");
    if (s_lock_depth && --s_lock_depth == 0 && s_running) PFIC_EnableIRQ(USB_IRQn);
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

/* ---------------- 端点寄存器复位（与库 USB_DeviceInit 的初值一致） ---------------- */
static void usbfs_endp_reinit(void)
{
    R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
    /* SDK 双方向布局保留 EP1 IN +64 偏移，未声明的方向全部 NAK。 */
    R8_UEP1_CTRL = UEP_R_RES_NAK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG;
    R8_UEP2_CTRL = UEP_R_RES_NAK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG;
    R8_UEP3_CTRL = UEP_R_RES_NAK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG;
    R8_UEP4_CTRL = UEP_R_RES_NAK | UEP_T_RES_NAK;
}

/* ---------------- EP1 IN 发送队列（调用者需已关 USB 中断或在 ISR 内） ---------------- */

static void ep1_kick_locked(void)
{
    if (s_ep1_busy || s_q_count == 0) return;
    if (!s_ep0.configured || s_suspended || mt2_usb_ep0_ep_halted(&s_ep0, 0x81)) return;

    uint8_t len = s_q_len[s_q_head];
    memcpy(pEP1_IN_DataBuf, s_q[s_q_head], len);
    s_q_head = (uint8_t)((s_q_head + 1) % TXQ_DEPTH);
    s_q_count--;

    DevEP1_IN_Deal(len);         /* 厂商库：R8_UEP1_T_LEN=len; T_RES=ACK（AUTO_TOG 由硬件翻） */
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
        R8_UEP1_CTRL = RB_UEP_AUTO_TOG | UEP_R_RES_NAK |
                        (halt ? UEP_T_RES_STALL : UEP_T_RES_NAK);
        ep1_flush();
    }
    if (sync & MT2_EP_SYNC_02) {
        uint8_t response = !s_ep0.configured ? UEP_R_RES_NAK :
            mt2_usb_ep0_ep_halted(&s_ep0, 0x02) ? UEP_R_RES_STALL : UEP_R_RES_ACK;
        R8_UEP2_CTRL = (R8_UEP2_CTRL & ~(RB_UEP_R_TOG | MASK_UEP_R_RES)) | response;
    }
    if (sync & MT2_EP_SYNC_82) {
        R8_UEP2_CTRL = (R8_UEP2_CTRL & ~(RB_UEP_T_TOG | MASK_UEP_T_RES)) |
            (mt2_usb_ep0_ep_halted(&s_ep0, 0x82) ? UEP_T_RES_STALL : UEP_T_RES_NAK);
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
    R8_UEP1_CTRL = (R8_UEP1_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_NAK;
    ep1_flush();
    if (!asleep) {
        queue_release();
        ep1_kick_locked();
    }
}

/* ---------------- EP0 处理（CH58x USBFS 设备寄存器语义；EP0 手动翻 DATA0/1） ---------------- */

static void usbfs_ep0_setup_isr(void)
{
    uint8_t setup[8];
    mt2_ep0_res_t r;

    memcpy(setup, pEP0_DataBuf, 8);
    R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
    s_ep0_status_in = 0;
    s_ep0_rx_data = 0;

    r = mt2_usb_ep0_setup(&s_ep0, setup, board_io_now_ms());

    if (r == MT2_EP0_STALL) {
        R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_STALL | UEP_T_RES_STALL;
        return;
    }
    apply_endpoint_changes();
    if (r == MT2_EP0_RX) {
        /* 主机 OUT 数据阶段：期望首包 DATA1 */
        s_ep0_rx_data = 1;
        R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
        return;
    }

    /* MT2_EP0_TX：数据 IN 或 0 长状态 IN（DATA1） */
    if (mt2_usb_ep0_tx_pending(&s_ep0)) {
        int n = mt2_usb_ep0_tx_next(&s_ep0, pEP0_DataBuf, MT2_EP0_MPS);
        if (n < 0) n = 0;
        R8_UEP0_T_LEN = (uint8_t)n;
        R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_ACK;
    } else {
        R8_UEP0_T_LEN = 0;
        R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_ACK;
        s_ep0_status_in = 1;
    }
}

static void usbfs_ep0_in_isr(void)
{
    if (s_ep0_status_in) {
        uint8_t addr;
        s_ep0_status_in = 0;
        if (mt2_usb_ep0_take_addr(&s_ep0, &addr)) {
            R8_USB_DEV_AD = (uint8_t)((R8_USB_DEV_AD & RB_UDA_GP_BIT) | (addr & 0x7F));
        }
        R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
        return;
    }
    if (mt2_usb_ep0_tx_pending(&s_ep0)) {
        int n = mt2_usb_ep0_tx_next(&s_ep0, pEP0_DataBuf, MT2_EP0_MPS);
        if (n >= 0) {
            R8_UEP0_T_LEN = (uint8_t)n;
            R8_UEP0_CTRL ^= RB_UEP_T_TOG;                 /* 下一包 IN 用相反 DATA0/1 */
            R8_UEP0_CTRL = (uint8_t)((R8_UEP0_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_ACK);
        }
    } else {
        R8_UEP0_CTRL = RB_UEP_R_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
    }
}

static void usbfs_ep0_out_isr(void)
{
    uint8_t len;
    bool done;

    if (!s_ep0_rx_data) return;        /* IN 数据后的 OUT 状态 ZLP：结束，不处理 */
    if (!(R8_USB_INT_ST & RB_UIS_TOG_OK)) return;  /* 重传不得推进 out_got */
    len = R8_USB_RX_LEN;
    if (len > MT2_EP0_MPS || len > s_ep0.out_total - s_ep0.out_got ||
        (len < MT2_EP0_MPS && s_ep0.out_got + len < s_ep0.out_total)) {
        s_ep0_rx_data = 0;
        s_ep0.out_active = 0;
        s_ep0.stalls++;
        R8_UEP0_CTRL = UEP_R_RES_STALL | UEP_T_RES_STALL;
        return;
    }
    done = mt2_usb_ep0_out_packet(&s_ep0, pEP0_DataBuf, (int)len, board_io_now_ms());
    if (!done) {
        R8_UEP0_CTRL ^= RB_UEP_R_TOG;                 /* 期望下一包 DATA0/1 翻转 */
        R8_UEP0_CTRL = (uint8_t)((R8_UEP0_CTRL & ~MASK_UEP_R_RES) | UEP_R_RES_ACK);
    } else {
        s_ep0_rx_data = 0;
        R8_UEP0_T_LEN = 0;
        R8_UEP0_CTRL = (uint8_t)((R8_UEP0_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_ACK);
        s_ep0_status_in = 1;
    }
}

/* ---------------- USBFS 中断 ---------------- */

__INTERRUPT
__HIGH_CODE
void USB_IRQHandler(void)
{
    uint8_t intflag = R8_USB_INT_FG;

    if (intflag & RB_UIF_TRANSFER) {
        s_irq_count++;
        if ((R8_USB_INT_ST & MASK_UIS_TOKEN) != MASK_UIS_TOKEN) {
            switch (R8_USB_INT_ST & (MASK_UIS_TOKEN | MASK_UIS_ENDP)) {
            case UIS_TOKEN_IN:                        /* EP0 IN 完成 */
                usbfs_ep0_in_isr();
                break;
            case UIS_TOKEN_OUT:                       /* EP0 OUT（SETUP 由下方 SETUP_ACT 处理） */
                if (!(R8_USB_INT_ST & RB_UIS_SETUP_ACT)) {
                    usbfs_ep0_out_isr();
                }
                break;
            case (UIS_TOKEN_OUT | 2):  /* Actuator 丢弃；AUTO_TOG 由硬件处理。 */
                break;
            case (UIS_TOKEN_IN | 1):                  /* 0x81 HID 报告发完 */
                R8_UEP1_CTRL = (uint8_t)((R8_UEP1_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_NAK);
                s_ep1_busy = 0;
                ep1_kick_locked();
                break;
            case (UIS_TOKEN_IN | 2):  /* Actuator IN 保持 NAK/HALT。 */
                break;
            default:
                break;
            }
            /* 手册 §17.2：仅非空闲 token 先 W1C，纯 SETUP 须等处理后再清。 */
            R8_USB_INT_FG = RB_UIF_TRANSFER;
        }
        if (R8_USB_INT_ST & RB_UIS_SETUP_ACT) {
            usbfs_ep0_setup_isr();
            R8_USB_INT_FG = RB_UIF_TRANSFER;
        }
    } else if (intflag & RB_UIF_BUS_RST) {
        R8_USB_DEV_AD = 0;
        usbfs_endp_reinit();
        mt2_usb_ep0_reset(&s_ep0);
        s_ep0_status_in = 0;
        s_ep0_rx_data = 0;
        ep1_flush();
        s_suspended = 0;
        s_reset_seen = 1;
        R8_USB_INT_FG = RB_UIF_BUS_RST;
    } else if (intflag & RB_UIF_SUSPEND) {
        suspend_changed((R8_USB_MIS_ST & RB_UMS_SUSPEND) != 0);
        R8_USB_INT_FG = RB_UIF_SUSPEND;
    } else {
        R8_USB_INT_FG = intflag;
    }
}

/* ---------------- 对外接口 ---------------- */

void usbfs_dev_port_init(mt2_app_t *app)
{
    PFIC_DisableIRQ(USB_IRQn);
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

    /* 先把 4 组缓冲交给厂商库，再调用库的 USB_DeviceInit()（不改库） */
    pEP0_RAM_Addr = s_ep0_ram;
    pEP1_RAM_Addr = s_ep1_ram;
    pEP2_RAM_Addr = s_ep2_ram;
    pEP3_RAM_Addr = s_ep3_ram;
    USB_DeviceInit();
    usbfs_endp_reinit();
    PFIC_EnableIRQ(USB_IRQn);
}

void usbfs_dev_port_send_report(const uint8_t *wire, int len)
{
    if (!wire || len <= 0 || len > TXQ_ITEM_MAX || !s_running) return;
    usbfs_dev_port_lock();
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
    usbfs_dev_port_unlock();
}

bool usbfs_dev_port_take_app_reset(void)
{
    usbfs_dev_port_lock();
    bool v = s_reset_seen != 0;
    s_reset_seen = 0;
    usbfs_dev_port_unlock();
    return v;
}

bool usbfs_dev_port_suspended(void)
{
    return s_suspended != 0;
}

bool usbfs_dev_port_configured(void)
{
    return s_ep0.configured != 0;
}

uint32_t usbfs_dev_port_irq_count(void) { return s_irq_count; }
uint32_t usbfs_dev_port_drop_count(void) { return s_drop_count; }
uint32_t usbfs_dev_port_tx_count(void) { return s_tx_count; }
const mt2_usb_ep0_t *usbfs_dev_port_ep0(void) { return &s_ep0; }
