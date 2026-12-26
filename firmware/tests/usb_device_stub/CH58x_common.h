/* 主机回归专用。复用 SDK 位定义，以普通变量替代本次用到的 MMIO。
 * 不模拟 PHY、DMA、总线调度、W1C 硬件副作用；FS 通过计数检查 W1C 写入顺序。 */
#pragma once
#include <stdint.h>
#include "CH585SFR.h"

#define __INTERRUPT
#define __HIGH_CODE
static int irq_enabled;
#define PFIC_EnableIRQ(irq)  ((void)(irq_enabled = 1))
#define PFIC_DisableIRQ(irq) ((void)(irq_enabled = 0))
#define PFIC_ClearPendingIRQ(irq) ((void)0)

#ifdef TEST_HS
#undef R16_PIN_CONFIG
static volatile uint16_t R16_PIN_CONFIG;
#undef R16_U2EP0_RX_LEN
static volatile uint16_t R16_U2EP0_RX_LEN;
#undef R16_U2EP0_T_LEN
static volatile uint16_t R16_U2EP0_T_LEN;
#undef R16_U2EP1_T_LEN
static volatile uint16_t R16_U2EP1_T_LEN;
#undef R16_U2EP2_RX_LEN
static volatile uint16_t R16_U2EP2_RX_LEN;
#undef R16_U2EP2_T_LEN
static volatile uint16_t R16_U2EP2_T_LEN;
#undef R16_U2EP_RX_EN
static volatile uint16_t R16_U2EP_RX_EN;
#undef R16_U2EP_TX_EN
static volatile uint16_t R16_U2EP_TX_EN;
#undef R32_U2EP0_DMA
static volatile uint32_t R32_U2EP0_DMA;
#undef R32_U2EP0_MAX_LEN
static volatile uint32_t R32_U2EP0_MAX_LEN;
#undef R32_U2EP1_MAX_LEN
static volatile uint32_t R32_U2EP1_MAX_LEN;
#undef R32_U2EP1_TX_DMA
static volatile uint32_t R32_U2EP1_TX_DMA;
#undef R32_U2EP2_MAX_LEN
static volatile uint32_t R32_U2EP2_MAX_LEN;
#undef R32_U2EP2_RX_DMA
static volatile uint32_t R32_U2EP2_RX_DMA;
#undef R32_U2EP2_TX_DMA
static volatile uint32_t R32_U2EP2_TX_DMA;
#undef R8_U2EP0_RX_CTRL
static volatile uint8_t R8_U2EP0_RX_CTRL;
#undef R8_U2EP0_TX_CTRL
static volatile uint8_t R8_U2EP0_TX_CTRL;
#undef R8_U2EP1_RX_CTRL
static volatile uint8_t R8_U2EP1_RX_CTRL;
#undef R8_U2EP1_TX_CTRL
static volatile uint8_t R8_U2EP1_TX_CTRL;
#undef R8_U2EP2_RX_CTRL
static volatile uint8_t R8_U2EP2_RX_CTRL;
#undef R8_U2EP2_TX_CTRL
static volatile uint8_t R8_U2EP2_TX_CTRL;
#undef R8_USB2_BASE_MODE
static volatile uint8_t R8_USB2_BASE_MODE;
#undef R8_USB2_CTRL
static volatile uint8_t R8_USB2_CTRL;
#undef R8_USB2_DEV_AD
static volatile uint8_t R8_USB2_DEV_AD;
#undef R8_USB2_INT_EN
static volatile uint8_t R8_USB2_INT_EN;
#undef R8_USB2_INT_FG
static volatile uint8_t R8_USB2_INT_FG;
#undef R8_USB2_INT_ST
static volatile uint8_t R8_USB2_INT_ST;
#undef R8_USB2_MIS_ST
static volatile uint8_t R8_USB2_MIS_ST;
#undef R8_USBHS_PLL_CTRL
static volatile uint8_t R8_USBHS_PLL_CTRL;
#else
#undef R8_UEP0_CTRL
static volatile uint8_t R8_UEP0_CTRL;
#undef R8_UEP0_T_LEN
static volatile uint8_t R8_UEP0_T_LEN;
#undef R8_UEP1_CTRL
static volatile uint8_t R8_UEP1_CTRL;
#undef R8_UEP1_T_LEN
static volatile uint8_t R8_UEP1_T_LEN;
#undef R8_UEP2_CTRL
static volatile uint8_t R8_UEP2_CTRL;
#undef R8_UEP3_CTRL
static volatile uint8_t R8_UEP3_CTRL;
#undef R8_UEP4_CTRL
static volatile uint8_t R8_UEP4_CTRL;
#undef R8_USB_DEV_AD
static volatile uint8_t R8_USB_DEV_AD;
#undef R8_USB_INT_FG
static volatile uint8_t usb_flags;
static int fg_accesses;
#define R8_USB_INT_FG (*((void)++fg_accesses, &usb_flags))
#undef R8_USB_INT_ST
static volatile uint8_t R8_USB_INT_ST;
#undef R8_USB_MIS_ST
static volatile uint8_t R8_USB_MIS_ST;
#undef R8_USB_RX_LEN
static volatile uint8_t R8_USB_RX_LEN;
#endif
