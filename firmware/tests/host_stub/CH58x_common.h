/* 仅供 test_usbfs_host_port.c 模拟 CH585 USBFS Host 寄存器与事务。 */
#pragma once
#include <stdint.h>

#define RB_PIN_USB_EN 0x80
#define RB_UDP_PU_EN 0x40
#define RB_PIN_USB2_EN 0x20
#define RB_UH_R_TOG 0x80
#define RB_UH_T_TOG 0x40
#define RB_UIF_DETECT 1
#define RB_UH_PORT_EN 1
#define RB_UH_BUS_RESET 2
#define RB_UMS_DEV_ATTACH 1
#define RB_UMS_DM_LEVEL 2
#define ERR_SUCCESS 0
#define ERR_USB_TRANSFER 0x20
#define USB_PID_IN 9
#define USB_PID_SETUP 13
#define USB_PID_OUT 1
#define USB_PID_NAK 10
#define USB_PID_STALL 14
#define USB_ENDP_ADDR_MASK 15
#define ROOT_DEV_SUCCESS 3

typedef struct { uint8_t DeviceStatus, DeviceAddress; } root_dev_t;
extern root_dev_t ThisUsbDev;
extern uint16_t R16_PIN_CONFIG;
extern uint8_t R8_USB_RX_LEN, R8_UH_TX_LEN, R8_USB_INT_FG, R8_UHOST_CTRL, R8_USB_MIS_ST;
extern uint8_t *pHOST_RX_RAM_Addr, *pHOST_TX_RAM_Addr;
void USB_HostInit(void);
void SetHostUsbAddr(uint8_t addr);
void SetUsbSpeed(uint8_t speed);
uint8_t EnableRootHubPort(void);
void DisableRootHubPort(void);
uint8_t USBHostTransact(uint8_t endp_pid, uint8_t tog, uint32_t timeout);
