/* CH585M USBFS Host (PB11/PB10) → A1466 TYPE3，单个直连全速设备。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "mt2_bridge.h"
#include "mt2_host_rx.h"

#define USBFS_HOST_MAX_CAND 4
#define USBFS_HOST_CFG_CAP 512

typedef enum {
    USBFS_HOST_WAIT = 0,
    USBFS_HOST_DEBOUNCE,
    USBFS_HOST_RESET,
    USBFS_HOST_RECOVER,
    USBFS_HOST_STABLE,
    USBFS_HOST_CONTROL,
    USBFS_HOST_ADDRESS_WAIT,
    USBFS_HOST_READY,
    USBFS_HOST_RETRY
} usbfs_host_state_t;

typedef struct {
    usbfs_host_state_t state;
    mt2_host_rx_t rx;
    mt2_bridge_t *bridge;
    uint32_t t_connect_ms, t_last_rx_ms;
    uint32_t due_ms, ctrl_deadline_ms;

    uint16_t vid, pid;
    uint8_t dev_addr, config_value;
    uint8_t int_in_ep, int_in_iface, interval_ms;
    uint16_t int_in_mps;
    uint8_t ep_tog;          /* 仅同步位，DATA0=0；与地址中的 IN 位分开 */
    uint8_t ep_cand_n;
    uint8_t ep_cand_ep[USBFS_HOST_MAX_CAND];
    uint8_t ep_cand_if[USBFS_HOST_MAX_CAND];
    uint16_t ep_cand_mps[USBFS_HOST_MAX_CAND];

    /* EP0 非阻塞控制传输，描述符按实际长度检查。 */
    uint8_t ctrl_req, ctrl_stage, ep0_mps, ctrl_tog;
    uint16_t ctrl_len, ctrl_got;
    uint8_t descriptor[USBFS_HOST_CFG_CAP];
    uint8_t retry_level, consecutive_bad;
    bool input_active;
    uint32_t enum_ok, enum_fail;
    uint32_t pkt_ok, pkt_nak;
    uint32_t parse_errs, host_errs;
    uint32_t disconnects, stale_releases, idle_stalls;
} usbfs_host_port_t;

void usbfs_host_port_init(usbfs_host_port_t *h, mt2_bridge_t *bridge);
/* 每轮最多执行一次 USBHostTransact，不在本函数内等待毫秒级延时。
 * 断开、故障和活动触点停止更新时统一 mt2_bridge_disconnect。
 * 上层应将 connected 下降沿作为取消会话，不能当作轻点抬指。 */
void usbfs_host_port_task(usbfs_host_port_t *h, uint32_t now_ms);
bool usbfs_host_port_ready(const usbfs_host_port_t *h);
