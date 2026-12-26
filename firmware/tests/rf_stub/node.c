/* 让主机进程容纳两份互不共享静态 DMA 和中断状态的真实目标驱动。 */
#ifdef TX_NODE
#define MEM_BUF tx_mem
#define BB_IRQHandler tx_irq
#define rf_wch_init tx_init
#define rf_wch_send_frame tx_frame
#define rf_wch_service tx_service
#define dma_buffers tx_buffers
#else
#define dma_buffers rx_buffers
#endif
#include "../../radio/rf_wch.c"
void dma_buffers(uint8_t **out, uint8_t **in) { *out = tx_buf; *in = rx_buf; }
