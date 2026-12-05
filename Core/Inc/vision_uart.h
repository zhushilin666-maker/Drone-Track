/* USART1 初始化、DMA/IDLE 中断、任务轮询和诊断接口；由本模块独占 DMA2_Stream2/Stream7。 */
#ifndef VISION_UART_H
#define VISION_UART_H
void vision_uart_suspend(void);
void vision_uart_init(void);
void vision_uart_irq(void);
void vision_uart_dma_rx_irq(void);
void vision_uart_dma_tx_irq(void);
void vision_uart_poll(void);
/* SensorTask is the sole telemetry producer. */
void vision_uart_telemetry_poll(void);
void vision_uart_diagnostics(void);
#endif
