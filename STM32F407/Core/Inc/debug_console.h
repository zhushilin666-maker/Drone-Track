/* USART6 调试串口：中断收发，任务消费完整命令。 */
#ifndef DEBUG_CONSOLE_H
#define DEBUG_CONSOLE_H
#include <stdint.h>
#define DEBUG_LINE_SIZE 128U
void debug_console_init(void);
void debug_console_irq(void);
int debug_console_readline(char line[DEBUG_LINE_SIZE]);
uint32_t debug_console_rx_dropped(void);
uint32_t debug_console_tx_dropped(void);
#endif
