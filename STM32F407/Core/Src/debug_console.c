/* USART6 only. ISR moves bytes; the LensTask owns all command execution.
 * RX publishes complete lines, so a dropped/invalid line cannot execute a suffix.
 * TX is interrupt buffered and never waits for wire transmission in LensTask. */
/* USART6 中断负责收发；完整命令交给 LensTask，发送通过环形缓冲完成。 */
#include "debug_console.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define RX_LINES 8U
#define TX_SIZE 2048U
static char rx_lines[RX_LINES][DEBUG_LINE_SIZE], assembling[DEBUG_LINE_SIZE];
static uint8_t tx[TX_SIZE];
static volatile uint16_t tx_head, tx_tail;
static volatile uint8_t rx_head, rx_tail;
static uint16_t line_length;
static uint8_t invalid_line;
static volatile uint32_t rx_dropped, tx_dropped;

/* 只发布完整有效的命令行；溢出或非法字节使整行无效。 */
static void receive_byte(uint8_t ch)
{
    uint8_t next;
    if (ch == '\r' || ch == '\n') {
        if (!line_length && !invalid_line) return;
        next = (uint8_t)((rx_head + 1U) % RX_LINES);
        if (next != rx_tail) {
            if (invalid_line) strcpy(rx_lines[rx_head], "!INVALID_LINE");
            else {
                assembling[line_length] = 0;
                memcpy(rx_lines[rx_head], assembling, line_length + 1U);
            }
            __DMB();
            rx_head = next;
        } else ++rx_dropped;
        line_length = 0;
        invalid_line = 0;
    } else if (!invalid_line) {
        if ((ch < 32U && ch != '\t') || ch > 126U || line_length >= DEBUG_LINE_SIZE - 1U) {
            invalid_line = 1;
            ++rx_dropped;
        } else assembling[line_length++] = (char)ch;
    }
}

void debug_console_init(void)
{
    tx_head = tx_tail = 0;
    rx_head = rx_tail = 0;
    line_length = invalid_line = 0;
    rx_dropped = tx_dropped = 0;
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    HAL_NVIC_SetPriority(USART6_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    /* This module owns USART6 IRQ; do not start HAL Receive_IT/DMA on it. */
    SET_BIT(USART6->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
    SET_BIT(USART6->CR3, USART_CR3_EIE);
}

void debug_console_irq(void)
{
    uint32_t sr = USART6->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        uint8_t ch = (uint8_t)USART6->DR; /* SR then DR also clears UART errors. */
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
            invalid_line = 1;
            ++rx_dropped;
        }
        if (sr & USART_SR_RXNE) receive_byte(ch);
    }
    if ((sr & USART_SR_TXE) && (USART6->CR1 & USART_CR1_TXEIE)) {
        if (tx_tail != tx_head) {
            USART6->DR = tx[tx_tail];
            tx_tail = (uint16_t)((tx_tail + 1U) % TX_SIZE);
        } else CLEAR_BIT(USART6->CR1, USART_CR1_TXEIE);
    }
}

int debug_console_readline(char line[DEBUG_LINE_SIZE])
{
    /* Producer never reuses this slot until tail is advanced. */
    if (rx_tail == rx_head) return 0;
    __DMB();
    strcpy(line, rx_lines[rx_tail]);
    __DMB();
    rx_tail = (uint8_t)((rx_tail + 1U) % RX_LINES);
    return 1;
}

uint32_t debug_console_rx_dropped(void) { return rx_dropped; }
uint32_t debug_console_tx_dropped(void) { return tx_dropped; }

#ifdef __CC_ARM
#pragma import(__use_no_semihosting)
struct __FILE { int handle; };
FILE __stdout;
FILE __stdin;
void _sys_exit(int code) { (void)code; for (;;) {} }
void _ttywrch(int ch) { (void)ch; }
#endif

/* printf 写入非阻塞发送队列，队列满时记录丢字节，不等待串口线传输。 */
int fputc(int ch, FILE *stream)
{
    uint32_t mask = __get_PRIMASK();
    uint16_t next;
    (void)stream;
    __disable_irq();
    next = (uint16_t)((tx_head + 1U) % TX_SIZE);
    if (next == tx_tail) ++tx_dropped;
    else {
        tx[tx_head] = (uint8_t)ch;
        tx_head = next;
        SET_BIT(USART6->CR1, USART_CR1_TXEIE);
    }
    __set_PRIMASK(mask);
    return ch;
}

int ferror(FILE *stream) { (void)stream; return 0; }
