#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define DEBUG_LINE_SIZE 128U
typedef struct { uint32_t SR, DR, CR1, CR3; } MockUart;
static MockUart uart;
#define USART6 (&uart)
static int huart6;
#define USART6_IRQn 71
#define USART_SR_RXNE (1U << 5)
#define USART_SR_TXE (1U << 7)
#define USART_SR_ORE (1U << 3)
#define USART_SR_FE (1U << 1)
#define USART_SR_NE (1U << 2)
#define USART_SR_PE 1U
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_TXEIE (1U << 7)
#define USART_CR1_PEIE (1U << 8)
#define USART_CR3_EIE 1U
#define SET_BIT(reg, bits) ((reg) |= (bits))
#define CLEAR_BIT(reg, bits) ((reg) &= ~(bits))
#define __DMB() ((void)0)
#define __disable_irq() ((void)0)
#define __get_PRIMASK() 0U
#define __set_PRIMASK(x) ((void)(x))
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)(h))
#define HAL_NVIC_SetPriority(a,b,c) ((void)(a),(void)(b),(void)(c))
#define HAL_NVIC_EnableIRQ(a) ((void)(a))
#define fputc console_fputc
#undef ferror
#define ferror console_ferror
#include "debug_console_under_test.c"
#undef fputc
#undef ferror

static void feed(const char *s)
{
    while (*s) {
        uart.SR = USART_SR_RXNE;
        uart.DR = (uint8_t)*s++;
        debug_console_irq();
    }
}

int main(void)
{
    char line[DEBUG_LINE_SIZE];
    unsigned int i;
    debug_console_init();
    feed("HELP\r\nSTATUS\nDAC A 5\r");
    assert(debug_console_readline(line) && !strcmp(line, "HELP"));
    assert(debug_console_readline(line) && !strcmp(line, "STATUS"));
    assert(debug_console_readline(line) && !strcmp(line, "DAC A 5"));
    assert(!debug_console_readline(line));
    for (i = 0; i < 200; ++i) feed("X");
    feed("DAC A 999\nSTOP\n");
    assert(debug_console_readline(line) && !strcmp(line, "!INVALID_LINE"));
    assert(debug_console_readline(line) && !strcmp(line, "STOP"));
    feed("DAC "); uart.SR = USART_SR_ORE | USART_SR_RXNE; uart.DR = 'A';
    debug_console_irq(); feed(" 100\nHELP\n");
    assert(debug_console_readline(line) && !strcmp(line, "!INVALID_LINE"));
    assert(debug_console_readline(line) && !strcmp(line, "HELP"));
    feed("DAC A \001100\n");
    assert(debug_console_readline(line) && !strcmp(line, "!INVALID_LINE"));
    /* Full queue drops a whole line and resumes at the next delimiter. */
    for (i = 0; i < RX_LINES + 2; ++i) feed("HELP\n");
    for (i = 0; i < RX_LINES - 1; ++i) assert(debug_console_readline(line));
    assert(!debug_console_readline(line));
    feed("STATUS\n"); assert(debug_console_readline(line) && !strcmp(line, "STATUS"));
    assert(debug_console_rx_dropped() >= 6U);
    /* Multiple wraps preserve exact byte order and disable TXE when empty. */
    for (i = 0; i < TX_SIZE * 3; ++i) {
        console_fputc((int)(i & 255), NULL);
        uart.SR = USART_SR_TXE; debug_console_irq();
        assert(uart.DR == (i & 255));
    }
    uart.SR = USART_SR_TXE; debug_console_irq();
    assert(!(uart.CR1 & USART_CR1_TXEIE));
    for (i = 0; i < TX_SIZE + 5; ++i) console_fputc('x', NULL);
    assert(debug_console_tx_dropped() == 6U);
    puts("PASS: USART6 LF/CRLF/CR, queued lines, long/invalid lines, UART error recovery, RX overflow, TX wrap/overflow.");
    return 0;
}
