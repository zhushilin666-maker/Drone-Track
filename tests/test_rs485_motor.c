#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
typedef struct { uint32_t SR, DR, CR1, CR3; } UART;
static UART uart;
#define USART3 (&uart)
#define USART3_IRQn 3
#define USART_CR1_RXNEIE 1U
#define USART_CR1_PEIE 2U
#define USART_CR1_TXEIE 4U
#define USART_CR1_TCIE 8U
#define USART_CR3_EIE 1U
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U
#define USART_SR_FE 4U
#define USART_SR_NE 8U
#define USART_SR_PE 16U
#define USART_SR_TXE 32U
#define USART_SR_TC 64U
#define RS485_DIR_GPIO_Port 0
#define RS485_DIR_Pin 10
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define SET_BIT(a,b) ((a) |= (b))
#define CLEAR_BIT(a,b) ((a) &= ~(b))
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)(h))
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask=1; }
static void __set_PRIMASK(uint32_t m) { irq_mask=m; }
static int huart3, direction;
static uint8_t sent[32];
static uint16_t sent_len;
static uint32_t tick;
static void HAL_GPIO_WritePin(int port, int pin, int state) { (void)port; (void)pin; direction=state; }
static void HAL_NVIC_SetPriority(int irq,int a,int b) { (void)irq;(void)a;(void)b; }
static void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
static uint32_t HAL_GetTick(void) { return tick; }
#include "rs485_motor_under_test.c"
/* Simulate non-blocking USART3 TXE + TC hardware interrupts and verify RS485_DIR turnaround. */
static void drain_tx(void)
{
    sent_len = 0;
    assert(tx_busy && direction == 1);
    while (uart.CR1 & USART_CR1_TXEIE) {
        assert(direction == 1);
        uart.SR = USART_SR_TXE;
        rs485_motor_irq();
        assert(sent_len < sizeof(sent));
        sent[sent_len++] = (uint8_t)uart.DR;
    }
    assert((uart.CR1 & USART_CR1_TCIE) && direction == 1);
    uart.SR = USART_SR_TC;
    rs485_motor_irq();
    uart.SR = 0;
    assert(!tx_busy && direction == 0);
}
static void feed(const uint8_t *p, unsigned n)
{ unsigned i; for(i=0;i<n;i++) { uart.SR=USART_SR_RXNE; uart.DR=p[i]; rs485_motor_irq(); } }
int main(void)
{
    char pos[]="RS 1 POS 36000 1000", speed[]="RS 2 SPEED -9000", invalid[]="RS 1 SPEED 30001";
    const uint8_t expected[]={0x3e,0xa4,1,12,0xef,0xa0,0x8c,0,0,0,0,0,0,0xe8,3,0,0,0x17};
    const uint8_t reply[]={0x3e,0xa4,1,7,0xea,25,0,0,90,0,0,0,115};
    rs485_motor_init(); assert(direction==0);
    assert(rs485_motor_command(pos)); drain_tx();
    assert(sent_len==sizeof(expected)); assert(!memcmp(sent,expected,sizeof(expected))); assert(direction==0);
    feed(reply,sizeof(reply)); rs485_motor_poll(); assert(!active);
    assert(rs485_motor_command(invalid)); assert(!active);
    assert(rs485_motor_command(speed)); drain_tx();
    assert(active && sent[1]==0xa2 && sent[2]==2 && sent[5]==0xd8 && sent[6]==0xdc && sent[7]==0xff && sent[8]==0xff && sent[9]==0xb2);
    tick=101; rs485_motor_poll(); assert(!active && direction==0);
    rs485_remote_set(1000,-2000);
    tick=104; rs485_remote_poll(); drain_tx(); assert(active && sent[2]==1 && sent[1]==0xa2);
    /* Silent ID1 times out after 20ms; ID2 must still get its speed command. */
    tick=125; rs485_motor_poll(); rs485_remote_poll(); drain_tx(); assert(active && sent[2]==2 && sent[1]==0xa2);
    rs485_remote_set(0,0); assert(active && emergency==3); /* finish in-flight half-duplex reply cleanly */
    tick=146; rs485_motor_poll(); rs485_remote_poll(); drain_tx(); assert(active && sent[1]==0x81 && sent[2]==1);
    tick=167; rs485_motor_poll(); rs485_remote_poll(); drain_tx(); assert(active && sent[1]==0x81 && sent[2]==2);
    assert(rs485_remote_faults()==3);
    rs485_remote_set(30000,-60000);
    tick=188; rs485_motor_poll(); rs485_remote_poll(); drain_tx();
    assert(sent[2]==1 && targets[0]==30000 && targets[1]==-60000);
    tick=209; rs485_motor_poll(); rs485_remote_poll(); drain_tx();
    assert(sent[2]==2 && sent[5]==0xa0 && sent[6]==0x15 && sent[7]==0xff && sent[8]==0xff);
    {
        const uint8_t feedback[]={0x3e,0xa2,2,7,0xe9,25,0,0,150,0,0x34,0x12,245};
        feed(feedback,sizeof(feedback)); rs485_motor_poll();
        assert(feedback_valid[1] && feedback_speed[1]==150 && feedback_encoder[1]==0x1234);
        assert(!(rs485_remote_faults()&2U));
        rs485_remote_diagnostics();
        tick+=501; assert(rs485_remote_faults()&2U); /* cached feedback expires */
    }
    rs485_remote_set(90001,-90001); assert(targets[0]==90000 && targets[1]==-90000);
    /* Measure a replaced target, validated reply, timeout and TX-stuck failure. */
    active=0; tx_busy=0; remote_owned=remote_session=1; remote_request=1; emergency=0; next_axis=0;
    targets[0]=sent_targets[0]=100; targets[1]=sent_targets[1]=100;
    target_pending[0]=target_pending[1]=0; rs485_remote_statistics(1);
    tick=1000; rs485_remote_set(200,100);
    tick=1003; rs485_remote_set(300,100);
    tick=1009; rs485_remote_poll(); drain_tx();
    assert(active && statistics[0].attempts==1 && statistics[0].overwritten==1);
    assert(statistics[0].wait_count==1 && statistics[0].wait_max==6 && statistics[0].wait_bins[1]==1);
    {
        const uint8_t feedback[]={0x3e,0xa2,1,7,0xe8,25,0,0,150,0,0x34,0x12,245};
        tick=1012; feed(feedback,sizeof(feedback));
        tick=1014; rs485_motor_poll();
        assert(statistics[0].replies==1 && statistics[0].reply_max==3 && statistics[0].reply_bins[0]==1);
    }
    sent_at[1]=1014;
    tick=1020; rs485_remote_set(400,100); rs485_remote_poll(); drain_tx();
    assert(statistics[0].attempts==2 && statistics[0].gap_max==11 && statistics[0].gap_bins[2]==1);
    tick=1040; rs485_motor_poll(); assert(statistics[0].timeouts==1);
    /* Non-blocking TX stuck >10ms aborts cleanly, drops RS485_DIR and increments tx_fail. */
    tick=1045; rs485_remote_set(500,100); rs485_remote_poll();
    assert(tx_busy && direction==1);
    tick=1054; rs485_motor_poll(); assert(tx_busy);
    tick=1055; rs485_motor_poll(); assert(!tx_busy && !active && direction==0 && statistics[0].tx_fail==1);
    /* Verify zero-crossing does not collide mid-reply and E-STOP waits RS485_MIN_GAP_MS. */
    tick=1060; rs485_remote_set(600,100); rs485_remote_poll(); drain_tx();
    assert(active); tick=1061; rs485_remote_set(0,100);
    assert(active && emergency==1);
    tick=1062; rs485_remote_set(-200,100); assert(!emergency);
    tick=1063; rs485_remote_stop(); assert(!active && statistics[0].preempted==1 && emergency==3);
    tick=1064; rs485_remote_poll(); assert(!active); /* bus-quiet guard */
    tick=1065; rs485_remote_poll(); drain_tx(); assert(active && sent[1]==0x81 && !target_pending[0]);
    /* E-STOP while TX is still shifting bytes finishes TX cleanly then drops active on TC. */
    active=0; emergency=0;
    tick=1070; rs485_remote_set(300,100); rs485_remote_poll();
    assert(tx_busy); rs485_remote_stop(); assert(tx_busy && abort_rx);
    drain_tx(); assert(!active && !abort_rx && emergency==3);
    active=0; emergency=0; target_pending[0]=0;
    sent_targets[0]=targets[0]=100; sent_at[1]=tick; next_axis=0;
    tick=0xfffffff8U; rs485_remote_set(200,100);
    tick=3; remote_tx_at=0; rs485_remote_poll(); drain_tx();
    assert(active && statistics[0].wait_max==11);
    tick=4; feed((const uint8_t[]){0x3e,0xa2,1,0,0},5); rs485_motor_poll();
    assert(statistics[0].invalid==1);
    rs485_remote_statistics(0); rs485_remote_statistics(1);
    assert(!statistics[0].attempts && !statistics[0].timeouts);
    puts("PASS: RS485 non-blocking TXE/TC ISR, RS485_DIR turnaround, signed speed, limits, timeout and E-STOP");
    return 0;
}
