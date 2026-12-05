#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "vision_track.h"
#include "sensors.h"
static sensors_range_sample_t range_sample;
static sensors_imu_sample_t imu_sample;
int sensors_imu_get(sensors_imu_sample_t *s) { *s=imu_sample; return s->valid; }
static uint8_t target_present;
void sensors_range_target(uint8_t valid) { target_present=valid; }
int sensors_range_get(sensors_range_sample_t *s) { *s=range_sample;return s->valid; }
static struct { uint32_t SR,DR,CR1,CR3; } uart;
static struct { uint32_t CR,NDTR; uintptr_t PAR,M0AR; } dma_rx, dma_tx;
static struct { uint32_t LISR,HISR,LIFCR,HIFCR; } dma2;
#define USART1 (&uart)
#define DMA2 (&dma2)
#define DMA2_Stream2 (&dma_rx)
#define DMA2_Stream7 (&dma_tx)
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U
#define USART_SR_FE 4U
#define USART_SR_NE 8U
#define USART_SR_PE 16U
#define USART_SR_IDLE 32U
#define USART_SR_TC 64U
#define USART_CR1_RXNEIE 1U
#define USART_CR1_PEIE 2U
#define USART_CR1_TXEIE 4U
#define USART_CR1_IDLEIE 8U
#define USART_CR3_EIE 1U
#define USART_CR3_DMAR 2U
#define USART_CR3_DMAT 4U
#define DMA_SxCR_EN 1U
#define DMA_SxCR_TEIE 4U
#define DMA_SxCR_HTIE 8U
#define DMA_SxCR_TCIE 16U
#define DMA_SxCR_DIR_0 64U
#define DMA_SxCR_CIRC 256U
#define DMA_SxCR_MINC 1024U
#define DMA_SxCR_PL_0 65536U
#define DMA_SxCR_PL_1 131072U
#define DMA_SxCR_CHSEL_Pos 25U
#define DMA_LIFCR_CFEIF2 1U
#define DMA_LIFCR_CDMEIF2 2U
#define DMA_LIFCR_CTEIF2 4U
#define DMA_LIFCR_CHTIF2 8U
#define DMA_LIFCR_CTCIF2 16U
#define DMA_HIFCR_CFEIF7 1U
#define DMA_HIFCR_CDMEIF7 2U
#define DMA_HIFCR_CTEIF7 4U
#define DMA_HIFCR_CHTIF7 8U
#define DMA_HIFCR_CTCIF7 16U
#define DMA_HISR_TEIF7 4U
#define DMA_HISR_TCIF7 16U
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define SET_BIT(r,b) ((r)|=(b))
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
#define __DMB() ((void)0)
static uint32_t tick,mask;
static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t __get_PRIMASK(void) { return mask; }
static void __disable_irq(void) { mask=1; }
static void __set_PRIMASK(uint32_t m) { mask=m; }
#include "vision_track_under_test.c"
#include "vision_uart_under_test.c"
static void dma_push_byte(uint8_t b)
{
    uint16_t idx = (uint16_t)((RX_SIZE - (dma_rx.NDTR % RX_SIZE)) % RX_SIZE);
    ((uint8_t *)dma_rx.M0AR)[idx] = b;
    dma_rx.NDTR = (dma_rx.NDTR > 1U) ? (dma_rx.NDTR - 1U) : RX_SIZE;
}
static void receive(const char *s)
{
    while (*s) dma_push_byte((uint8_t)*s++);
    uart.SR = USART_SR_IDLE;
    vision_uart_irq();
    uart.SR = 0;
}
static void drain_tx(char *line)
{
    unsigned int n = (unsigned int)dma_tx.NDTR;
    assert((dma_tx.CR & DMA_SxCR_EN) && (uart.CR3 & USART_CR3_DMAT) && n < 192U);
    memcpy(line, (const char *)dma_tx.M0AR, n);
    line[n] = 0;
    dma2.HISR = DMA_HISR_TCIF7;
    vision_uart_dma_tx_irq();
    dma2.HISR = 0;
    assert(!tx_len && !(dma_tx.CR & DMA_SxCR_EN) && !(uart.CR3 & USART_CR3_DMAT));
}
int main(void)
{
    unsigned int i;
    const char *obs="$DTRK,1,12,34,5678,24,1,1,1,510000,500000,500000,500000,200000,200000,900000*2134\r\n";
    vision_uart_init();
    assert((uart.CR1 == (USART_CR1_IDLEIE|USART_CR1_PEIE)) &&
           (uart.CR3 == (USART_CR3_DMAR|USART_CR3_EIE)) &&
           (dma_rx.CR & DMA_SxCR_EN) && dma_rx.NDTR == RX_SIZE);
    tick=10;receive(obs);assert(!state.have_seq);
    vision_uart_poll();assert(state.valid && state.received_ms==10 && !mask && target_present);
    tick=11;receive(obs);vision_uart_poll();assert(state.old_packets==1);
    uart.SR=USART_SR_ORE;vision_uart_irq();vision_uart_poll();assert(!state.valid && drops==1 && !target_present);
    assert(rx_ore==1 && !rx_fe && !rx_ne && !rx_pe && !rx_ring_full);
    assert(state.have_seq && state.accepted==1);
    vision_uart_init();tick=20;receive(obs);tick=500;vision_uart_poll();assert(!state.valid);
    vision_uart_init();receive(obs);vision_uart_poll();assert(state.valid);
    for (i=0;i<1100U;++i) {
        dma_push_byte('a');
        if (i==511U || i==1023U) vision_uart_dma_rx_irq();
    }
    vision_uart_dma_rx_irq();
    vision_uart_poll();assert(!state.valid && tail==head && drops>0 && rx_ring_full>0 && !rx_ore);
    dma_push_byte('x');
    uart.SR=USART_SR_FE|USART_SR_NE|USART_SR_PE;
    vision_uart_irq();vision_uart_poll();
    assert(rx_fe==1 && rx_ne==1 && rx_pe==1 && !state.valid);
    tick=600;vision_uart_init();
    for (i=0;obs[i];++i) {
        dma_push_byte((uint8_t)obs[i]);
        if (i==10) { uart.SR=USART_SR_NE; vision_uart_irq(); }
    }
    uart.SR=USART_SR_IDLE;vision_uart_irq();
    vision_uart_poll();assert(state.valid && state.accepted==1 && rx_ne==1 && rx_ne_buffered==1 && !drops);
    for (i=0;obs[i];++i) {
        dma_push_byte((uint8_t)(i==10?(obs[i]^1):obs[i]));
        if (i==10) { uart.SR=USART_SR_NE; vision_uart_irq(); }
    }
    uart.SR=USART_SR_IDLE;vision_uart_irq();
    vision_uart_poll();assert(!state.valid && state.accepted==1 && state.rejected==1 && rx_ne_buffered==2);
    uart.SR=USART_SR_NE;vision_uart_irq();vision_uart_poll();
    assert(drops==1 && !state.valid); /* noise without a received byte cannot be recovered */
    vision_uart_init();mask=1;vision_uart_poll();assert(mask==1);mask=0;
    {
        char wire[192];
        tick=1000;vision_uart_init();
        range_sample.enabled=range_sample.seen=range_sample.valid=1;
        range_sample.seq=7;range_sample.age_ms=24;range_sample.distance_dm=123;
        range_sample.function=137;range_sample.status=1;
        receive(obs);vision_uart_poll(); vision_uart_telemetry_poll();assert(state.valid && range_tx_frames==1);
        receive(obs);vision_uart_poll(); vision_uart_telemetry_poll();assert(state.old_packets==1); /* RX continues during TX */
        drain_tx(wire);assert(!strcmp(wire,"$DRNG,1,0,1000,7,24,1,1,1,12300,137,1*959B\r\n"));
        tick=1009;vision_uart_poll(); vision_uart_telemetry_poll();assert(range_tx_frames==1);
        tick=1100;range_sample.valid=0;range_sample.age_ms=1500;vision_uart_poll(); vision_uart_telemetry_poll();
        assert(range_tx_frames==2);tick=2100;vision_uart_poll(); vision_uart_telemetry_poll();assert(range_tx_frames==2); /* no queued backlog */
        drain_tx(wire);assert(!strcmp(wire,"$DRNG,1,1,1100,7,1500,1,1,0,0,137,1*5A6E\r\n"));
        vision_uart_poll(); vision_uart_telemetry_poll();assert(range_tx_frames==3);drain_tx(wire);
        tick=0xfffffff0U;vision_uart_init();vision_uart_poll(); vision_uart_telemetry_poll();drain_tx(wire);
        tick=84;vision_uart_poll(); vision_uart_telemetry_poll();assert(range_tx_frames==2);drain_tx(wire);
        mask=1;tick+=100;vision_uart_poll(); vision_uart_telemetry_poll();assert(mask==1);mask=0;drain_tx(wire);
        tick+=5; imu_sample.valid=1; imu_sample.acc_mg[2]=1000;
        imu_sample.sampled_ms=tick-3; imu_sample.gyro_mdps[0]=-42;
        receive(obs); vision_uart_poll(); vision_uart_telemetry_poll(); drain_tx(wire);
        {
            char expected[192];
            snprintf(expected,sizeof(expected),"DIMU,1,0,1,12,%lu,%lu,%lu,1,0,0,1000,-42,0,0,0,0,0",
                     (unsigned long)tick,(unsigned long)(tick-3),(unsigned long)tick);
            char frame[256];
            snprintf(frame,sizeof(frame),"$%s*%04X\r\n",expected,range_crc16(expected));
            assert(!strcmp(wire,frame));
        }
        tick+=3; vision_uart_poll(); vision_uart_telemetry_poll(); assert(!tx_len);
        imu_sample.valid=0; vision_uart_poll(); vision_uart_telemetry_poll(); drain_tx(wire); assert(imu_frames==2);
        tick=5000; vision_uart_init(); imu_sample.valid=1;
        for (i=0; i<1000; ++i,++tick) {
            if (!(i%10U)) imu_sample.sampled_ms=tick;
            vision_uart_telemetry_poll();
            if (tx_len) drain_tx(wire);
        }
        assert(imu_frames==100 && range_tx_frames==10);
        assert(range_crc16("123456789")==0x29b1);
    }
    vision_uart_diagnostics();
    puts("PASS: USART1 circular DMA RX, IDLE timestamping, error handling, DMA TX DRNG/DIMU");
    return 0;
}
