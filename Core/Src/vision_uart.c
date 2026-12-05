/* USART1 全双工 DMA：DMA2_Stream2 循环接收 Jetson 的 DTRK 视觉报文（配 IDLE 中断打戳），
 * DMA2_Stream7 发送 DRNG 测距和 DIMU 惯导报文，避免 MS41908 关中断窗口造成 ORE 溢出。 */
#include "vision_uart.h"
#include "vision_track.h"
#include "usart.h"
#include "sensors.h"
#include <stdint.h>
#include <stdio.h>
/* USART1 接收环的容量；DMA 硬件搬运到 dma_rx_buf，IDLE/DMA 中断和轮询转存到软件环。 */
#define RX_SIZE 1024U
#define DMA2_RX_CLEAR_ALL (DMA_LIFCR_CTCIF2|DMA_LIFCR_CHTIF2|DMA_LIFCR_CTEIF2|DMA_LIFCR_CDMEIF2|DMA_LIFCR_CFEIF2)
#define DMA2_TX_CLEAR_ALL (DMA_HIFCR_CTCIF7|DMA_HIFCR_CHTIF7|DMA_HIFCR_CTEIF7|DMA_HIFCR_CDMEIF7|DMA_HIFCR_CFEIF7)
/* DMA2_Stream2 循环接收硬件缓冲区。 */
static uint8_t dma_rx_buf[RX_SIZE];
static volatile uint16_t dma_rx_pos;
/* 保存 Jetson 输入字节。 */
static uint8_t bytes[RX_SIZE];
/* 与每个字节对应的 F407 本地接收时间，避免积压数据被误认为新数据。 */
static uint32_t arrivals[RX_SIZE];
/* 接收环写入和读取索引，分别由中断/搬运和任务更新。 */
static volatile uint16_t head,tail;
/* 记录需要丢弃当前组帧及观测的串口错误。 */
static volatile uint8_t fault;
/* 统计由于严重硬件错误或缓冲区满而丢弃的次数。 */
static volatile uint32_t drops;
/* 统计 USART1 硬件报告接收到的字节数。 */
static volatile uint32_t rx_bytes;
/* 接收错误分类：硬件溢出、帧、噪声、奇偶和软件环满；NE_BUFFERED 不代表报文已通过 CRC。 */
/* 分别统计硬件溢出、帧、噪声、奇偶错误和软件环满。 */
static volatile uint32_t rx_ore, rx_fe, rx_ne, rx_pe, rx_ring_full;
/* 统计带单独 NE 标志但仍送入接收环的字节；不代表 CRC 已通过。 */
static volatile uint32_t rx_ne_buffered;
static char tx_buffer[192];
static volatile uint16_t tx_len;
static uint32_t range_tx_at,range_tx_seq,range_tx_frames;
static volatile uint32_t tx_bytes;
static uint16_t range_crc16(const char *s)
{
    uint16_t crc=0xffffU; unsigned int j;
    while (*s) {
        crc^=(uint16_t)((uint16_t)(uint8_t)*s++<<8);
        for (j=0;j<8;++j) crc=(uint16_t)((crc&0x8000U)?((uint32_t)crc<<1)^0x1021U:(uint32_t)crc<<1);
    }
    return crc;
}
static uint32_t imu_last_sample, imu_report_at, imu_frames;
static uint8_t imu_last_valid;
static volatile uint8_t telemetry_ready;
typedef struct {
    uint32_t seq, received_ms;
    uint8_t have_seq;
} observation_echo_t;
static volatile observation_echo_t echo;

/* 将 DMA2_Stream2 新收到的字节转存到带到达时间戳的软件环；调用方须已关闭中断。 */
static void dma_rx_drain_locked(uint32_t now)
{
    uint16_t ndtr = (uint16_t)DMA2_Stream2->NDTR;
    uint16_t cur = (uint16_t)((RX_SIZE - (ndtr % RX_SIZE)) % RX_SIZE);
    while (dma_rx_pos != cur) {
        uint8_t b = dma_rx_buf[dma_rx_pos];
        uint16_t next = (uint16_t)((head + 1U) % RX_SIZE);
        dma_rx_pos = (uint16_t)((dma_rx_pos + 1U) % RX_SIZE);
        ++rx_bytes;
        if (next == tail) {
            ++rx_ring_full;
            fault = 1;
            ++drops;
        } else {
            bytes[head] = b;
            arrivals[head] = now;
            __DMB();
            head = next;
        }
    }
}

static int queue_frame(int n)
{
    int k;
    uint16_t crc, total;
    uint32_t mask;
    if (n<0 || (unsigned int)n+8U>=sizeof(tx_buffer)) return 0;
    crc=range_crc16(tx_buffer+1);
    k=snprintf(tx_buffer+n,sizeof(tx_buffer)-(unsigned int)n,"*%04X\r\n",(unsigned int)crc);
    if (k!=7) return 0;
    total=(uint16_t)(n+k);
    mask=__get_PRIMASK(); __disable_irq();
    if (tx_len) { __set_PRIMASK(mask); return 0; }
    CLEAR_BIT(DMA2_Stream7->CR, DMA_SxCR_EN);
    while (DMA2_Stream7->CR & DMA_SxCR_EN) {}
    DMA2->HIFCR = DMA2_TX_CLEAR_ALL;
    USART1->SR = ~USART_SR_TC;
    DMA2_Stream7->PAR = (uintptr_t)&USART1->DR;
    DMA2_Stream7->M0AR = (uintptr_t)tx_buffer;
    DMA2_Stream7->NDTR = total;
    tx_len = total;
    __DMB();
    DMA2_Stream7->CR = (4U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_0 |
                       DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_TCIE |
                       DMA_SxCR_TEIE | DMA_SxCR_EN;
    SET_BIT(USART1->CR3, USART_CR3_DMAT);
    __set_PRIMASK(mask);
    return 1;
}

/* Echo the accepted observation's receive timestamp for host/MCU clock mapping. */
static void imu_send_poll(uint32_t now)
{
    observation_echo_t anchor;
    uint32_t mask;
    sensors_imu_sample_t imu;
    int n;
    if (tx_len || (uint32_t)(now - imu_report_at) < 2U) return;
    sensors_imu_get(&imu);
    if (imu.valid == imu_last_valid &&
        (imu.valid ? imu.sampled_ms == imu_last_sample : (uint32_t)(now - imu_report_at) < SENSORS_IMU_PERIOD_MS)) return;
    mask = __get_PRIMASK(); __disable_irq();
    anchor = echo;
    __set_PRIMASK(mask);
    now = HAL_GetTick();
    n = snprintf(tx_buffer, sizeof(tx_buffer),
        "$DIMU,1,%lu,%u,%lu,%lu,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld",
        (unsigned long)imu_frames, anchor.have_seq, (unsigned long)anchor.seq, (unsigned long)anchor.received_ms,
        (unsigned long)imu.sampled_ms, (unsigned long)now, imu.valid,
        (long)imu.acc_mg[0], (long)imu.acc_mg[1], (long)imu.acc_mg[2],
        (long)imu.gyro_mdps[0], (long)imu.gyro_mdps[1], (long)imu.gyro_mdps[2],
        (long)imu.angle_mdeg[0], (long)imu.angle_mdeg[1], (long)imu.angle_mdeg[2]);
    if (queue_frame(n)) {
        ++imu_frames;
        imu_last_valid = imu.valid;
        imu_last_sample = imu.sampled_ms;
        imu_report_at = now;
    }
}
/* 约每 100ms 提交一条测距状态；前帧未发完时不堆积。距离无效必须依据 valid 判断。 */
static void range_send_poll(uint32_t now)
{
    sensors_range_sample_t sample; int n;
    if ((uint32_t)(now-range_tx_at)<100U || tx_len) return;
    sensors_range_get(&sample);
    n=snprintf(tx_buffer,sizeof(tx_buffer),"$DRNG,1,%lu,%lu,%lu,%lu,%u,%u,%u,%lu,%u,%u",
        (unsigned long)range_tx_seq,(unsigned long)now,(unsigned long)sample.seq,
        (unsigned long)sample.age_ms,sample.enabled,sample.seen,sample.valid,
        (unsigned long)(sample.valid?(uint32_t)sample.distance_dm*100U:0U),sample.function,sample.status);
    if (!queue_frame(n)) return;
    range_tx_at=now; ++range_tx_seq; ++range_tx_frames;
}
/* 镜头上电初始化期间彻底挂起 USART1 接收/发送中断与 DMA，防止 Jetson 120Hz 高速报文流干扰初始化。 */
void vision_uart_suspend(void)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    telemetry_ready=0;
    CLEAR_BIT(USART1->CR1,USART_CR1_RXNEIE|USART_CR1_IDLEIE|USART_CR1_PEIE|USART_CR1_TXEIE);
    CLEAR_BIT(USART1->CR3,USART_CR3_DMAR|USART_CR3_DMAT|USART_CR3_EIE);
    CLEAR_BIT(DMA2_Stream2->CR,DMA_SxCR_EN);
    while (DMA2_Stream2->CR & DMA_SxCR_EN) {}
    CLEAR_BIT(DMA2_Stream7->CR,DMA_SxCR_EN);
    while (DMA2_Stream7->CR & DMA_SxCR_EN) {}
    DMA2->LIFCR = DMA2_RX_CLEAR_ALL;
    DMA2->HIFCR = DMA2_TX_CLEAR_ALL;
    dma_rx_pos=0; head=tail=0; fault=0; tx_len=0;
    vision_track_reset();
    __set_PRIMASK(mask);
}

/* USART1 使用 DMA2_Stream2 循环接收 + IDLE/错误中断，DMA2_Stream7 发送遥测帧。 */
void vision_uart_init(void)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    CLEAR_BIT(USART1->CR1,USART_CR1_RXNEIE|USART_CR1_IDLEIE|USART_CR1_PEIE|USART_CR1_TXEIE);
    CLEAR_BIT(USART1->CR3,USART_CR3_DMAR|USART_CR3_DMAT|USART_CR3_EIE);
    CLEAR_BIT(DMA2_Stream2->CR,DMA_SxCR_EN);
    while (DMA2_Stream2->CR & DMA_SxCR_EN) {}
    CLEAR_BIT(DMA2_Stream7->CR,DMA_SxCR_EN);
    while (DMA2_Stream7->CR & DMA_SxCR_EN) {}
    DMA2->LIFCR = DMA2_RX_CLEAR_ALL;
    DMA2->HIFCR = DMA2_TX_CLEAR_ALL;
    /* 初始化接收环和基础串口统计。 */
    dma_rx_pos=0; head=tail=0; fault=0; drops=0; rx_bytes=0;
    /* 清空各类错误统计并初始化视觉协议解析器。 */
    rx_ore=rx_fe=rx_ne=rx_pe=rx_ring_full=rx_ne_buffered=0; vision_track_reset();
    /* 初始化遥测发送状态和统计值。 */
    tx_len=0; range_tx_seq=range_tx_frames=tx_bytes=0;
    /* 允许初始化后尽快发送第一条测距状态帧。 */
    range_tx_at=HAL_GetTick()-100U;
    imu_report_at=HAL_GetTick(); imu_last_sample=imu_frames=0; imu_last_valid=0;
    /* 清除 USART1 可能存在的残留状态标志。 */
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    /* 启动 DMA2_Stream2 循环接收 USART1->DR 到 dma_rx_buf。 */
    DMA2_Stream2->PAR = (uintptr_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uintptr_t)dma_rx_buf;
    DMA2_Stream2->NDTR = RX_SIZE;
    DMA2_Stream2->CR = (4U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_1 |
                       DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE |
                       DMA_SxCR_TCIE | DMA_SxCR_EN;
    SET_BIT(USART1->CR3,USART_CR3_DMAR|USART_CR3_EIE);
    SET_BIT(USART1->CR1,USART_CR1_IDLEIE|USART_CR1_PEIE);
    echo.have_seq=0; echo.seq=0; echo.received_ms=0;
    __DMB(); telemetry_ready=1;
    __set_PRIMASK(mask);
}
/* 处理 USART1 IDLE 空闲帧尾打戳与硬件错误中断；数据本体由 DMA2_Stream2 硬件搬运。 */
void vision_uart_irq(void)
{
    uint32_t sr=USART1->SR;
    uint32_t err=sr&(USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE);
    uint32_t now=HAL_GetTick();
    if (err) {
        uint32_t before=rx_bytes;
        volatile uint8_t dummy;
        dma_rx_drain_locked(now);
        dummy=(uint8_t)USART1->DR; (void)dummy;
        if (sr&USART_SR_ORE) ++rx_ore;
        if (sr&USART_SR_FE) ++rx_fe;
        if (sr&USART_SR_NE) ++rx_ne;
        if (sr&USART_SR_PE) ++rx_pe;
        if (sr&(USART_SR_ORE|USART_SR_FE|USART_SR_PE)) {
            uint16_t ndtr=(uint16_t)DMA2_Stream2->NDTR;
            dma_rx_pos=(uint16_t)((RX_SIZE-(ndtr%RX_SIZE))%RX_SIZE);
            fault=1; ++drops;
        } else if (sr&USART_SR_NE) {
            /* 单独 NE 且 DMA 已收到字节时保留供完整帧 CRC 验证；无字节时视为不可恢复噪声。 */
            if (rx_bytes!=before) ++rx_ne_buffered;
            else { fault=1; ++drops; }
        }
    } else if (sr&USART_SR_IDLE) {
        volatile uint8_t dummy=(uint8_t)USART1->DR; (void)dummy;
        dma_rx_drain_locked(now);
    }
}
/* DMA2_Stream2 半满/全满中断：及时转存软件环，避免长流式数据时落后。 */
void vision_uart_dma_rx_irq(void)
{
    DMA2->LIFCR = DMA2_RX_CLEAR_ALL;
    dma_rx_drain_locked(HAL_GetTick());
}
/* DMA2_Stream7 发送完成/错误中断：释放 tx_buffer 供下一条 $DIMU/$DRNG 使用。 */
void vision_uart_dma_tx_irq(void)
{
    uint32_t hisr = DMA2->HISR;
    if (hisr & (DMA_HISR_TCIF7 | DMA_HISR_TEIF7)) {
        DMA2->HIFCR = DMA2_TX_CLEAR_ALL;
        CLEAR_BIT(DMA2_Stream7->CR, DMA_SxCR_EN);
        CLEAR_BIT(USART1->CR3, USART_CR3_DMAT);
        if (hisr & DMA_HISR_TCIF7) tx_bytes += tx_len;
        __DMB();
        tx_len = 0;
    }
}
/* 从接收环读取字节及本地到达时间，解析视觉状态并通知测距任务，同时同步回声时间戳。 */
void vision_uart_poll(void)
{
    /* 限制每轮消费字节数，给 CAN 和电机调度留出运行时间。 */
    unsigned int budget=RX_SIZE;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    dma_rx_drain_locked(HAL_GetTick());
    __set_PRIMASK(mask);
    /* 在预算范围内读取接收环。 */
    while (budget--) {
        /* 准备当前字节、接收时间以及进入临界区前的中断屏蔽状态。 */
        uint8_t b; uint32_t at;
        mask=__get_PRIMASK();
        /* 短暂屏蔽中断，原子检查错误标志并取出一个字节。 */
        __disable_irq();
        /* 遇到严重接收错误时丢弃积压字节并使当前视觉观测失效。 */
        if (fault) { tail=head; fault=0; vision_track_fault(); }
        /* 接收环已空时恢复原中断状态并结束本轮读取。 */
        if (tail==head) { __set_PRIMASK(mask); break; }
        /* 取出最早字节及其接收时间，然后推进读取索引。 */
        b=bytes[tail]; at=arrivals[tail]; tail=(uint16_t)((tail+1U)%RX_SIZE);
        /* 恢复进入临界区之前的中断屏蔽状态。 */
        __set_PRIMASK(mask);
        /* 把字节和实际到达时刻交给 DTRK 协议解析器。 */
        vision_track_feed(b,at);
    }
    /* 根据当前本地时间更新半包和视觉观测超时。 */
    vision_track_poll(HAL_GetTick());
    /* 把有效目标状态通知 SensorTask，用于自动启动或关闭测距。 */
    sensors_range_target(vision_track_state()->valid);
    const vision_track_state_t *v = vision_track_state();
    mask = __get_PRIMASK(); __disable_irq();
    echo.seq=v->seq; echo.received_ms=v->received_ms; echo.have_seq=v->have_seq;
    __set_PRIMASK(mask);
}

/* Run after sampling, independently of LensTask work. Both packets share one TX owner. */
void vision_uart_telemetry_poll(void)
{
    if (!telemetry_ready) return;
    range_send_poll(HAL_GetTick());
    imu_send_poll(HAL_GetTick());
}
void vision_uart_diagnostics(void)
{
    const vision_track_state_t *s=vision_track_state();
    printf("VISION valid=%u status=%u seq=%lu track=%lu age=%lu rx_age=%lu cx=%lu cy=%lu w=%lu h=%lu\r\n",
        s->valid,s->status,(unsigned long)s->seq,(unsigned long)s->track_id,
        (unsigned long)s->age_ms,(unsigned long)(HAL_GetTick()-s->received_ms),
        (unsigned long)s->cx,(unsigned long)s->cy,(unsigned long)s->width,(unsigned long)s->height);
    printf("VISION OK=%lu BAD=%lu OLD=%lu UART_DROP=%lu UART_BYTES=%lu\r\n",
        (unsigned long)s->accepted,(unsigned long)s->rejected,(unsigned long)s->old_packets,
        (unsigned long)drops,(unsigned long)rx_bytes);
    printf("VISION_RX ORE=%lu FE=%lu NE=%lu PE=%lu RING_FULL=%lu\r\n",
        (unsigned long)rx_ore,(unsigned long)rx_fe,(unsigned long)rx_ne,
        (unsigned long)rx_pe,(unsigned long)rx_ring_full);
    printf("VISION_RX NE_BUFFERED=%lu\r\n",(unsigned long)rx_ne_buffered);
    printf("UART_TX range=%lu imu=%lu bytes=%lu busy=%u\r\n",(unsigned long)range_tx_frames,
        (unsigned long)imu_frames,(unsigned long)tx_bytes,tx_len!=0);
}
