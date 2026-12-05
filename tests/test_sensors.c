#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sensors.h"
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
static int critical;
#define taskENTER_CRITICAL() (++critical)
#define taskEXIT_CRITICAL() (--critical)
#define __DMB() ((void)0)
static struct { uint32_t SR,DR,CR1,CR3; } uart;
#define USART2 (&uart)
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U
#define USART_SR_FE 4U
#define USART_SR_NE 8U
#define USART_SR_PE 16U
#define USART_CR1_RXNEIE 1U
#define USART_CR1_PEIE 2U
#define USART_CR3_EIE 1U
#define SET_BIT(r,b) ((r)|=(b))
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
#define RANGE_EN_GPIO_Port 0
#define RANGE_EN_Pin 0
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define USART2_IRQn 0
#define I2C_MEMADD_SIZE_8BIT 1
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
typedef int HAL_StatusTypeDef;
static int hi2c1,huart2;
static uint8_t imu_bytes[24];
static int read_fail,reads,tx_count,i2c_recoveries;
static uint32_t read_duration;
static uint8_t last_range_cmd;
static uint32_t HAL_I2C_GetError(int *h) { (void)h;return read_fail?4U:0U; }
static void i2c1_bus_recover(void) { ++i2c_recoveries; }
static void HAL_GPIO_WritePin(int p,int b,int v) { (void)p;(void)b;(void)v; }
static void HAL_NVIC_SetPriority(int a,int b,int c) { (void)a;(void)b;(void)c; }
static void HAL_NVIC_EnableIRQ(int a) { (void)a; }
static int HAL_UART_Transmit(int *h,uint8_t *b,int n,int timeout)
{ (void)h;(void)n;(void)timeout;last_range_cmd=b[2];++tx_count;return 0; }
static int HAL_I2C_Mem_Read(int *h,int address,int reg,int mode,uint8_t *b,int n,int timeout)
{
    (void)h;(void)mode;(void)timeout;
    assert(!critical && address==0xa0 && reg==0x34 && n==24);
    tick+=read_duration;
    ++reads;memcpy(b,imu_bytes,24);return read_fail;
}
#include "sensors_under_test.c"
static void word(unsigned int index,int16_t value)
{ imu_bytes[index*2]=(uint8_t)value;imu_bytes[index*2+1]=(uint8_t)((uint16_t)value>>8); }
int main(void)
{
    sensors_imu_sample_t s;int before;
    sensors_init();assert(!sensors_imu_get(&s));
    word(3,16384);word(4,-16384);word(5,-32768);word(9,16384);word(10,-16384);word(11,8192);
    sensors_poll();assert(sensors_imu_get(&s));
    assert(s.gyro_mdps[0]==1000000 && s.gyro_mdps[1]==-1000000 && s.gyro_mdps[2]==-2000000);
    assert(s.angle_mdeg[0]==90000 && s.angle_mdeg[1]==-90000 && s.angle_mdeg[2]==45000);
    tick=9;sensors_poll();assert(reads==1);tick=10;sensors_poll();assert(reads==2);
    read_fail=HAL_ERROR;tick=40;sensors_poll();assert(!sensors_imu_get(&s));
    assert(state.imu_error==4U && state.imu_failures==1 && state.imu_reads==3 && i2c_recoveries==0);
    tick=139;sensors_poll();assert(reads==3);
    /* Second consecutive failure triggers I2C1 bus recovery. */
    tick=140;sensors_poll();assert(i2c_recoveries==1 && state.imu_recoveries==1);
    read_fail=HAL_BUSY;tick=240;sensors_poll();assert(i2c_recoveries==2 && state.imu_recoveries==2);
    read_fail=HAL_OK;tick=340;sensors_poll();assert(sensors_imu_get(&s));
    tick=441;assert(!sensors_imu_get(&s));
    sensors_command("RANGE ON");sensors_poll();before=reads;
    sensors_command("RANGE START");tick=461;sensors_poll();assert(reads==before+1 && !tx_count);
    tick=691;sensors_poll();assert(tx_count==1); /* warmup did not block IMU sampling */
    {
        sensors_range_sample_t range;
        uint8_t reply[]={0x55,0xaa,0x89,1,0xff,0,123,3};unsigned int i;
        for (i=0;i<8;++i) consume(reply[i]);
        sensors_poll();
        assert(sensors_range_get(&range) && range.seq==1 && range.distance_dm==123 && range.function==0x89);
        tick=1691;assert(sensors_range_get(&range));
        tick=1692;assert(!sensors_range_get(&range) && !range.distance_dm && range.age_ms==1001);
        sensors_command("RANGE OFF");sensors_poll();assert(!sensors_range_get(&range) && !range.enabled);
    }
    tick=0xfffffff0U;state.imu_at=tick;state.imu_ok=state.imu_seen=1;
    tick=5;assert(sensors_imu_get(&s));assert(!critical);
    /* Simulate a fresh automatic session, independent of manual command tests above. */
    memset(&state,0,sizeof(state));range_auto_inhibit=range_auto_owned=range_auto_running=range_had_target=range_retry=0;
    pending=0;tick=2000;imu_next=tick;before=tx_count;
    sensors_range_target(1);sensors_poll();assert(state.enabled && tx_count==before);
    tick=2249;sensors_range_target(1);sensors_poll();assert(tx_count==before);
    tick=2250;sensors_range_target(1);sensors_poll();assert(tx_count==before+1 && last_range_cmd==0x89 && range_auto_running);
    tick=2300;sensors_range_target(1);sensors_poll();assert(tx_count==before+1);
    tick=2350;sensors_range_target(0);sensors_poll();assert(state.enabled);
    tick=2799;sensors_range_target(0);sensors_poll();assert(state.enabled);
    tick=2800;sensors_range_target(0);sensors_poll();assert(!state.enabled);
    tick=3000;sensors_range_target(1);sensors_poll();assert(state.enabled);
    tick=3250;sensors_range_target(1);sensors_poll();assert(range_auto_running && tx_count==before+2);
    sensors_command("RANGE OFF");sensors_poll();assert(!state.enabled);
    tick=3300;sensors_range_target(1);sensors_poll();assert(!state.enabled); /* manual stop wins */
    tick=3800;sensors_range_target(0);sensors_poll();
    tick=3801;sensors_range_target(1);sensors_poll();assert(state.enabled); /* reacquisition rearms */
    tick=3902;sensors_poll();assert(!range_auto_running); /* expired target publication cannot start */
    tick=4401;sensors_poll();assert(!state.enabled);
    /* Three milliseconds on I2C must still yield 100 distinct samples in one second. */
    tick=0xffffff00U; imu_next=tick; read_duration=3; before=reads;
    for (unsigned int slot=0; slot<100; ++slot) {
        uint32_t start=0xffffff00U+slot*10U;
        tick=start; sensors_poll(); assert(reads==before+(int)slot+1);
        assert(sensors_imu_get(&s) && s.sampled_ms==start+3U);
        tick=start+9U; sensors_poll(); assert(reads==before+(int)slot+1);
    }
    puts("PASS: IMU units, signed extremes, 100Hz polling, I2C failure/backoff, atomic freshness, wrap and range warmup");
    return 0;
}
