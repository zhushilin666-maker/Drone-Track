/* SensorTask 独占 I2C1 的 JY901S 读取及 USART2 测距发送；其他任务通过快照访问结果。 */
#include "sensors.h"
#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>

/* SensorTask alone owns I2C and USART2 transmissions. USART6 prints snapshots
 * in LensTask, preserving the debug console's single-producer contract. */
typedef struct {
    int16_t raw[12];
    uint32_t imu_at, range_at, frames, bad, drops;
    uint32_t imu_reads, imu_failures, imu_error, imu_recoveries;
    uint8_t imu_status;
    uint32_t range_seq;
    uint8_t range_function, range_status;
    uint16_t distance;
    uint8_t imu_ok, imu_seen, range_seen, range_valid, function, sta;
    uint8_t enabled, tx_ok;
} SensorState;
static SensorState state;
static volatile uint8_t ring[128], head, tail, pending, ready;
static volatile uint32_t dropped;
static uint8_t frame[8], used;
static uint32_t imu_next;
static uint8_t imu_consec_fail;
static uint32_t range_power_at;
static sensors_range_sample_t range_snapshot;
static volatile uint8_t target_valid, range_auto_inhibit;
static volatile uint32_t target_at;
static uint8_t range_auto_owned,range_auto_running,range_had_target,range_retry;
static uint32_t range_target_last,range_attempt_at;
/* 由 LensTask 发布视觉目标有效性；不在此处直接操作测距设备。 */
void sensors_range_target(uint8_t valid)
{
    taskENTER_CRITICAL(); target_valid=valid; target_at=HAL_GetTick(); taskEXIT_CRITICAL();
}
/* 复制测距快照并检查使能、测量状态和本地年龄；无效时距离清零。 */
int sensors_range_get(sensors_range_sample_t *sample)
{
    taskENTER_CRITICAL(); *sample=range_snapshot; taskEXIT_CRITICAL();
    sample->age_ms=sample->seen?HAL_GetTick()-sample->sampled_ms:0xffffffffU;
    sample->valid=(uint8_t)(sample->enabled && sample->seen && sample->valid &&
        sample->age_ms<=SENSORS_RANGE_TIMEOUT_MS);
    if (!sample->valid) sample->distance_dm=0;
    return sample->valid;
}

/* 读取原子快照并换算角速度 mdps、欧拉角 mdeg；读取失败或超时的数据不可用于反馈。 */
int sensors_imu_get(sensors_imu_sample_t *sample)
{
    int16_t raw[12]; uint8_t ok; unsigned int i;
    taskENTER_CRITICAL();
    memcpy(raw,state.raw,sizeof(raw));
    sample->sampled_ms=state.imu_at; ok=state.imu_ok && state.imu_seen;
    taskEXIT_CRITICAL();
    for (i=0;i<3;++i) {
        sample->acc_mg[i]=(int32_t)raw[i]*16000/32768;
        sample->gyro_mdps[i]=(int32_t)((int64_t)raw[3+i]*2000000/32768);
        sample->angle_mdeg[i]=(int32_t)((int64_t)raw[9+i]*180000/32768);
    }
    sample->valid=(uint8_t)(ok && (uint32_t)(HAL_GetTick()-sample->sampled_ms)<=SENSORS_IMU_TIMEOUT_MS);
    return sample->valid;
}

void sensors_uart_irq(void)
{
    uint32_t sr=USART2->SR;
    if (sr & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) {
        uint8_t c=(uint8_t)USART2->DR;
        uint8_t next=(uint8_t)((head+1U)%128U);
        if (sr & (USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) { ++dropped; return; }
        if (sr & USART_SR_RXNE) {
            if (next==tail) ++dropped;
            else { ring[head]=c; __DMB(); head=next; }
        }
    }
}

void sensors_init(void)
{
    HAL_GPIO_WritePin(RANGE_EN_GPIO_Port,RANGE_EN_Pin,GPIO_PIN_RESET);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    HAL_NVIC_SetPriority(USART2_IRQn,5,0); HAL_NVIC_EnableIRQ(USART2_IRQn);
    SET_BIT(USART2->CR1,USART_CR1_RXNEIE|USART_CR1_PEIE);
    SET_BIT(USART2->CR3,USART_CR3_EIE);
    imu_next=HAL_GetTick();
    ready=1;
}

/* 解析测距模块的 8 字节回复：检查帧头和字节和，出错后滑动重同步。 */
static void consume(uint8_t c)
{
    uint8_t i,sum=0;
    frame[used++]=c;
    if (used==1 && c!=0x55) { used=0; return; }
    if (used==2 && c!=0xaa) { used=c==0x55?1:0; return; }
    if (used<8) return;
    for(i=0;i<7;++i) sum=(uint8_t)(sum+frame[i]);
    if (sum!=frame[7]) {
        ++state.bad;
        memmove(frame,frame+1,7); used=7;
        while(used && (frame[0]!=0x55 || (used>1 && frame[1]!=0xaa))) {
            --used; memmove(frame,frame+1,used);
        }
        return;
    }
    ++state.frames;
    state.function=frame[2]; state.sta=frame[3];
    if(frame[2]==0x88 || frame[2]==0x89) {
        ++state.range_seq; state.range_function=frame[2]; state.range_status=frame[3];
        state.range_seen=1; state.range_at=HAL_GetTick();
        state.range_valid=frame[3]==1;
        state.distance=(uint16_t)(((uint16_t)frame[5]<<8)|frame[6]);
    }
    used=0;
}

/* 处理测距接收、目标触发状态机、手动命令和 IMU 采样；完成后原子发布测距快照。
 * 目标出现时开启模块，预热至少 250ms 后开始连续测距；丢失约 500ms 后关闭自动接管的模块。 */
void sensors_poll(void)
{
    uint8_t cmd,i,bytes[24],good,manual,auto_cmd=0,queued; uint32_t now=HAL_GetTick();
    taskENTER_CRITICAL();
    if (state.drops!=dropped) { state.drops=dropped; used=0; tail=head; state.range_valid=0; }
    while(tail!=head) {
        uint8_t c=ring[tail]; tail=(uint8_t)((tail+1U)%128U); consume(c);
    }
    good=target_valid && (uint32_t)(now-target_at)<=100U;
    cmd=pending; queued=pending;
    if (cmd>2 && (uint32_t)(now-range_power_at)<250U) cmd=0;
    else pending=0;
    taskEXIT_CRITICAL();
    /* 手动命令优先；手动操作抑制当前目标期间的自动接管，目标丢失后重新识别才恢复。 */
    manual=cmd!=0;
    if (good) { range_target_last=now; range_had_target=1; }
    else if (range_had_target && (uint32_t)(now-range_target_last)>=500U) {
        range_had_target=0; range_retry=0;
        taskENTER_CRITICAL(); range_auto_inhibit=0; taskEXIT_CRITICAL();
        if (!queued && range_auto_owned) { cmd=2; auto_cmd=1;range_auto_owned=0;range_auto_running=0; }
    }
    if (!queued && !cmd && good && !range_auto_inhibit) {
        if (!state.enabled) { cmd=1;auto_cmd=1;range_auto_owned=1;range_auto_running=0;range_retry=0; }
        else if (!range_auto_running && (uint32_t)(now-range_power_at)>=250U &&
            (!range_retry || (uint32_t)(now-range_attempt_at)>=500U)) {
            cmd=0x89;auto_cmd=1;range_auto_owned=1;
        }
    }
    if (manual) { range_auto_owned=0; range_auto_running=0; }
    if(cmd) {
        if(cmd==1) {
            HAL_GPIO_WritePin(RANGE_EN_GPIO_Port,RANGE_EN_Pin,GPIO_PIN_SET);
            taskENTER_CRITICAL();
            state.enabled=1; state.range_seen=state.range_valid=0;
            range_power_at=HAL_GetTick(); /* Keep sampling IMU during sensor warmup. */
            taskEXIT_CRITICAL();
        } else if(cmd==2) {
            HAL_GPIO_WritePin(RANGE_EN_GPIO_Port,RANGE_EN_Pin,GPIO_PIN_RESET);
            taskENTER_CRITICAL();
            state.enabled=state.range_valid=0; used=0; tail=head;
            taskEXIT_CRITICAL();
        } else if(state.enabled) {
            uint8_t tx[8]={0x55,0xaa,0,0xff,0xff,0xff,0xff,0};
            uint8_t ok;
            tx[2]=cmd; tx[7]=(uint8_t)(cmd-4U);
            ok=(uint8_t)(HAL_UART_Transmit(&huart2,tx,8,20)==HAL_OK);
            taskENTER_CRITICAL();
            state.tx_ok=ok;
            if (auto_cmd && cmd==0x89) {
                range_auto_running=ok; range_attempt_at=HAL_GetTick();range_retry=1;
            }
            if(cmd==0x88 || cmd==0x89 || cmd==0x8e) state.range_valid=0;
            taskEXIT_CRITICAL();
        }
    }
    /* 从 JY901S 的 I2C 0x50、寄存器 0x34 读取 24 字节；正常按 10ms 绝对节拍启动读取，失败退避 100ms 并自动解救总线。 */
    now=HAL_GetTick();
    if ((int32_t)(now-imu_next)>=0) {
        HAL_StatusTypeDef ret=HAL_I2C_Mem_Read(&hi2c1,0x50U<<1,0x34,I2C_MEMADD_SIZE_8BIT,bytes,24,10);
        uint32_t err=HAL_I2C_GetError(&hi2c1);
        uint8_t need_recover=0;
        if (ret==HAL_OK) {
            imu_consec_fail=0;
        } else {
            if (imu_consec_fail<255U) ++imu_consec_fail;
            if (ret==HAL_BUSY || imu_consec_fail>=2U) {
                i2c1_bus_recover();
                imu_consec_fail=0;
                need_recover=1;
            }
        }
        taskENTER_CRITICAL();
        state.imu_ok=ret==HAL_OK;
        ++state.imu_reads;
        if (ret!=HAL_OK) ++state.imu_failures;
        if (need_recover) ++state.imu_recoveries;
        state.imu_status=(uint8_t)ret;
        state.imu_error=err;
        if(ret==HAL_OK) {
            for(i=0;i<12;++i) state.raw[i]=(int16_t)((uint16_t)bytes[i*2]|((uint16_t)bytes[i*2+1]<<8));
            state.imu_seen=1; state.imu_at=HAL_GetTick();
        }
        taskEXIT_CRITICAL();
        uint32_t finished = HAL_GetTick();
        if (ret == HAL_OK) {
            /* Advance to the next future slot, skipping deadlines missed during a stall. */
            uint32_t slots = (finished - imu_next) / SENSORS_IMU_PERIOD_MS + 1U;
            imu_next += slots * SENSORS_IMU_PERIOD_MS;
        } else {
            imu_next = finished + 100U;
        }
    }
    /* Publish a coherent snapshot after all SensorTask updates. */
    taskENTER_CRITICAL();
    range_snapshot.seq=state.range_seq; range_snapshot.sampled_ms=state.range_at;
    range_snapshot.distance_dm=state.distance; range_snapshot.enabled=state.enabled;
    range_snapshot.seen=state.range_seen; range_snapshot.valid=state.range_valid;
    range_snapshot.function=state.range_function; range_snapshot.status=state.range_status;
    taskEXIT_CRITICAL();
}

int sensors_command(const char *line)
{
    SensorState s; uint8_t cmd=0;
    if(strcmp(line,"IMU") && strncmp(line,"IMU ",4) && strcmp(line,"RANGE") && strncmp(line,"RANGE ",6)) return 0;
    taskENTER_CRITICAL(); s=state; taskEXIT_CRITICAL();
    if(!strcmp(line,"IMU") || !strcmp(line,"IMU STATUS")) {
        printf("IMU I2C=0x50 %s seen=%u age_ms=%lu\r\n",s.imu_ok?"OK":"ERR",s.imu_seen,(unsigned long)(s.imu_seen?HAL_GetTick()-s.imu_at:0));
        printf("IMU HAL=%u ERROR=0x%08lX reads=%lu failures=%lu recoveries=%lu\r\n",
            s.imu_status,(unsigned long)s.imu_error,(unsigned long)s.imu_reads,
            (unsigned long)s.imu_failures,(unsigned long)s.imu_recoveries);
        if(s.imu_seen) {
            printf("ACC_mg=%ld,%ld,%ld GYRO_mdps=%ld,%ld,%ld\r\n",
                (long)s.raw[0]*16000/32768,(long)s.raw[1]*16000/32768,(long)s.raw[2]*16000/32768,
                (long)((int64_t)s.raw[3]*2000000/32768),(long)((int64_t)s.raw[4]*2000000/32768),(long)((int64_t)s.raw[5]*2000000/32768));
            printf("ANGLE_mdeg=%ld,%ld,%ld (roll,pitch,yaw)\r\n",
                (long)((int64_t)s.raw[9]*180000/32768),(long)((int64_t)s.raw[10]*180000/32768),(long)((int64_t)s.raw[11]*180000/32768));
        }
    } else if(!strcmp(line,"RANGE") || !strcmp(line,"RANGE STATUS")) {
        printf("RANGE enabled=%u valid=%u seen=%u distance_dm=%u age_ms=%lu func=%02X sta=%02X tx_ok=%u frames=%lu bad=%lu drops=%lu\r\n",
            s.enabled,s.range_valid,s.range_seen,s.distance,(unsigned long)(s.range_seen?HAL_GetTick()-s.range_at:0),s.function,s.sta,s.tx_ok,
            (unsigned long)s.frames,(unsigned long)s.bad,(unsigned long)s.drops);
    } else {
        if(!strcmp(line,"RANGE ON")) cmd=1;
        else if(!strcmp(line,"RANGE OFF")) cmd=2;
        else if(!strcmp(line,"RANGE SINGLE")) cmd=0x88;
        else if(!strcmp(line,"RANGE START")) cmd=0x89;
        else if(!strcmp(line,"RANGE STOP")) cmd=0x8e;
        else { printf("ERR SENSOR COMMAND\r\n"); return 1; }
        taskENTER_CRITICAL();
        if(!ready || pending || (cmd>2 && !state.enabled)) cmd=0;
        else { pending=cmd; range_auto_inhibit=1; }
        taskEXIT_CRITICAL();
        printf(cmd?"SENSOR QUEUED\r\n":"ERR SENSOR BUSY/OFF\r\n");
    }
    return 1;
}
