/* USART3 半双工 RS485：ID1 俯仰、ID2 水平；目标速度按电机轴 0.01°/s 保存。 */
#include "rs485_motor.h"
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <stdint.h>

/* One request at a time. TX uses non-blocking TXE+TC interrupts so LensTask
 * never busy-waits ~0.9ms per frame and RS485_DIR drops right at the stop bit.
 * RX interrupt captures replies arriving within 0.25ms. */
#define RS485_MIN_GAP_MS 2U
static uint8_t tx_buf[18];
static volatile uint8_t tx_len, tx_pos, tx_busy, abort_rx;
static volatile uint32_t tx_started, started;
static volatile uint8_t rx[32], rxlen, active, rxerror;
static uint8_t request_id, request_cmd;
static uint8_t remote_owned, remote_session, remote_request, next_axis, emergency;
static int32_t targets[2], sent_targets[2];
static int16_t feedback_speed[2];
static uint16_t feedback_encoder[2];
static uint32_t sent_at[2], feedback_at[2], remote_tx_at;
static uint8_t feedback_valid[2], feedback_temp[2], faults=3;
static volatile uint32_t rx_last_ms;

typedef struct {
    uint32_t attempts, tx_fail, replies, timeouts, invalid, preempted, overwritten;
    uint32_t wait_count, wait_max, wait_bins[4];
    uint32_t gap_count, gap_max, gap_bins[4], last_attempt;
    uint32_t reply_count, reply_max, reply_bins[4];
    uint8_t have_attempt;
} rs485_axis_stats_t;
static rs485_axis_stats_t statistics[2];
static uint32_t pending_since[2];
static uint8_t target_pending[2];

/* Millisecond buckets: 0..5, 6..10, 11..20 and >20. */
static void record_timing(uint32_t ms, uint32_t *count, uint32_t *maximum, uint32_t bins[4])
{
    unsigned int bucket=ms<=5U?0U:ms<=10U?1U:ms<=20U?2U:3U;
    ++*count;
    if (ms>*maximum) *maximum=ms;
    ++bins[bucket];
}

static void record_preemption(void)
{
    if (active && remote_request && request_cmd==0xa2 && request_id>=1U && request_id<=2U)
        ++statistics[request_id-1U].preempted;
}

void rs485_motor_init(void)
{
    tx_busy = tx_len = tx_pos = abort_rx = 0;
    active = rxlen = rxerror = 0;
    CLEAR_BIT(USART3->CR1, USART_CR1_TXEIE | USART_CR1_TCIE);
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    SET_BIT(USART3->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
    SET_BIT(USART3->CR3, USART_CR3_EIE);
}

/* 非阻塞 TXE/TC 发送及精确半双工方向切换；接收阶段只在事务有效时缓存电机回复。 */
void rs485_motor_irq(void)
{
    uint32_t sr = USART3->SR;
    uint32_t cr1 = USART3->CR1;
    if (tx_busy) {
        if ((sr & USART_SR_TXE) && (cr1 & USART_CR1_TXEIE)) {
            if (tx_pos < tx_len) {
                USART3->DR = tx_buf[tx_pos++];
            }
            if (tx_pos >= tx_len) {
                CLEAR_BIT(USART3->CR1, USART_CR1_TXEIE);
                SET_BIT(USART3->CR1, USART_CR1_TCIE);
            }
        }
        if ((sr & USART_SR_TC) && (cr1 & USART_CR1_TCIE)) {
            CLEAR_BIT(USART3->CR1, USART_CR1_TCIE);
            USART3->SR = ~USART_SR_TC;
            HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
            if (USART3->SR & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
                volatile uint8_t dummy = (uint8_t)USART3->DR;
                (void)dummy;
            }
            started = HAL_GetTick();
            tx_busy = 0;
            if (abort_rx) {
                abort_rx = 0;
                active = 0;
                remote_tx_at = started;
            }
        }
        return;
    }
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        uint8_t c = (uint8_t)USART3->DR;
        if (active) {
            if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) rxerror = 1;
            if (sr & USART_SR_RXNE) {
                if (rxlen < sizeof(rx)) { rx[rxlen++] = c; rx_last_ms=HAL_GetTick(); }
                else rxerror = 1;
            }
        }
    }
}

/* 组装请求并通过 TXE/TC 中断非阻塞发送，发送完在 TC 中断里即时切回接收；任一时刻最多一个请求在途。 */
static int send_request(uint8_t id, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t i, sum = 0, total = (uint8_t)(5U + len + (len != 0U));
    uint32_t mask, now;
    if (active || tx_busy) return 0;
    tx_buf[0] = 0x3e; tx_buf[1] = cmd; tx_buf[2] = id; tx_buf[3] = len;
    tx_buf[4] = (uint8_t)(tx_buf[0] + cmd + id + len);
    for (i = 0; i < len; ++i) { tx_buf[5+i] = data[i]; sum = (uint8_t)(sum + data[i]); }
    if (len) tx_buf[5+len] = sum;
    now = HAL_GetTick();
    if (remote_request && cmd==0xa2 && id>=1U && id<=2U) {
        rs485_axis_stats_t *stats=&statistics[id-1U];
        if (stats->have_attempt)
            record_timing(now-stats->last_attempt,&stats->gap_count,&stats->gap_max,stats->gap_bins);
        stats->last_attempt=now; stats->have_attempt=1; ++stats->attempts;
        if (target_pending[id-1U]) {
            record_timing(now-pending_since[id-1U],&stats->wait_count,&stats->wait_max,stats->wait_bins);
            target_pending[id-1U]=0;
        }
    }
    mask = __get_PRIMASK();
    __disable_irq();
    request_id = id; request_cmd = cmd; rxlen = 0; rxerror = 0; abort_rx = 0;
    tx_len = total; tx_pos = 0; tx_busy = 1; active = 1;
    tx_started = started = now;
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    USART3->SR = ~USART_SR_TC;
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_SET);
    SET_BIT(USART3->CR1, USART_CR1_TXEIE);
    __set_PRIMASK(mask);
    if (!remote_request) printf("RS SENT id=%u cmd=%02X; waiting for reply\r\n", id, cmd);
    return 1;
}

/* 按帧头、地址、命令、长度及校验和检查回复；通过后才更新相应电机反馈。 */
void rs485_motor_poll(void)
{
    uint8_t n, len, i, sum, local[32], bad;
    uint32_t last_byte_at, mask;
    if (!active) return;
    mask = __get_PRIMASK();
    __disable_irq();
    if (tx_busy) {
        if ((uint32_t)(HAL_GetTick() - tx_started) < 10U) { __set_PRIMASK(mask); return; }
        CLEAR_BIT(USART3->CR1, USART_CR1_TXEIE | USART_CR1_TCIE);
        HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
        tx_busy = 0; active = 0; abort_rx = 0;
        __set_PRIMASK(mask);
        if (remote_request && request_cmd==0xa2 && request_id>=1U && request_id<=2U)
            ++statistics[request_id-1U].tx_fail;
        printf("RS TX ERROR\r\n");
        return;
    }
    n = rxlen; bad = rxerror; last_byte_at=rx_last_ms;
    if (n < 5 && !bad && (uint32_t)(HAL_GetTick() - started) < (remote_request?20U:100U)) { __set_PRIMASK(mask); return; }
    if (n >= 5 && rx[3] <= 26U && n < (uint8_t)(5U + rx[3] + (rx[3] != 0U)) &&
        !bad && (uint32_t)(HAL_GetTick() - started) < (remote_request?20U:100U)) { __set_PRIMASK(mask); return; }
    for (i = 0; i < n; ++i) local[i] = rx[i];
    active = 0;
    __set_PRIMASK(mask);
    if (remote_request) faults |= (uint8_t)(1U<<(request_id-1));
    if (!n) {
        if (remote_request && request_cmd==0xa2) ++statistics[request_id-1U].timeouts;
        printf("RS TIMEOUT id=%u cmd=%02X (motion may have executed)\r\n", request_id, request_cmd); return;
    }
    if (bad || n < 5 || local[0] != 0x3e || local[1] != request_cmd || local[2] != request_id ||
        local[4] != (uint8_t)(local[0]+local[1]+local[2]+local[3])) {
        if (remote_request && request_cmd==0xa2) {
            if (!bad && n<5U && (uint32_t)(HAL_GetTick()-started)>=20U) ++statistics[request_id-1U].timeouts;
            else ++statistics[request_id-1U].invalid;
        }
        printf("RS BAD REPLY id=%u cmd=%02X bytes=%u\r\n", request_id, request_cmd, n); return;
    }
    len = local[3];
    if (len > 26U || n != (uint8_t)(5U+len+(len != 0U))) {
        if (remote_request && request_cmd==0xa2) {
            if (len<=26U && n<(uint8_t)(5U+len+(len!=0U)) && (uint32_t)(HAL_GetTick()-started)>=20U)
                ++statistics[request_id-1U].timeouts;
            else ++statistics[request_id-1U].invalid;
        }
        printf("RS BAD LENGTH %u/%u\r\n", n, len); return;
    }
    sum = 0; for (i = 0; i < len; ++i) sum = (uint8_t)(sum + local[5+i]);
    if (len && sum != local[5+len]) {
        if (remote_request && request_cmd==0xa2) ++statistics[request_id-1U].invalid;
        printf("RS BAD CHECKSUM\r\n"); return;
    }
    if (remote_request && request_cmd==0xa2) {
        rs485_axis_stats_t *stats=&statistics[request_id-1U];
        ++stats->replies;
        record_timing(last_byte_at-started,&stats->reply_count,&stats->reply_max,stats->reply_bins);
    }
    if ((request_cmd==0xa2 || request_cmd==0x9c) && len==7U) {
        unsigned int axis=request_id-1;
        feedback_temp[axis]=local[5];
        feedback_speed[axis]=(int16_t)((uint16_t)local[8]|(uint16_t)local[9]<<8);
        feedback_encoder[axis]=(uint16_t)local[10]|(uint16_t)local[11]<<8;
        feedback_at[axis]=HAL_GetTick(); feedback_valid[axis]=1;
        faults &= (uint8_t)~(1U<<axis);
    }
    if (remote_request) return;
    printf("RS REPLY id=%u cmd=%02X data=", request_id, request_cmd);
    for (i = 0; i < len; ++i) printf("%02X%s", local[5+i], i+1U == len ? "" : " ");
    printf("\r\n");
    if (request_cmd == 0x9c && len == 7U) {
        int16_t speed = (int16_t)((uint16_t)local[8] | ((uint16_t)local[9] << 8));
        uint16_t enc = (uint16_t)local[10] | ((uint16_t)local[11] << 8);
        printf("RS STATUS temp=%dC speed=%ddps encoder=%u\r\n", (int)(int8_t)local[5], (int)speed, (unsigned int)enc);
    } else if (request_cmd == 0x9a && len == 7U) {
        uint16_t voltage = (uint16_t)local[6] | ((uint16_t)local[7] << 8);
        printf("RS STATUS1 temp=%dC voltage=%u.%02uV state=%02X error=%02X\r\n",
               (int)(int8_t)local[5], voltage/100U, voltage%100U, local[10], local[11]);
    }
}

/* 更新并限制两轴目标速度；某轴从非零变零时优先安排停止。 */
void rs485_remote_set(int32_t pitch, int32_t yaw)
{
    unsigned int i;
    int32_t next[2];
    /* 限制电机轴俯仰负速度不小于 -90000。 */
    if (pitch < -90000) pitch=-90000;
    /* 限制电机轴俯仰正速度不超过 90000。 */
    if (pitch > 90000) pitch=90000;
    /* 限制电机轴水平负速度不小于 -90000。 */
    if (yaw < -90000) yaw=-90000;
    /* 限制电机轴水平正速度不超过 90000。 */
    if (yaw > 90000) yaw=90000;
    next[0]=pitch; next[1]=yaw;
    /* 标记遥控运动会话已经占有电机调度。 */
    remote_session=1;
    /* 第一次接管时使用哨兵迫使两轴目标刷新。 */
    if (!remote_owned) { sent_targets[0]=sent_targets[1]=2147483647L; remote_owned=1; }
    /* 任一轴从非零速度变为零时，安排优先停止；不强清在途 active，避免半双工总线与回包撞车。
     * 若某轴在 0x81 发出前又变为非零速度，取消该轴待发 STOP 避免换向顿挫。 */
    for (i=0;i<2;++i) {
        if (!next[i] && targets[i]) emergency|=(uint8_t)(1U<<i);
        else if (next[i]) emergency&=(uint8_t)~(1U<<i);
    }
    /* 保存最新俯仰、水平速度目标，供发送调度使用。 */
    for (i=0;i<2;++i) {
        if (next[i]!=targets[i]) {
            if (target_pending[i]) ++statistics[i].overwritten;
            target_pending[i]=(uint8_t)(next[i]!=sent_targets[i] || (emergency&(1U<<i)));
            if (target_pending[i]) pending_since[i]=HAL_GetTick();
        }
        targets[i]=next[i];
    }
}
/* 急停抢占：标记双轴优先发 STOP；若当时正在接收回包，留出静默间隔防半双工总线冲突；
 * 若仍在发包，等 TC 完成后自动取消回包等待再发 STOP，不中途截断在途字节。 */
void rs485_remote_stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    remote_owned=1; targets[0]=targets[1]=0;
    target_pending[0]=target_pending[1]=0;
    if (tx_busy) {
        record_preemption();
        abort_rx = 1;
    } else if (active) {
        record_preemption();
        active = 0;
        remote_tx_at = HAL_GetTick();
    }
    emergency=3; sent_targets[0]=sent_targets[1]=2147483647L;
    __set_PRIMASK(mask);
}
/* 先处理待停止轴，再轮流调度速度；相同速度约 100ms 刷新一次。 */
void rs485_remote_poll(void)
{
    uint32_t now=HAL_GetTick(); unsigned int k;
    /* 无人接管、事务进行中或距离上次发送不足 RS485_MIN_GAP_MS 时暂不发送。 */
    if (!remote_owned || active || tx_busy || (uint32_t)(now-remote_tx_at)<RS485_MIN_GAP_MS) return;
    /* A console STOP before the first CAN session must not take permanent
     * ownership away from the existing local debug commands. */
    /* 未建立遥控会话且停止已处理完时，释放本地调试控制权。 */
    if (!remote_session && !emergency) {remote_owned=0;return;}
    for (k=0;k<2;++k) {
        unsigned int i=(next_axis+k)&1U; uint8_t data[4];
        /* 该轴有待处理的停止命令时优先发送停止。 */
        if (emergency&(1U<<i)) {
            if (!targets[i]) target_pending[i]=0;
            remote_request=1; send_request((uint8_t)(i+1),0x81,data,0);
            emergency &= (uint8_t)~(1U<<i); remote_tx_at=now; next_axis=(uint8_t)(i^1U); return;
        }
    }
    for (k=0;k<2;++k) {
        unsigned int i=(next_axis+k)&1U; uint8_t data[4]; unsigned int j;
        /* 目标未变且上次刷新不足 100ms 时不重复下发。 */
        if (targets[i]==sent_targets[i] && (uint32_t)(now-sent_at[i])<100U) continue;
        /* 把有符号 32 位目标速度编码成四字节小端数据。 */
        for (j=0;j<4;++j) data[j]=(uint8_t)((uint32_t)(int32_t)targets[i]>>(8*j));
        remote_request=1;
        /* 向对应 ID 发送 0xA2 速度控制请求。 */
        send_request((uint8_t)(i+1),0xa2,data,4);
        /* 记录本次尝试和时间，下一次优先调度另一轴；尝试不代表电机已执行。 */
        sent_targets[i]=targets[i]; sent_at[i]=now; remote_tx_at=now; next_axis=(uint8_t)(i^1U); return;
    }
}
/* 反馈缺失、过期或最近事务异常时设置对应位；此位不是电机内部故障寄存器。 */
uint8_t rs485_remote_faults(void)
{
    unsigned int i; uint8_t result=faults;
    for (i=0;i<2;++i) if (!feedback_valid[i] || (uint32_t)(HAL_GetTick()-feedback_at[i])>500U) result|=(uint8_t)(1U<<i);
    return result;
}
/* 只读现有缓存；attempted 是尝试发送速度，不代表电机已经收到、执行或到位。 */
void rs485_remote_diagnostics(void)
{
    uint32_t now=HAL_GetTick(); unsigned int i;
    printf("RS485 active=%u req_id=%u req_cmd=%02X faults=%u stop_pending=%u\r\n",
        active,request_id,request_cmd,rs485_remote_faults(),emergency);
    for (i=0;i<2;++i) {
        uint32_t age=feedback_valid[i]?now-feedback_at[i]:0xffffffffU;
        printf("RS485 axis=%u target_motor_0.01dps=%ld attempted_motor_0.01dps=%ld attempt_age_ms=%lu\r\n",
            i+1U,(long)targets[i],(long)sent_targets[i],(unsigned long)(now-sent_at[i]));
        printf("RS485 axis=%u reply_seen=%u fresh=%u motor_dps=%d reply_age_ms=%lu encoder=%u\r\n",
            i+1U,feedback_valid[i],(unsigned int)(feedback_valid[i] && age<=500U && !(faults&(1U<<i))),
            (int)feedback_speed[i],(unsigned long)age,feedback_encoder[i]);
    }
}
/* Counters are cumulative from startup or RSSTAT RESET. Timing uses ms ticks. */
void rs485_remote_statistics(uint8_t reset)
{
    unsigned int i;
    if (reset) {
        memset(statistics,0,sizeof(statistics));
        printf("OK RSSTAT RESET\r\n");
        return;
    }
    for (i=0;i<2;++i) {
        const rs485_axis_stats_t *s=&statistics[i];
        printf("RSSTAT axis=%u attempts=%lu tx_fail=%lu replies=%lu timeout=%lu invalid=%lu preempt=%lu overwritten=%lu pending=%u\r\n",
            i+1U,(unsigned long)s->attempts,(unsigned long)s->tx_fail,(unsigned long)s->replies,
            (unsigned long)s->timeouts,(unsigned long)s->invalid,(unsigned long)s->preempted,
            (unsigned long)s->overwritten,target_pending[i]);
        printf("RSSTAT axis=%u wait_n=%lu max=%lu bins=%lu,%lu,%lu,%lu gap_n=%lu max=%lu bins=%lu,%lu,%lu,%lu\r\n",
            i+1U,(unsigned long)s->wait_count,(unsigned long)s->wait_max,
            (unsigned long)s->wait_bins[0],(unsigned long)s->wait_bins[1],(unsigned long)s->wait_bins[2],(unsigned long)s->wait_bins[3],
            (unsigned long)s->gap_count,(unsigned long)s->gap_max,
            (unsigned long)s->gap_bins[0],(unsigned long)s->gap_bins[1],(unsigned long)s->gap_bins[2],(unsigned long)s->gap_bins[3]);
        printf("RSSTAT axis=%u reply_n=%lu max=%lu bins=%lu,%lu,%lu,%lu\r\n",
            i+1U,(unsigned long)s->reply_count,(unsigned long)s->reply_max,
            (unsigned long)s->reply_bins[0],(unsigned long)s->reply_bins[1],(unsigned long)s->reply_bins[2],(unsigned long)s->reply_bins[3]);
    }
}
void rs485_remote_feedback(uint8_t d[8])
{
    static uint8_t axis; uint16_t speed;
    axis^=1U; speed=(uint16_t)feedback_speed[axis];
    d[0]=(uint8_t)(axis+1); d[1]=!(rs485_remote_faults()&(1U<<axis));
    d[2]=(uint8_t)speed; d[3]=(uint8_t)(speed>>8);
    d[4]=(uint8_t)feedback_encoder[axis]; d[5]=(uint8_t)(feedback_encoder[axis]>>8);
    d[6]=feedback_temp[axis]; d[7]=0;
}

static int parse_num(const char *s, long min, long max, long *v)
{
    char *end; long n;
    if (!s || !*s) return 0;
    errno = 0; n = strtol(s, &end, 10);
    if (errno || *end || n < min || n > max) return 0;
    *v = n; return 1;
}

int rs485_motor_command(char *line)
{
    char *p[6], *s; unsigned int n=0, i; long id, value, speed; uint8_t data[12], cmd, len;
    uint64_t a; uint32_t b;
    if (strncmp(line, "RS ", 3) && strcmp(line, "RS")) return 0;
    s = strtok(line, " \t");
    while (s && n < 6U) { p[n++] = s; s = strtok(NULL, " \t"); }
    if (s || n < 3 || !parse_num(p[1], 1, 2, &id)) goto invalid;
    if (remote_session && strcmp(p[2],"STOP") && strcmp(p[2],"STATUS") && strcmp(p[2],"STATUS1") && strcmp(p[2],"ANGLE")) {
        printf("RS BUSY REMOTE: reset without CAN for local motion\r\n"); return 1;
    }
    len = 0;
    if (n == 3 && !strcmp(p[2], "STATUS")) cmd = 0x9c;
    else if (n == 3 && !strcmp(p[2], "STATUS1")) cmd = 0x9a;
    else if (n == 3 && !strcmp(p[2], "ANGLE")) cmd = 0x92;
    else if (n == 3 && !strcmp(p[2], "STOP")) cmd = 0x81;
    else if (n == 3 && !strcmp(p[2], "OFF")) cmd = 0x80;
    else if (n == 3 && !strcmp(p[2], "RUN")) cmd = 0x88;
    else if (n == 4 && !strcmp(p[2], "SPEED") && parse_num(p[3], id==1?-30000L:-60000L, id==1?30000L:60000L, &value)) {
        cmd = 0xa2; len = 4; b = (uint32_t)(int32_t)value;
        for (i=0; i<4; ++i) data[i] = (uint8_t)(b >> (8*i));
    } else if (n == 5 && !strcmp(p[2], "POS") &&
               parse_num(p[3], -2147483647L, 2147483647L, &value) &&
               parse_num(p[4], 1, id==1?30000L:60000L, &speed)) {
        cmd = 0xa4; len = 12; a = (uint64_t)(int64_t)value; b = (uint32_t)speed;
        for (i=0; i<8; ++i) data[i] = (uint8_t)(a >> (8*i));
        for (i=0; i<4; ++i) data[8+i] = (uint8_t)(b >> (8*i));
    } else goto invalid;
    if (active) printf("RS BUSY\r\n");
    else { remote_request=0; send_request((uint8_t)id, cmd, data, len); }
    return 1;
invalid:
    printf("RS syntax: RS <1|2> STATUS|STATUS1|ANGLE|STOP|OFF|RUN; RS <id> SPEED <0.01dps>; RS <id> POS <0.01deg> <max 0.01dps>\r\n");
    return 1;
}
