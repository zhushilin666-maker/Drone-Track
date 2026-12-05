/* 遥控 CAN：0x210 为运动心跳，0x211 为操作；0x280/281/282 为状态和应答，均由 LensTask 处理。 */
#include "remote_can.h"
#include "can.h"
#include "main.h"
#include "rs485_motor.h"
#include "vision_track.h"
#include "gimbal_control.h"
#include "lens_autofocus.h"
#include <string.h>
#include <stdio.h>

/* 500 kbit/s, standard data frames. No hardware automatic retransmission:
 * a delayed enable/laser command must never execute after reconnect. */
/* online 为有效心跳；primed 为手动回中互锁；locked 为锁定；motion_enabled 为 PA2；auto_mode 为 F2。 */
static uint8_t started, online, primed, token, locked = 1, laser;
static uint8_t was_lens_init;
static uint32_t received, status_at, can_retry_at;
static uint8_t motion_enabled, auto_mode;
static uint32_t auto_ctrl_at, auto_last_seq;
static uint8_t auto_ctrl_started, auto_have_seq;
static uint8_t cached[8], ack[8], have_ack;
static uint32_t tx_queued, tx_failed, rx_frames, rx_motion, rx_token_bad;

void remote_can_diagnostics(void)
{
    uint32_t btr = CAN1->BTR, esr = CAN1->ESR;
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    uint32_t divisor = ((btr & 1023U) + 1U) * (1U + ((btr >> 16) & 15U) + 1U + ((btr >> 20) & 7U) + 1U);
    printf("CAN START=%u ONLINE=%u PCLK1=%lu RATE=%lu BTR=%08lX\r\n",
        started, online, (unsigned long)pclk, (unsigned long)(pclk / divisor), (unsigned long)btr);
    printf("CAN ESR=%08lX TEC=%lu REC=%lu LEC=%lu BOFF=%lu\r\n",
        (unsigned long)esr, (unsigned long)((esr >> 16) & 255U), (unsigned long)(esr >> 24),
        (unsigned long)((esr >> 4) & 7U), (unsigned long)((esr >> 2) & 1U));
    printf("CAN TXQ=%lu TXFAIL=%lu RX=%lu VALID=%lu TOKEN_BAD=%lu\r\n",
        (unsigned long)tx_queued, (unsigned long)tx_failed, (unsigned long)rx_frames,
        (unsigned long)rx_motion, (unsigned long)rx_token_bad);
    printf("CTRL mode=%s enabled=%u primed=%u locked=%u online=%u rx_age_ms=%lu gate=%s\r\n",
        auto_mode ? "AUTO" : "MANUAL", motion_enabled, primed, locked, online,
        (unsigned long)(HAL_GetTick() - received), !online ? "CAN_OFFLINE" : locked ? "LOCKED" :
        !auto_mode && !primed ? "NEED_NEUTRAL_DISABLED_FRAME" : !auto_mode && !motion_enabled ? "ENABLE_RELEASED" :
        !auto_mode ? "MANUAL_MODE" : gimbal_control_reason());
}

static void tx(uint16_t id, uint8_t *data)
{
    CAN_TxHeaderTypeDef h = {0}; uint32_t mailbox;
    h.StdId = id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = 8;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) &&
        HAL_CAN_AddTxMessage(&hcan1, &h, data, &mailbox) == HAL_OK) ++tx_queued;
    else ++tx_failed;
}
void remote_can_laser_off(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET); laser = 0;
}
int remote_can_online(void) { return online; }
int remote_can_motion_enabled(void) { return online && !locked && (auto_mode || (primed && motion_enabled)); }
int remote_can_auto_active(void) { return online && !locked && auto_mode; }
/* 统一停止云台、镜头并清除自动历史；full 非零时还执行完整停止和激光关闭。 */
static void halt(uint8_t full)
{
    motion_enabled = 0; auto_ctrl_started = 0; auto_have_seq = 0;
    gimbal_control_reset();
    lens_remote_stop(full); rs485_remote_stop();
    if (full) remote_can_laser_off();
}
void remote_can_emergency(void) { auto_mode = 0; locked = 1; primed = 0; halt(1); }
/* 心跳超时或 FIFO 溢出时停止并锁定，更新会话 token，防止重连后执行旧帧。 */
static void lost(void)
{
    auto_mode = 0; online = 0; primed = 0; locked = 1; have_ack = 0; ++token;
    halt(1);
    HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}
static int try_start_can(void)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = 0; f.FilterMode = CAN_FILTERMODE_IDMASK; f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = 0x210U << 5; f.FilterMaskIdHigh = 0x7FEU << 5;
    f.FilterMaskIdLow = 6; f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = ENABLE; f.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &f) == HAL_OK && HAL_CAN_Start(&hcan1) == HAL_OK) {
        return 1;
    }
    MX_CAN1_Init();
    return HAL_CAN_ConfigFilter(&hcan1, &f) == HAL_OK && HAL_CAN_Start(&hcan1) == HAL_OK;
}

void remote_can_init(void)
{
    remote_can_laser_off();
    token = (uint8_t)(DWT->CYCCNT ^ HAL_GetTick() ^ *(volatile uint32_t *)0x1FFF7A10U);
    was_lens_init = 0U;
    can_retry_at = HAL_GetTick();
    started = (uint8_t)try_start_can();
    remote_can_diagnostics();
}
/* 每次处理有限 CAN 帧并发送状态；自动跟踪控制与 50Hz CAN 心跳解耦，新视觉帧到达或每 5ms 立即执行。 */
void remote_can_poll(void)
{
    CAN_RxHeaderTypeDef h; uint8_t d[8], n = 0;
    uint32_t now = HAL_GetTick();
    if (lens_af_is_initializing()) {
        /* 镜头开机初始化期间完全静默隔离 CAN 会话，避免 F103 提前假使能或上电瞬态冲突；
         * 待镜头拉到最广角就绪后，以全新 token 与 PC13 闪灯同步上线。 */
        was_lens_init = 1U;
        online = 0; primed = 0; locked = 1; motion_enabled = 0;
        auto_ctrl_started = 0; auto_have_seq = 0; have_ack = 0;
        if (started) {
            if (__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_FOV0)) __HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FOV0);
            while (n++ < 8 && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0))
                HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, d);
        }
        return;
    }
    if (was_lens_init) {
        was_lens_init = 0U;
        ++token;
        status_at = now - 100U;
    }
    if (!started) {
        if ((uint32_t)(now - can_retry_at) >= 200U) {
            can_retry_at = now;
            started = (uint8_t)try_start_can();
        }
        if (!started) return;
    }
    if (online && (uint32_t)(now - received) > 250U) lost();
    if (__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_FOV0)) {
        __HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FOV0); lost();
        while (n++ < 3 && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0))
            HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, d);
        n = 0;
    }
    while (n++ < 8 && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) {
        int16_t pitch, yaw, steps;
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, d) != HAL_OK) break;
        ++rx_frames;
        if (h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA || h.DLC != 8) continue;
        if (h.StdId == 0x210) {
            if ((d[0] & 0xF0U) != 0x20U) continue;
            if (d[1] != token) { ++rx_token_bad; continue; }
            pitch = (int16_t)(d[2] | d[3] << 8); yaw = (int16_t)(d[4] | d[5] << 8);
            steps = (int16_t)(d[6] | d[7] << 8);
            if (pitch < -3000 || pitch > 3000 || yaw < -6000 || yaw > 6000 || steps < -24 || steps > 24) continue;
            ++rx_motion;
            received = now; online = 1;
            if (lens_af_is_initializing()) {
                /* 镜头开机初始化期间屏蔽一切遥控云台/镜头运动，待初始化完成后经回中使能再接管。 */
                motion_enabled = 0; primed = 0; auto_ctrl_started = 0; auto_have_seq = 0;
                gimbal_control_reset(); rs485_remote_stop();
                continue;
            }
            motion_enabled = (d[0] & 1U) != 0;
            if (auto_mode != ((d[0] & 8U) != 0)) {
                auto_mode = (d[0] & 8U) != 0;
                primed = 0; motion_enabled = 0; auto_ctrl_started = 0; auto_have_seq = 0;
                gimbal_control_reset(); lens_remote_stop(0); rs485_remote_stop();
            }
            if (d[0] & 4U) {
                if (!locked || laser || remote_can_motion_enabled()) halt(1);
                locked = 1; primed = 0;
            } else if (auto_mode) {
                if (!(d[0] & 1U) && !pitch && !yaw && !steps) primed = 1;
                if (!locked) {
                    /* 自动模式下 0x210 仅负责更新镜头摇杆与在线心跳，云台控制在下方高频执行。 */
                    lens_remote_motion((d[0] & 1U) && primed ? steps : 0, (d[0] & 2U) != 0);
                }
            } else if (!(d[0] & 1U)) {
                auto_ctrl_started = 0; auto_have_seq = 0;
                gimbal_control_reset();
                if (!pitch && !yaw && !steps) primed = 1;
                locked = 0; lens_remote_motion(0, 0); rs485_remote_set(0, 0);
            } else if (primed && !locked) {
                auto_ctrl_started = 0; auto_have_seq = 0;
                gimbal_control_reset();
                rs485_remote_set((int32_t)pitch * 10, (int32_t)yaw * 10);
                lens_remote_motion(steps, (d[0] & 2U) != 0);
            }
        } else if (h.StdId == 0x211 && d[6] == token && d[7] == 2 && online) {
            int32_t value = (int32_t)((uint32_t)d[2] | (uint32_t)d[3] << 8 | (uint32_t)d[4] << 16 | (uint32_t)d[5] << 24);
            uint8_t result = 0;
            if (have_ack && !memcmp(cached, d, 8)) { tx(0x281, ack); continue; }
            if (lens_af_is_initializing()) result = 3;
            else if (d[1] == 8) remote_can_emergency();
            else if (locked) result = 3;
            else if (d[1] == 1 && (value == 0 || value == 1)) {
                laser = (uint8_t)value;
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, laser ? GPIO_PIN_SET : GPIO_PIN_RESET);
            } else if (d[1] == 1) result = 1;
            else result = lens_remote_command(d[1], value);
            memcpy(cached, d, 8); have_ack = 1;
            ack[0] = d[0]; ack[1] = d[1]; ack[2] = result; ack[3] = token;
            memcpy(ack + 4, d + 2, 4); tx(0x281, ack);
        }
    }
    /* 自动跟踪高频调度：收到新一帧视觉数据或距离上次计算满 5ms 时立即计算并下发，不再干等 20ms CAN 心跳。 */
    if (online && auto_mode && !locked && !lens_af_is_initializing()) {
        const vision_track_state_t *v = vision_track_state();
        uint8_t new_frame = (uint8_t)(v->have_seq && (!auto_have_seq || v->seq != auto_last_seq));
        if (new_frame || !auto_ctrl_started || (uint32_t)(now - auto_ctrl_at) >= 5U) {
            int32_t motor_pitch, motor_yaw;
            gimbal_control_command(&motor_pitch, &motor_yaw, now);
            rs485_remote_set(motor_pitch, motor_yaw);
            auto_ctrl_at = now;
            auto_ctrl_started = 1U;
            if (v->have_seq) {
                auto_last_seq = v->seq;
                auto_have_seq = 1U;
            }
        }
    } else {
        auto_ctrl_started = 0U;
        auto_have_seq = 0U;
    }
    if ((uint32_t)(now - status_at) >= 100U) {
        uint16_t iris = lens_remote_iris(); uint8_t s[8] = {2, 0, 0, 0, 0, 0, 0, 0};
        status_at = now;
        s[1] = lens_remote_flags() | (laser ? 2U : 0U) | (locked ? 16U : 0U) | (online ? 32U : 0U);
        s[2] = token; s[3] = rs485_remote_faults(); s[4] = (uint8_t)iris; s[5] = (uint8_t)(iris >> 8); s[6] = auto_mode;
        tx(0x280, s);
        rs485_remote_feedback(s); tx(0x282, s);
    }
}

