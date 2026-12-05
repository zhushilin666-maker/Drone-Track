/* LensTask 串行处理镜组、DAC、CAN、RS485、视觉及调试命令；硬件中断只搬运字节。 */
#include "lens_app.h"
#include "MS41908.h"
#include "dac8830.h"
#include "debug_console.h"
#include "boot_diag.h"
#include "lens_port.h"
#include "sensors.h"
#include "rs485_motor.h"
#include "remote_can.h"
#include "vision_uart.h"
#include "gimbal_control.h"
#include "lens_autofocus.h"
/* LensTask owns all command processing; never execute commands in UART IRQs.
 * Motor batches are queued before a VD edge, completed and cleared within
 * that VD frame. Small batches avoid replay of PSUM on subsequent VD edges.
 * Console output is interrupt buffered. Do not add blocking IO during motion. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

#define MAX_STEPS 4096U
#define CHUNK_STEPS 16U
#define PERIOD_INTCT 600U
#define RUN_PPW 0xA0U
#define HOLD_PPW 0x50U
#define HOLD_DROP_MS 3000U
#define DT1_MARGIN_US 3500U
#define IRCUT_PULSE_MS 1000U

typedef struct {
    uint16_t remaining;
    uint8_t chunk;
    uint8_t state; /* 0 idle; 1 await arm window; 2 await VD; 3 executing */
    ms41908m_dir_t direction;
} MotorJob;

static ms41908m_handle_t dev;
static MotorJob jobs[2];
static uint8_t connected, iris_enabled, ircut_active;
static volatile uint8_t app_inited;
static uint8_t was_boot_init;
static uint32_t boot_ready_at;
static uint16_t step_count[2] = {100, 100}, iris_target = 600;
static uint32_t ircut_start;
static uint32_t last_motor_service;
static int32_t dac_mv[2];
static int16_t remote_steps;
static uint8_t remote_motor, remote_inhibit, remote_owned_mask;
static uint32_t remote_lens_at;
static uint8_t lim_debounced, lim_cnt[2];
static uint8_t motor_holding[2]; /* 0 off; 1 active-hold at RUN_PPW; 2 low-current hold at HOLD_PPW */
static uint32_t motor_idle_at[2];

static uint8_t read_limit_raw(void)
{
    uint8_t m = 0;
    if (HAL_GPIO_ReadPin(LENS_ZOOM_LIM_GPIO_Port, LENS_ZOOM_LIM_Pin) == GPIO_PIN_RESET) m |= 1U;
    if (HAL_GPIO_ReadPin(LENS_FOCUS_LIM_GPIO_Port, LENS_FOCUS_LIM_Pin) == GPIO_PIN_RESET) m |= 2U;
    return m;
}

static void limit_poll(void)
{
    uint8_t raw = read_limit_raw();
    unsigned int i;
    for (i = 0; i < 2U; ++i) {
        uint8_t bit = (uint8_t)((raw >> i) & 1U);
        uint8_t cur = (uint8_t)((lim_debounced >> i) & 1U);
        if (bit == cur) {
            lim_cnt[i] = 0U;
        } else if (++lim_cnt[i] >= 3U) {
            if (bit) lim_debounced |= (uint8_t)(1U << i);
            else lim_debounced &= (uint8_t)~(1U << i);
            lim_cnt[i] = 0U;
        }
    }
}
static uint8_t motor_busy(void)
{
    return jobs[0].state || jobs[1].state;
}

static void ircut_idle(void)
{
    /* Reference board: both open-drain outputs LOW -> H bridge unpowered. */
    ms41908m_led_set(dev, MS41908M_LED_A, true);
    ms41908m_led_set(dev, MS41908M_LED_B, true);
    ircut_active = 0;
}

static void stop_motor(unsigned int motor)
{
    if (motor >= 2U) return;
    jobs[motor].state = 0;
    jobs[motor].remaining = 0;
    remote_owned_mask &= (uint8_t)~(1U << motor);
    motor_holding[motor] = 0U;
    ms41908m_motor_stop(dev, (ms41908m_motor_t)motor);
    ms41908m_motor_set_enable(dev, (ms41908m_motor_t)motor, false);
}

/* 软停止：保留 ENDIS=1 防止 MS41908 相位复位丢步；若已在 VD 帧内执行(state==3)，
 * 让当前小批次走完并精确入账，避免松开摇杆时硬件已走步数与逻辑坐标失配。 */
static void cancel_motor_soft(unsigned int motor)
{
    MotorJob *j;
    if (motor >= 2U) return;
    j = &jobs[motor];
    remote_owned_mask &= (uint8_t)~(1U << motor);
    if (j->state == 3U || (j->state == 2U && (TIM3->SR & TIM_SR_UIF))) {
        j->remaining = j->chunk;
        return;
    }
    if (j->state == 2U) {
        ms41908m_motor_stop(dev, (ms41908m_motor_t)motor);
        motor_holding[motor] = 1U;
        motor_idle_at[motor] = HAL_GetTick();
    }
    j->state = 0U;
    j->remaining = 0U;
}

/* 停止镜组、光圈和滤片；云台及激光的完整停止还由遥控模块执行。 */
static void stop_all(void)
{
    unsigned int i;
    for (i = 0; i < 2; ++i) stop_motor(i);
    ms41908m_iris_stop(dev);
    ms41908m_iris_set_enable(dev, false);
    iris_enabled = 0;
    lens_af_set_iris(0U, iris_target);
    ircut_idle();
    lens_af_on_stop();

}

/* 初始化并检查镜头驱动；驱动离线时拒绝相关动作。 */
static void connect_driver(void)
{
    uint16_t a = 0, b = 0;
    unsigned int i, attempt;
    if (dev) stop_all();
    connected = 0;
    for (attempt = 0U; attempt < 3U && !connected; ++attempt) {
        if (attempt > 0U) delay_ms(40);
        if (ms41908m_init(NULL, &dev) == ESP_OK) {
            connected = 1;
            for (i = 0; i < 3; ++i) {
                esp_err_t ra = ms41908m_read_reg(dev, MS41908M_REG_SPWM_CTRL, &a);
                esp_err_t rb = ms41908m_read_reg(dev, MS41908M_REG_HALL_BIAS, &b);
                if (ra != ESP_OK || rb != ESP_OK || a != dev->spwm_ctrl_cache || b != 0x8200U)
                    connected = 0;
            }
            stop_all();
            ms41908m_motor_set_period(dev, MS41908M_MOTOR_ALPHA, PERIOD_INTCT);
            ms41908m_motor_set_period(dev, MS41908M_MOTOR_BETA, PERIOD_INTCT);
        }
    }
    printf("MS41908 %s (20=%04X expected=%04X 04=%04X expected=8200; 3 checks)\r\n",
           connected ? "READY" : "OFFLINE", a, dev ? dev->spwm_ctrl_cache : 0, b);

}

static int dac_set(unsigned int ch, int32_t mv)
{
    float value = (float)mv + (float)dac8830_shifting - (float)ZeroCode[ch];
    uint16_t code;
    if (value <= 0) code = 0;
    else if (value >= dac8830_range) code = 65535U;
    else code = (uint16_t)(value / (float)dac8830_range * 65535.0f);
    if (ch == 0) dac8830_write_data1(code);
    else dac8830_write_data2(code);
    if (dac8830_last_status() == HAL_OK) dac_mv[ch] = mv;
    return dac8830_last_status() == HAL_OK;
}

/* 根据有符号步数设置镜头电机方向和本次批量，后续由轮询推进。 */
static int move(unsigned int motor, int32_t signed_steps)
{
    MotorJob *job = &jobs[motor];
    if (!connected || job->state || signed_steps == 0 ||
        signed_steps < -(int32_t)MAX_STEPS || signed_steps > (int32_t)MAX_STEPS) return 0;
    signed_steps = lens_af_clamp_move(motor, signed_steps);
    if (signed_steps == 0) return 0;
    if (lens_af_limit_blocks(motor, signed_steps, lim_debounced)) {
        lens_af_on_limit_hit(motor);
        return 0;
    }
    if (!motor_busy()) last_motor_service = HAL_GetTick();
    job->direction = signed_steps > 0 ? MS41908M_DIR_CCW : MS41908M_DIR_CW;
    job->remaining = (uint16_t)(signed_steps > 0 ? signed_steps : -signed_steps);
    job->state = 1;

    return 1;
}

/* 轮询 VD 和镜头分批状态；调度时间异常时互锁，等待摇杆回中。 */
static void motor_poll(void)
{
    unsigned int i;
    uint32_t phase = TIM3->CNT;
    uint32_t now = HAL_GetTick();
    if (motor_busy() && (uint32_t)(now - last_motor_service) > 4U) {
        stop_all();
        lens_af_on_fault();
        remote_steps=0; remote_inhibit=1;
        printf("ERR MOTOR_TIMING: stopped; position unknown\r\n");
        last_motor_service = now;
        return;
    }
    last_motor_service = now;
    /* UIF is shared by the two jobs; sample once then clear. */
    uint8_t edge = (TIM3->SR & TIM_SR_UIF) != 0U;
    if (edge) TIM3->SR = (uint16_t)~TIM_SR_UIF;
    for (i = 0; i < 2; ++i) {
        MotorJob *j = &jobs[i];
        if (j->state && !lens_af_is_homing()) {
            int32_t dir_sign = (j->direction == MS41908M_DIR_CCW) ? 1 : -1;
            if (lens_af_limit_blocks(i, dir_sign, lim_debounced)) {
                j->state = 0;
                j->remaining = 0;
                remote_owned_mask &= (uint8_t)~(1U << i);
                ms41908m_motor_stop(dev, (ms41908m_motor_t)i);
                motor_holding[i] = 1U;
                motor_idle_at[i] = now;
                lens_af_on_limit_hit(i);
                continue;
            }
        }
        if (j->state == 1 && phase >= 2000U && phase <= 4000U) {
            uint8_t max_c = CHUNK_STEPS;
            if (i == 0U && j->remaining > 0U) {
                int32_t req = (int32_t)(j->remaining > CHUNK_STEPS ? CHUNK_STEPS : j->remaining);
                int32_t lim_s = lens_af_limit_zoom_step(j->direction == MS41908M_DIR_CCW ? req : -req, CHUNK_STEPS);
                int32_t mag_s = lim_s < 0 ? -lim_s : lim_s;
                if (mag_s > 0 && mag_s < (int32_t)max_c) max_c = (uint8_t)mag_s;
            }
            j->chunk = j->remaining > max_c ? max_c : (uint8_t)j->remaining;
            motor_holding[i] = 0U;
            ms41908m_motor_move_steps(dev, (ms41908m_motor_t)i, j->chunk,
                                     j->direction, MS41908M_MICRO_256, RUN_PPW, RUN_PPW);
            j->state = 2;
        } else if (j->state == 2 && edge) {
            j->state = 3;
        } else if (j->state == 3 && phase >=
                   ((uint32_t)j->chunk * 24U * PERIOD_INTCT + 26U) / 27U + DT1_MARGIN_US) {
            ms41908m_motor_stop(dev, (ms41908m_motor_t)i);
            lens_af_on_steps(i, j->direction == MS41908M_DIR_CCW ? (int32_t)j->chunk : -(int32_t)j->chunk);
            j->remaining -= j->chunk;
            j->state = j->remaining ? 1 : 0;
            if (!j->state) {
                remote_owned_mask &= (uint8_t)~(1U << i);
                /* 保持 ENDIS=1 维持微步相位不复位，空闲 HOLD_DROP_MS 后降为低电流保持。 */
                motor_holding[i] = 1U;
                motor_idle_at[i] = now;
            }
        } else if (!j->state && connected && motor_holding[i] == 1U &&
                   (uint32_t)(now - motor_idle_at[i]) >= HOLD_DROP_MS) {
            ms41908m_write_reg(dev, i == 0U ? MS41908M_REG_ALPHA_PPW : MS41908M_REG_BETA_PPW,
                               (uint16_t)(HOLD_PPW | (HOLD_PPW << 8)));
            motor_holding[i] = 2U;
        }
    }
}

static int iris_set(uint16_t target)
{
    if (!connected) return 0;
    if (!iris_enabled) {
        if (motor_busy()) return 0;
        if (ms41908m_iris_closed_loop_init(dev, 130) != ESP_OK) {
            ms41908m_iris_set_enable(dev, false); return 0;
        }
    }
    if (ms41908m_iris_set_target(dev, target) != ESP_OK) {
        ms41908m_iris_set_enable(dev, false); iris_enabled = 0; lens_af_set_iris(0U, iris_target); return 0;
    }
    if (!iris_enabled && ms41908m_iris_set_enable(dev, true) != ESP_OK) {
        ms41908m_iris_set_enable(dev, false); lens_af_set_iris(0U, iris_target); return 0;
    }
    iris_enabled = 1;
    iris_target = target;
    lens_af_set_iris(1U, target);

    return 1;
}

static int ircut_set(uint8_t open)
{
    if (!connected) return 0;
    /* De-energize before reversing; preserve motor register cache bits. */
    ircut_idle();
    ms41908m_led_set(dev, MS41908M_LED_A, !open);
    ms41908m_led_set(dev, MS41908M_LED_B, open);
    ircut_start = HAL_GetTick();
    ircut_active = 1;

    return 1;
}

static void help(void)
{
    printf("IMU STATUS | RANGE ON|OFF|SINGLE|START|STOP|STATUS\r\n");
    printf("115200 8N1; commands end with CRLF\r\n"
           "HEALTH | CANSTAT | LED AUTO | LED LOW | LED HIGH\r\n"
           "HELP | STATUS | CONNECT | DIAG | LINKTEST | STOP\r\n"
           "M1 <signed steps -4096..4096> | M2 <signed steps>\r\n"
           "LENS STATUS | TABLE | HOME | ZERO | GOTO <z> <f> | AF ON|OFF | GRID | MARK | SAVE\r\n"
           "STEP1 <1..4096> | STEP2 <1..4096>\r\n"
           "IRIS <0..1023> | IRIS OFF | IRISDIAG\r\n"
           "RS <1|2> STATUS|STATUS1|ANGLE|STOP|OFF|RUN\r\n"
           "RS <id> SPEED <0.01dps> | RS <id> POS <0.01deg> <0.01dps>\r\n"
           "IRCUT OPEN | IRCUT CLOSE\r\n"
           "TRACKSTAT (all tracking gates) | VISIONSTAT (Jetson link) | RSSTAT [RESET]\r\n"
           "GIMBAL STATUS | IMU <signed axis> <signed axis> | IMU OFF | BIAS <p> <y> | KD <0..1000>\r\n"
           "DAC A <mV> | DAC B <mV> | DAC AB <mV> (-10000..10000)\r\n"
           "READ <register 0x00..0x2B>\r\n"
           "M1=Alpha/AB; M2=Beta/CD; +=CCW; no position feedback.\r\n");
}

static int number(const char *s, long low, long high, long *result)
{
    char *end;
    long n;
    if (!s || !*s) return 0;
    errno = 0;
    n = strtol(s, &end, 10);
    if (errno || *end || n < low || n > high) return 0;
    *result = n;
    return 1;
}

/* 解析 USART6 本地命令；CAN 遥控在线时限制本地设备控制，诊断命令仍可使用。 */
static void command(char *line)
{
    char *v[4], *s;
    unsigned int n = 0, motor;
    int dac_ok;
    long value;
    uint16_t reg;
    uint16_t adc = 0;
    esp_err_t adc_ret = ESP_ERR_NOT_SUPPORTED;
    for (s = line; *s; ++s) *s = (char)toupper((unsigned char)*s);
    if (lens_af_is_initializing() &&
        strcmp(line, "STATUS") && strcmp(line, "LENS") && strcmp(line, "LENS STATUS") &&
        strcmp(line, "HEALTH") && strcmp(line, "CANSTAT") && strcmp(line, "VISIONSTAT")) {
        printf("BUSY INIT\r\n");
        return;
    }
    if (sensors_command(line)) return;
    if (gimbal_control_console(line,!remote_can_motion_enabled())) return;
    if (lens_af_console(line, !remote_can_motion_enabled(), connected,
                        (uint8_t)((jobs[0].state != 0U) | ((jobs[1].state != 0U) << 1)),
                        lim_debounced, move)) return;
    if (!strcmp(line,"RSSTAT") || !strcmp(line,"RSSTAT RESET")) {
        rs485_remote_statistics((uint8_t)(!strcmp(line,"RSSTAT RESET")));
        return;
    }
    if (!strcmp(line,"TRACKSTAT")) {
        remote_can_diagnostics(); rs485_remote_diagnostics(); vision_uart_diagnostics();
        sensors_command("IMU STATUS"); gimbal_control_console("GIMBAL STATUS",0);
        return;
    }
    if (remote_can_online() && strcmp(line,"STOP") && strcmp(line,"STATUS") && strcmp(line,"HEALTH") && strcmp(line,"CANSTAT") && strcmp(line,"VISIONSTAT")) {
        printf("BUSY REMOTE\r\n"); return;
    }
    if (!strncmp(line, "RS ", 3) || !strcmp(line, "RS")) {
        if (motor_busy() || ircut_active) printf("BUSY\r\n");
        else rs485_motor_command(line);
        return;
    }
    s = strtok(line, " \t");
    while (s && n < 4U) { v[n++] = s; s = strtok(NULL, " \t"); }
    if (!n) return;
    if (s || n == 4U) { printf("ERR\r\n"); return; }
    if (n == 1 && !strcmp(v[0], "HEALTH")) { board_diag_status(); return; }
    if (n == 1 && !strcmp(v[0], "VISIONSTAT")) { vision_uart_diagnostics(); return; }
    if (n == 1 && !strcmp(v[0], "CANSTAT")) { remote_can_diagnostics(); return; }
    if (n == 2 && !strcmp(v[0], "LED")) {
        printf(board_diag_led(v[1]) ? "OK\r\n" : "ERR\r\n"); return;
    }
    if (n == 1 && !strcmp(v[0], "STOP")) { remote_can_emergency(); printf("OK\r\n"); return; }
    /* Bound main-loop service time during motor motion and IR-CUT pulse.
     * Keep multi-line diagnostics/reconnect out of these timed operations. */
    if ((motor_busy() || ircut_active) &&
        (!strcmp(v[0], "HELP") || !strcmp(v[0], "STATUS") ||
         !strcmp(v[0], "CONNECT") || !strcmp(v[0], "READ") ||
         !strcmp(v[0], "DIAG") || !strcmp(v[0], "IRISDIAG") || !strcmp(v[0], "LINKTEST"))) {
        printf("BUSY\r\n"); return;
    }
    if (n == 1 && !strcmp(v[0], "HELP")) { help(); return; }
    if (n == 1 && !strcmp(v[0], "CONNECT")) { connect_driver(); return; }
    if (n == 1 && !strcmp(v[0], "DIAG")) { MS41908_Diagnostics(); return; }
    if (n == 1 && !strcmp(v[0], "LINKTEST")) {
        static const uint16_t patterns[] = {0x1200, 0x3400, 0x8200};
        unsigned int i, k, passed = 1;
        if (!dev || iris_enabled) { printf("ERR: IRIS OFF required\r\n"); return; }
        stop_all();
        printf("LINKTEST: iris disabled; testing 04 write/VD-latch/read; DAC held\r\n");
        for (i = 0; i < 3; ++i) {
            ms41908m_write_reg(dev, MS41908M_REG_HALL_BIAS, patterns[i]);
            delay_ms(35);
            printf("WR04=%04X RD04=", patterns[i]);
            for (k = 0; k < 3; ++k) {
                esp_err_t ret = ms41908m_read_reg(dev, MS41908M_REG_HALL_BIAS, &reg);
                if (ret != ESP_OK || reg != patterns[i]) passed = 0;
                if (ret == ESP_OK) printf("%04X ", reg);
                else printf("ERR(%d) ", ret);
            }
            printf("\r\n");
        }
        connected = 0;
        printf("LINKTEST %s; last WR04=8200. Send CONNECT.\r\n", passed ? "PASS" : "FAIL");
        return;
    }
    if (n == 1 && !strcmp(v[0], "IRISDIAG")) {
        static const uint8_t addresses[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x0A, 0x0B, 0x0C};
        unsigned int i, repeat;
        printf("IRIS expected after IRIS 200: 00=00C8 03=0400 04=8200 0A=0000 0B=0400\r\n");
        for (repeat = 0; repeat < 3; ++repeat) {
            for (i = 0; i < sizeof(addresses); ++i) {
                esp_err_t ret = ms41908m_read_reg(dev, addresses[i], &reg);
                if (ret == ESP_OK) printf("%02X=%04X ", addresses[i], reg);
                else printf("%02X=ERR(%d) ", addresses[i], ret);
            }
            printf("\r\n");
        }
        printf("VD TIM3 PSC=%lu ARR=%lu CCR3=%lu CNT=%lu; ADC read at VD-low\r\n",
               (unsigned long)TIM3->PSC, (unsigned long)TIM3->ARR,
               (unsigned long)TIM3->CCR3, (unsigned long)TIM3->CNT);
        return;
    }
    if (n == 1 && !strcmp(v[0], "STATUS")) {
        if (connected && iris_enabled) adc_ret = ms41908m_iris_get_adc(dev, &adc);
        printf("MS=%s M1=%u M2=%u IRIS=%s TARGET=%u ADC=%u IRCUT=%s\r\n",
               connected ? "READY" : "OFFLINE", jobs[0].remaining, jobs[1].remaining,
               iris_enabled ? "ON" : "OFF", iris_target,
               adc, ircut_active ? "PULSE" : "IDLE");
        printf("ADC_STATE=%s\r\n", !iris_enabled ? "OFF" : (adc_ret == ESP_OK ? "OK" : "ERR"));
        printf("DAC_A=%ldmV DAC_B=%ldmV STEP1=%u STEP2=%u\r\n",
               (long)dac_mv[0], (long)dac_mv[1], step_count[0], step_count[1]);
        printf("UART_RX_DROP=%lu UART_TX_DROP=%lu DAC_SPI=%u\r\n",
               (unsigned long)debug_console_rx_dropped(),
               (unsigned long)debug_console_tx_dropped(), (unsigned int)dac8830_last_status());
        return;
    }
    if (n == 2 && (!strcmp(v[0], "M1") || !strcmp(v[0], "M2")) &&
        number(v[1], -4096, 4096, &value)) {
        motor = (unsigned int)(v[0][1] - '1');
        if (move(motor, (int32_t)value)) {
            if (motor == 1U) lens_af_on_manual_focus(HAL_GetTick());
            printf("OK\r\n"); return;
        }
    } else if (n == 2 && (!strcmp(v[0], "STEP1") || !strcmp(v[0], "STEP2")) &&
               number(v[1], 1, 4096, &value)) {
        step_count[v[0][4] - '1'] = (uint16_t)value;
         printf("OK\r\n"); return;
    } else if (n == 2 && !strcmp(v[0], "IRIS")) {
        if (!strcmp(v[1], "OFF")) {
            ms41908m_iris_stop(dev); ms41908m_iris_set_enable(dev, false);
            iris_enabled = 0; lens_af_set_iris(0U, iris_target); printf("OK\r\n"); return;
        }
        if (number(v[1], 0, 1023, &value) && iris_set((uint16_t)value)) {
            printf("OK\r\n"); return;
        }
    } else if (n == 2 && !strcmp(v[0], "IRCUT")) {
        if ((!strcmp(v[1], "OPEN") || !strcmp(v[1], "CLOSE")) &&
            ircut_set(!strcmp(v[1], "OPEN"))) { printf("OK\r\n"); return; }
    } else if (n == 3 && !strcmp(v[0], "DAC") &&
               number(v[2], -10000, 10000, &value)) {
        dac_ok = 1;
        if (!strcmp(v[1], "A") || !strcmp(v[1], "AB")) dac_ok &= dac_set(0, (int32_t)value);
        if (!strcmp(v[1], "B") || !strcmp(v[1], "AB")) dac_ok &= dac_set(1, (int32_t)value);
        if (!strcmp(v[1], "A") || !strcmp(v[1], "B") || !strcmp(v[1], "AB")) {
            printf(dac_ok ? "OK\r\n" : "ERR SPI\r\n"); return;
        }
    } else if (n == 2 && !strcmp(v[0], "READ") && dev) {
        char *end;
        errno = 0; value = strtol(v[1], &end, 0);
        if (!errno && *v[1] && !*end && value >= 0 && value <= 0x2B) {
            esp_err_t ret = ms41908m_read_reg(dev, (uint8_t)value, &reg);
            if (ret == ESP_OK) printf("REG %02lX=%04X\r\n", value, reg);
            else printf("ERR READ %d\r\n", ret);
            return;
        }
    }
    if (!connected && (!strcmp(v[0], "M1") || !strcmp(v[0], "M2") ||
                       !strcmp(v[0], "IRIS") || !strcmp(v[0], "IRCUT")))
        printf("ERR OFFLINE: send DIAG; check PE5 RSTB and PB14 SOUT\r\n");
    else printf("ERR\r\n");
}

static void serial_poll(void)
{
    char line[DEBUG_LINE_SIZE];
    if (debug_console_readline(line)) command(line);
}

/* 按顺序初始化 DAC、RS485、镜头驱动、Jetson UART 与遥控 CAN。 */
void lens_app_init(void)
{
    printf("FW F407 r26 GYRO+VISION+SENSORS+CANv2+LENS+RS485+LASER USART6 PC6/PC7 115200 8N1\r\n");
    dac8830_init();
    rs485_motor_init();
    dac_set(0, 0); dac_set(1, 0);
    connect_driver();
    lim_debounced = read_limit_raw();
    lim_cnt[0] = lim_cnt[1] = 0U;
    lens_af_init();
    /* 上电自动开启黄金光圈 600，无需通过 F103 或串口手动开启。 */
    if (connected) (void)iris_set(iris_target);
    was_boot_init = lens_af_is_initializing();
    boot_ready_at = HAL_GetTick();
    if (was_boot_init) {
        vision_uart_suspend();
    } else {
        vision_uart_init();
    }
    remote_can_init();
    app_inited = 1U;
    printf("Console ready. Send HELP.\r\n");
}

uint8_t lens_app_led_state(void)
{
    if (!app_inited) return LENS_LED_INIT;
    if (!connected) return LENS_LED_FAULT;
    if (lens_af_is_initializing() || lens_af_is_homing()) return LENS_LED_INIT;
    if (lens_af_init_failed()) return LENS_LED_FAULT;
    return LENS_LED_READY;
}

/* 先处理 RS485 回复，再处理视觉接收、遥控命令和电机调度；之后处理镜组、光耦限位自动对焦及本地命令。 */
void lens_app_poll(void)
{
    uint8_t busy_mask, cur_init, standalone_az;
    limit_poll();
    rs485_motor_poll();
    motor_poll();
    cur_init = lens_af_is_initializing();
    if (was_boot_init && !cur_init) {
        uint16_t reg20 = 0, reg04 = 0;
        was_boot_init = 0U;
        boot_ready_at = HAL_GetTick();
        /* 镜头拉到最广角停稳后复核 MS41908 在线并在零步进负载下重新锁紧 IRIS 600，随后再放开视觉串口。 */
        if (connected) {
            if (ms41908m_read_reg(dev, MS41908M_REG_SPWM_CTRL, &reg20) != ESP_OK ||
                ms41908m_read_reg(dev, MS41908M_REG_HALL_BIAS, &reg04) != ESP_OK ||
                reg20 != dev->spwm_ctrl_cache) {
                connected = 0U;
            } else {
                (void)iris_set(iris_target);
            }
        }
        vision_uart_init();
    }
    if (!cur_init) {
        vision_uart_poll();
    }
    remote_can_poll();
    if (lens_af_wants_range()) {
        sensors_range_target(1U);
    }
    rs485_remote_poll();
    motor_poll();
    if (!cur_init && remote_steps && remote_motor == 0U) {
        lens_af_on_manual_zoom(HAL_GetTick());
    }
    if (!cur_init && remote_steps && remote_motor == 1U) {
        lens_af_on_manual_focus(HAL_GetTick());
    }
    if (remote_steps && connected && !remote_inhibit && !jobs[remote_motor].state &&
        !(remote_motor == 0U && lens_af_is_enabled() && lens_af_is_homed() && jobs[1].state) &&
        !lens_af_is_homing() && !cur_init && !ircut_active &&
        (uint32_t)(HAL_GetTick()-remote_lens_at)>=14U) {
        int32_t r_step = (remote_motor == 0U) ? lens_af_limit_zoom_step(remote_steps, CHUNK_STEPS) : remote_steps;
        remote_lens_at=HAL_GetTick();
        if (r_step && move(remote_motor,r_step)) remote_owned_mask |= (uint8_t)(1U << remote_motor);
    }
    {
        int32_t z_inflight = 0;
        if (jobs[0].state >= 2U) {
            z_inflight = (jobs[0].direction == MS41908M_DIR_CCW) ? (int32_t)jobs[0].chunk : -(int32_t)jobs[0].chunk;
        } else if (jobs[0].state == 1U && jobs[0].remaining > 0U) {
            int32_t req = (int32_t)(jobs[0].remaining > CHUNK_STEPS ? CHUNK_STEPS : jobs[0].remaining);
            z_inflight = lens_af_limit_zoom_step(jobs[0].direction == MS41908M_DIR_CCW ? req : -req, CHUNK_STEPS);
        }
        lens_af_set_zoom_inflight(z_inflight);
    }
    busy_mask = (uint8_t)((jobs[0].state != 0U) | ((jobs[1].state != 0U) << 1));
    /* 初始化刚结束预留 800ms 让同时上电的 F103 完成 CAN 握手，避免握手前误判脱离 F103 而抢动变焦。 */
    standalone_az = (uint8_t)(!remote_can_online() && (!app_inited || (uint32_t)(HAL_GetTick() - boot_ready_at) >= 800U));
    lens_af_poll(HAL_GetTick(), connected, busy_mask, lim_debounced,
                 (uint8_t)(remote_inhibit || ircut_active),
                 (uint8_t)((standalone_az ? LENS_AZ_GATE_TRACK : 0U) |
                           (remote_can_auto_active() ? (LENS_AZ_GATE_TRACK | LENS_AZ_GATE_SEARCH) : 0U)),
                 move);
    if (ircut_active && (uint32_t)(HAL_GetTick() - ircut_start) >= IRCUT_PULSE_MS) {
        ircut_idle(); 
    }
    serial_poll();
    motor_poll();
}

void lens_remote_stop(uint8_t full)
{
    unsigned int i; remote_steps=0;
    /* 开机初始化(光耦回零+拉回最广角)期间完全隔离，不受 CAN 断连/锁定/模式切换影响。 */
    if (lens_af_is_initializing() || lens_af_is_homing()) return;
    if (full) {
        for (i = 0; i < 2; ++i) stop_motor(i);
        ircut_idle();
        lens_af_on_stop();
        return;
    }
    lens_af_on_stop();
    for (i=0;i<2;++i) cancel_motor_soft(i);
}
/* 镜头摇杆独立于云台自动模式；变向、切换目标电机或回中只软停摇杆自己占用的电机，
 * 绝不打断自动对焦(M2)或开机初始化，且不丢弃正在执行的 VD 步数。 */
void lens_remote_motion(int16_t steps, uint8_t focus)
{
    uint8_t m=focus?1U:0U;
    if (lens_af_is_initializing()) { remote_steps = 0; return; }
    if (!steps) remote_inhibit=0;
    if (remote_steps && (!steps || m!=remote_motor || ((steps<0)!=(remote_steps<0)))) {
        if (remote_owned_mask & (1U << remote_motor)) cancel_motor_soft(remote_motor);
    } else if (!steps && (remote_owned_mask & 3U)) {
        if (remote_owned_mask & 1U) cancel_motor_soft(0U);
        if (remote_owned_mask & 2U) cancel_motor_soft(1U);
    }
    /* 当手动接管变焦(M1)或对焦(M2)时，软停该轴正在进行的自动变焦/对焦批次让手动优先。 */
    if (steps && jobs[m].state && !(remote_owned_mask & (1U << m))) {
        cancel_motor_soft(m);
    }
    remote_motor=m; remote_steps=remote_inhibit?0:steps;
}
uint8_t lens_remote_flags(void)
{
    return (connected?1U:0U)|(iris_enabled?4U:0U)|(ircut_active?8U:0U)|(remote_inhibit?64U:0U);
}
uint16_t lens_remote_iris(void) { return iris_target; }
uint8_t lens_remote_command(uint8_t op, int32_t value)
{
    if (lens_af_is_initializing()) return 3;
    if (op>=5 && op<=7) {
        int ok=1;
        if (value < -10000 || value > 10000) return 1;
        if (op==5 || op==7) ok &= dac_set(0,value);
        if (op==6 || op==7) ok &= dac_set(1,value);
        return ok?0:4;
    }
    if (!connected) return 2;
    if (motor_busy() || remote_steps || ircut_active) return 3;
    if (op==2 && value>=0 && value<=1023) return iris_set((uint16_t)value)?0:4;
    if (op==3 && value==0) {
        ms41908m_iris_stop(dev); ms41908m_iris_set_enable(dev,false); iris_enabled=0;
        lens_af_set_iris(0U, iris_target); return 0;
    }
    if (op==4 && (value==0 || value==1)) return ircut_set((uint8_t)value)?0:4;
    return 1;
}
