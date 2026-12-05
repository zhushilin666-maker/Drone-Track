/* 自动云台控制：视觉比例外环、自适应 Singer-KF 延迟预测与双前馈、有限弱积分、IMU 速度反馈和输出斜坡。仅 LensTask 调用。
 * 速度单位为电机轴 0.01°/s，按 10:1 减速比换算，1000 约等于输出轴 1°/s。
 * 相机 IMU 测量相对惯性空间的角速度；转动底盘时同时包含底盘扰动和电机补偿，不能直接等同电机相对转速。 */
#include "gimbal_control.h"
#include "lens_autofocus.h"
#include "target_kf.h"
#include "main.h"
#include "vision_track.h"
#include "sensors.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>

/* Signed 1..3 selects gyro X/Y/Z; sign aligns positive motor motion to positive rate.
 * Zero means unconfigured: no assumption about the physical mounting. */
/* 轴映射依次是俯仰、水平；绝对值 1/2/3 表示 IMU X/Y/Z，符号用于对齐电机正方向。默认俯仰 -X、水平 +Z。 */
static int8_t imu_axes[2] = {GIMBAL_IMU_PITCH_AXIS, GIMBAL_IMU_YAW_AXIS};
/* 分别保存两轴陀螺零偏、滤波后的角速度及当前斜坡输出。 */
static int32_t gyro_bias[2] = {GIMBAL_PITCH_GYRO_BIAS, GIMBAL_YAW_GYRO_BIAS};
static int32_t gyro_filtered[2], output[2];
/* 积分以速度乘 1000 保存，保留整数运算中的小数；失效、换目标或切模式时清零。 */
static int64_t integral[2]; /* motor speed * 1000, retaining fractional integration */
/* 比例倍率采用千分值。 */
static int32_t kp_gains[2] = {GIMBAL_PITCH_KP_PERMILLE, GIMBAL_YAW_KP_PERMILLE};
/* 积分增益分别对应俯仰和水平，可通过调试串口修改。 */
static int32_t ki_gains[2] = {GIMBAL_PITCH_KI, GIMBAL_YAW_KI};
/* 两轴加速度斜坡上限（电机轴 0.01°/s²），可通过 GIMBAL ACCEL 在线调节。 */
static int32_t accel_limits[2] = {GIMBAL_PITCH_ACCEL, GIMBAL_YAW_ACCEL};
/* 记录本轮计算目标是否达到任一轴的软件速度上限。 */
static uint8_t speed_limited;
/* IMU 角速度误差修正系数，使用千分值。 */
static int32_t gyro_gain = GIMBAL_GYRO_GAIN_PERMILLE;
/* Image-center angular scale in millidegrees per full frame; zero disables KF feedforward. */
static int32_t ff_scale[2] = {GIMBAL_PITCH_FF_MDEG, GIMBAL_YAW_FF_MDEG};
static int32_t ff_rate[2];
static uint32_t ff_seq, ff_capture_at, ff_rx_at;
static uint8_t ff_ready;
static uint8_t ff_align = 1;
/* 惯性系自适应 Singer 卡尔曼预测器状态与参数：
 * alpha=7.0f 加快急停加速度衰减，q_base=160，r_mdeg=140 (0.0196 deg^2)，ka=0ms。 */
static target_kf_t target_kf[2];
static target_kf_cfg_t kf_cfg = {7.0f, 160.0f, 0.0196f, 4.0f, 40.0f, 0.0f};

typedef struct { uint32_t at; int32_t rate[2]; } gyro_history_entry_t;
#define GYRO_HISTORY_SIZE 32U
#define GYRO_HISTORY_GAP_MS 60U
static gyro_history_entry_t gyro_history[GYRO_HISTORY_SIZE];
static uint8_t gyro_history_head, gyro_history_count;
typedef struct {
    uint32_t calls, intervals, interval_max, interval_bins[5];
    uint32_t frames, wait_max, wait_bins[5], aligned, fallback;
    uint32_t last_seq;
    uint8_t have_seq;
} control_timing_t;
static control_timing_t timing;
/* 记录上次控制时间、上次 IMU 采样时间和当前目标编号。 */
static uint32_t control_at, gyro_at, target_id;
/* 分别标记控制是否运行、滤波器是否初始化、本轮是否使用 IMU。 */
static uint8_t running, gyro_ready, imu_used;
/* 保存最近一次控制状态，供 TRACKSTAT 排查停止原因。 */
static const char *control_reason = "INACTIVE";
/* 向诊断模块提供当前控制状态字符串。 */
const char *gimbal_control_reason(void) { return control_reason; }

/* 清除积分、滤波、卡尔曼预测和斜坡输出，不修改运行参数；重新跟踪时从零速度渐进启动。 */
void gimbal_control_reset(void)
{
    running = gyro_ready = imu_used = 0;
    output[0] = output[1] = 0;
    integral[0] = integral[1] = 0;
    ff_ready = 0;
    ff_rate[0] = ff_rate[1] = 0;
    gyro_history_head = gyro_history_count = 0;
    timing.have_seq = 0;
    target_kf_reset(&target_kf[0]);
    target_kf_reset(&target_kf[1]);
    control_reason = "INACTIVE";
    speed_limited = 0;
}

static int32_t clamp(int32_t x, int32_t limit)
{
    if (x > limit) return limit;
    if (x < -limit) return -limit;
    return x;
}

/* Time buckets in milliseconds: 0..5, 6..10, 11..20, 21..50, >50. */
static void timing_record(uint32_t value, uint32_t *maximum, uint32_t bins[5])
{
    unsigned int bucket = value <= 5U ? 0U : value <= 10U ? 1U : value <= 20U ? 2U : value <= 50U ? 3U : 4U;
    if (value > *maximum) *maximum = value;
    ++bins[bucket];
}

/* Average held, filtered gyro samples over an estimated image interval. */
static int gyro_average(uint32_t begin, uint32_t end, int32_t result[2])
{
    unsigned int i, index, first;
    const gyro_history_entry_t *previous = NULL;
    uint32_t cursor = begin, duration = end - begin;
    int64_t total[2] = {0, 0};
    if (!duration || duration > 150U || !gyro_history_count) return 0;
    first = (gyro_history_head + GYRO_HISTORY_SIZE - gyro_history_count) % GYRO_HISTORY_SIZE;
    for (i = 0; i < gyro_history_count; ++i) {
        index = (first + i) % GYRO_HISTORY_SIZE;
        if ((int32_t)(gyro_history[index].at - begin) <= 0) previous = &gyro_history[index];
        else break;
    }
    if (!previous || (uint32_t)(begin - previous->at) > GYRO_HISTORY_GAP_MS) return 0;
    for (; i < gyro_history_count; ++i) {
        const gyro_history_entry_t *next = &gyro_history[(first + i) % GYRO_HISTORY_SIZE];
        uint32_t segment_end = (int32_t)(next->at - end) < 0 ? next->at : end;
        uint32_t span = segment_end - cursor;
        if ((uint32_t)(segment_end - previous->at) > GYRO_HISTORY_GAP_MS) return 0;
        total[0] += (int64_t)previous->rate[0] * span;
        total[1] += (int64_t)previous->rate[1] * span;
        cursor = segment_end;
        if (cursor == end) break;
        previous = next;
    }
    if (cursor != end) {
        if ((uint32_t)(end - previous->at) > GYRO_HISTORY_GAP_MS) return 0;
        total[0] += (int64_t)previous->rate[0] * (end - cursor);
        total[1] += (int64_t)previous->rate[1] * (end - cursor);
    }
    result[0] = (int32_t)(total[0] / duration);
    result[1] = (int32_t)(total[1] / duration);
    return 1;
}

/* 根据控制间隔限制速度变化；减速或反向使用两倍加速度，缩短刹车时间。 */
static int32_t slew(int32_t current, int32_t target, int32_t accel, uint32_t dt)
{
    if ((current > 0 && target < current) || (current < 0 && target > current)) accel *= 2;
    int32_t step = (int32_t)((int64_t)accel * dt / 1000);
    return current + clamp(target - current, step);
}

/* 控制入口由 LensTask 在自动模式调用：
 * 视觉有效性 -> IMU 滤波 -> 自适应 Singer-KF 更新与延迟预测 -> 动态死区 PI + 双前馈 + IMU 阻尼 -> 斜坡限幅。 */
void gimbal_control_command(int32_t *pitch, int32_t *yaw, uint32_t now)
{
    int32_t desired[2] = {0, 0};
    int32_t limits[2] = {VISION_PITCH_MAX, VISION_YAW_MAX};
    int32_t dummy_p, dummy_y;
    sensors_imu_sample_t imu;
    unsigned int i;
    uint32_t dt;
    const vision_track_state_t *v = vision_track_state();

    vision_track_command(&dummy_p, &dummy_y, now);
    ++timing.calls;
    if (running) {
        ++timing.intervals;
        timing_record(now - control_at, &timing.interval_max, timing.interval_bins);
    }
    *pitch = *yaw = 0;

    if (!v->valid) {
        gimbal_control_reset();
        control_reason = "VISION_INVALID_OR_STALE";
        return;
    }
    if (running && ((uint32_t)(now - control_at) > 100U || target_id != v->track_id)) {
        gimbal_control_reset();
    }
    if (!timing.have_seq || timing.last_seq != v->seq) {
        ++timing.frames;
        timing_record(now - v->received_ms, &timing.wait_max, timing.wait_bins);
        timing.last_seq = v->seq;
        timing.have_seq = 1;
    }

    dt = running ? (uint32_t)(now - control_at) : 20U;
    if (dt > 50U) dt = 50U;

    /* 1. IMU 采样与低通滤波更新 */
    if (imu_axes[0] && imu_axes[1]) {
        if (!sensors_imu_get(&imu)) {
            gimbal_control_reset();
            control_reason = "IMU_INVALID_OR_STALE";
            return;
        }
        if (!gyro_ready || imu.sampled_ms != gyro_at) {
            uint32_t sample_dt = imu.sampled_ms - gyro_at;
            if (sample_dt > 100U) sample_dt = 100U;
            for (i = 0; i < 2; ++i) {
                int axis = imu_axes[i];
                int32_t rate = (axis > 0 ? imu.gyro_mdps[axis - 1] : -imu.gyro_mdps[-axis - 1]) - gyro_bias[i];
                if (!gyro_ready) gyro_filtered[i] = rate;
                else gyro_filtered[i] += (int32_t)((int64_t)(rate - gyro_filtered[i]) * sample_dt / (GIMBAL_GYRO_FILTER_MS + sample_dt));
            }
            gyro_ready = 1;
            gyro_at = imu.sampled_ms;
            gyro_history[gyro_history_head].at = imu.sampled_ms;
            gyro_history[gyro_history_head].rate[0] = gyro_filtered[0];
            gyro_history[gyro_history_head].rate[1] = gyro_filtered[1];
            gyro_history_head = (uint8_t)((gyro_history_head + 1U) % GYRO_HISTORY_SIZE);
            if (gyro_history_count < GYRO_HISTORY_SIZE) ++gyro_history_count;
        }
        imu_used = 1;
    } else {
        imu_used = 0;
    }

    /* 2. 按当前镜头光学变焦倍率动态折算全画幅视场角与外环 KP/KI，保持长焦端物理角刚度恒定不震荡 */
    uint16_t zoom_mag = lens_af_zoom_mag_permille();
    int32_t eff_ff[2], eff_kp[2], eff_ki[2];
    if (zoom_mag < 1000U) zoom_mag = 1000U;
    for (i = 0; i < 2; ++i) {
        eff_ff[i] = ff_scale[i] ? (int32_t)(((int64_t)ff_scale[i] * 1000L + zoom_mag / 2U) / zoom_mag) : 0L;
        eff_kp[i] = (int32_t)(((int64_t)kp_gains[i] * 1000L + zoom_mag / 2U) / zoom_mag);
        if (eff_kp[i] < 100L) eff_kp[i] = 100L;
        eff_ki[i] = (int32_t)(((int64_t)ki_gains[i] * 1000L + zoom_mag / 2U) / zoom_mag);
    }

    /* 3. 当开启 FF（FOV 已标定）且 IMU 可用时，收到新视觉帧即更新自适应 Singer-KF */
    if (imu_used && (eff_ff[0] || eff_ff[1]) && (!ff_ready || ff_seq != v->seq)) {
        uint32_t captured_at = v->received_ms - v->age_ms - v->wire_ms;
        int32_t signed_dt = (int32_t)(captured_at - ff_capture_at);
        /* 防止高帧率下 age_ms 抖动导致 frame_dt 过小或下溢从而误清零 KF */
        if (ff_ready && (signed_dt < 4 || signed_dt > 200)) {
            signed_dt = (int32_t)(v->received_ms - ff_rx_at);
        }
        if (!ff_ready || (signed_dt >= 4 && signed_dt <= 200)) {
            uint32_t frame_dt = ff_ready ? (uint32_t)signed_dt : 0U;
            int32_t raw_err[2] = {(int32_t)v->cy - 500000L, 500000L - (int32_t)v->cx};
            int32_t comp[2] = {gyro_filtered[0], gyro_filtered[1]};

            if (ff_ready && frame_dt >= 5U && frame_dt <= 150U && ff_align) {
                if (gyro_average(ff_capture_at, captured_at, comp)) ++timing.aligned;
                else ++timing.fallback;
            }
            for (i = 0; i < 2; ++i) {
                if (eff_ff[i]) {
                    float err_deg = (float)raw_err[i] * (float)eff_ff[i] * 1e-9f;
                    float gyro_dps = (float)comp[i] * 0.001f;
                    float dt_s = ff_ready ? ((float)frame_dt * 0.001f) : 0.0f;
                    target_kf_update(&target_kf[i], &kf_cfg, err_deg, gyro_dps, dt_s);
                }
            }
            ff_capture_at = captured_at;
            ff_rx_at = v->received_ms;
            ff_ready = 1;
        }
        ff_seq = v->seq;
    }

    /* 4. 计算曝光时刻到当前时刻的相机平均角速度，供延迟前向预测使用 */
    int32_t delay_comp[2] = {gyro_filtered[0], gyro_filtered[1]};
    uint32_t delay_ms = (ff_ready && (int32_t)(now - ff_capture_at) > 0) ? (now - ff_capture_at) : 0U;
    if (imu_used && ff_ready && delay_ms >= 2U && delay_ms <= 120U && ff_align) {
        gyro_average(ff_capture_at, now, delay_comp);
    }

    /* 5. 逐轴计算：延迟预测误差 + 双前馈 + 动态死区比例 + 限幅弱积分 + IMU 阻尼 */
    for (i = 0; i < 2; ++i) {
        int32_t raw_err = (i == 0) ? (int32_t)v->cy - 500000L : 500000L - (int32_t)v->cx;
        int32_t eff_err = raw_err;
        int32_t p_scale = (i == 0) ? VISION_PITCH_P_SCALE : VISION_YAW_P_SCALE;
        uint8_t kf_active = (uint8_t)(imu_used && eff_ff[i] && target_kf[i].initialized);
        uint8_t maneuvering = 0;

        ff_rate[i] = 0;
        if (kf_active) {
            float pred_err_deg = 0.0f, vff_dps = 0.0f;
            target_kf_predict(&target_kf[i], &kf_cfg,
                              (float)(delay_ms + GIMBAL_PREDICT_EXTRA_MS) * 0.001f,
                              (float)delay_comp[i] * 0.001f,
                              &pred_err_deg, &vff_dps);
            float scale_deg_per_ppm = (float)eff_ff[i] * 1e-9f;
            float pred_ppm = pred_err_deg / scale_deg_per_ppm;
            if (pred_ppm > 1000000.0f) pred_ppm = 1000000.0f;
            if (pred_ppm < -1000000.0f) pred_ppm = -1000000.0f;
            eff_err = (int32_t)lroundf(pred_ppm);
            ff_rate[i] = clamp((int32_t)lroundf(vff_dps * 1000.0f), limits[i]);
            maneuvering = (uint8_t)(target_kf[i].nis > kf_cfg.nis_thresh);
        }

        /* 动态死区：目标速度 > 0.5 deg/s 时取消死区紧咬中心；静止时保留 VISION_DEADBAND 防微震 */
        int32_t db = (kf_active && (ff_rate[i] > 500 || ff_rate[i] < -500)) ? 0L : VISION_DEADBAND;
        int32_t base_speed = 0;
        if (eff_err > db) {
            base_speed = (int32_t)((int64_t)(eff_err - db) * p_scale / (500000L - db));
        } else if (eff_err < -db) {
            base_speed = (int32_t)((int64_t)(eff_err + db) * p_scale / (500000L - db));
        }

        desired[i] = clamp((int32_t)((int64_t)base_speed * eff_kp[i] / 1000), limits[i]);

        /* 解除 FF 与 KI 互斥：开启 KF 前馈时改为限幅 15% 的弱积分，且高机动时冻结积分防过冲 */
        int64_t i_limit = kf_active ? ((int64_t)limits[i] * 150L) : ((int64_t)limits[i] * 1000L);
        if (!maneuvering && eff_err <= GIMBAL_I_ZONE && eff_err >= -GIMBAL_I_ZONE &&
            (eff_err > db || eff_err < -db)) {
            int32_t combined = desired[i] + ff_rate[i] + (int32_t)(integral[i] / 1000);
            if ((combined < limits[i] || eff_err < 0) && (combined > -limits[i] || eff_err > 0)) {
                integral[i] += (int64_t)eff_err * eff_ki[i] * dt / 500000L;
            }
            if (integral[i] > i_limit) integral[i] = i_limit;
            if (integral[i] < -i_limit) integral[i] = -i_limit;
        }

        /* 合成 PI + 双前馈，再叠加 IMU 惯性速度误差阻尼 */
        desired[i] = clamp(desired[i] + (int32_t)(integral[i] / 1000) + ff_rate[i], limits[i]);
        if (imu_used) {
            int32_t damping = (int32_t)((int64_t)(gyro_filtered[i] - desired[i]) * gyro_gain / 1000);
            damping = clamp(damping, p_scale / 3);
            desired[i] = clamp(desired[i] - damping, limits[i]);
        }
    }

    /* 5. 非对称加速度斜坡输出 */
    output[0] = slew(output[0], desired[0], accel_limits[0], dt);
    output[1] = slew(output[1], desired[1], accel_limits[1], dt);
    speed_limited = (uint8_t)(desired[0] >= limits[0] || desired[0] <= -limits[0] ||
                              desired[1] >= limits[1] || desired[1] <= -limits[1]);
    running = 1;
    control_at = now;
    target_id = v->track_id;
    *pitch = output[0];
    *yaw = output[1];
    control_reason = (output[0] || output[1]) ? "ACTIVE" : "ACTIVE_ZERO_OUTPUT";
}

static int number(const char *s, long low, long high, long *out)
{
    char *end;
    long x;
    if (!*s) return 0;
    errno = 0;
    x = strtol(s, &end, 10);
    if (errno || *end || x < low || x > high) return 0;
    *out = x;
    return 1;
}

/* GIMBAL 调试命令的参数只保存在 RAM；修改参数前需退出自动并松开 PA2。 */
int gimbal_control_console(const char *line, int allow_config)
{
    char copy[128], *parts[6], *s;
    unsigned int n = 0;
    long a, b, c;
    if (strcmp(line, "GIMBAL") && strncmp(line, "GIMBAL ", 7)) return 0;
    if (!strcmp(line, "GIMBAL TIMING") || !strcmp(line, "GIMBAL TIMING RESET")) {
        if (!strcmp(line, "GIMBAL TIMING RESET")) {
            memset(&timing, 0, sizeof(timing));
            printf("OK GIMBAL TIMING RESET\r\n");
        } else {
            printf("TIMING calls=%lu intervals=%lu max_ms=%lu bins=%lu,%lu,%lu,%lu,%lu\r\n",
                (unsigned long)timing.calls, (unsigned long)timing.intervals, (unsigned long)timing.interval_max,
                (unsigned long)timing.interval_bins[0], (unsigned long)timing.interval_bins[1],
                (unsigned long)timing.interval_bins[2], (unsigned long)timing.interval_bins[3], (unsigned long)timing.interval_bins[4]);
            printf("TIMING frames=%lu wait_max_ms=%lu bins=%lu,%lu,%lu,%lu,%lu aligned=%lu fallback=%lu mode=%u\r\n",
                (unsigned long)timing.frames, (unsigned long)timing.wait_max,
                (unsigned long)timing.wait_bins[0], (unsigned long)timing.wait_bins[1],
                (unsigned long)timing.wait_bins[2], (unsigned long)timing.wait_bins[3], (unsigned long)timing.wait_bins[4],
                (unsigned long)timing.aligned, (unsigned long)timing.fallback, ff_align);
        }
        return 1;
    }
    if (!strcmp(line, "GIMBAL") || !strcmp(line, "GIMBAL STATUS")) {
        sensors_imu_sample_t imu;
        sensors_imu_get(&imu);
        printf("GIMBAL running=%u IMU_axes=%d,%d used=%u valid=%u age_ms=%lu KD=%ld out=%ld,%ld\r\n",
            running, imu_axes[0], imu_axes[1], imu_used, imu.valid, (unsigned long)(HAL_GetTick() - imu.sampled_ms),
            (long)gyro_gain, (long)output[0], (long)output[1]);
        printf("GIMBAL reason=%s\r\n", gimbal_control_reason());
        printf("CENTER tol_ppm=%ld I_speed=%ld,%ld KI=%ld,%ld\r\n", (long)VISION_DEADBAND,
            (long)(integral[0] / 1000), (long)(integral[1] / 1000), (long)ki_gains[0], (long)ki_gains[1]);
        uint16_t zmag = lens_af_zoom_mag_permille();
        printf("RESPONSE KP_permille=%ld,%ld zoom_mag=%u.%02ux speed_limited=%u\r\n",
            (long)kp_gains[0], (long)kp_gains[1], zmag / 1000U, (zmag % 1000U) / 10U, speed_limited);
        printf("FEEDFORWARD scale_md_per_frame=%ld,%ld rate_motor_0.01dps=%ld,%ld\r\n",
            (long)ff_scale[0], (long)ff_scale[1], (long)ff_rate[0], (long)ff_rate[1]);
        printf("KF q_base=%ld r_mdeg=%ld ka_ms=%ld nis=%.1f,%.1f q_scale=%.1f,%.1f\r\n",
            (long)lroundf(kf_cfg.q_base), (long)lroundf(sqrtf(kf_cfg.r_meas) * 1000.0f),
            (long)lroundf(kf_cfg.ka_sec * 1000.0f),
            (double)target_kf[0].nis, (double)target_kf[1].nis,
            (double)target_kf[0].q_scale, (double)target_kf[1].q_scale);
        printf("LIMIT motor_0.01dps=%ld,%ld ACCEL motor_0.01dps2=%ld,%ld\r\n",
            (long)VISION_PITCH_MAX, (long)VISION_YAW_MAX,
            (long)accel_limits[0], (long)accel_limits[1]);
        printf("GYRO_mdps=%ld,%ld,%ld ANGLE_mdeg=%ld,%ld,%ld BIAS_mdps=%ld,%ld\r\n",
            (long)imu.gyro_mdps[0], (long)imu.gyro_mdps[1], (long)imu.gyro_mdps[2],
            (long)imu.angle_mdeg[0], (long)imu.angle_mdeg[1], (long)imu.angle_mdeg[2], (long)gyro_bias[0], (long)gyro_bias[1]);
        return 1;
    }
    if (!allow_config) {
        printf("ERR GIMBAL: select manual and release PA2 before configuration\r\n");
        return 1;
    }
    if (strlen(line) >= sizeof(copy)) goto invalid;
    strcpy(copy, line);
    s = strtok(copy, " \t");
    while (s && n < 6U) {
        parts[n++] = s;
        s = strtok(NULL, " \t");
    }
    if (s || n < 3U) goto invalid;
    if (n == 3U && !strcmp(parts[1], "IMU") && !strcmp(parts[2], "OFF")) {
        imu_axes[0] = imu_axes[1] = 0;
    } else if (n == 4U && !strcmp(parts[1], "IMU") && number(parts[2], -3, 3, &a) && number(parts[3], -3, 3, &b) &&
               a && b && labs(a) != labs(b)) {
        imu_axes[0] = (int8_t)a;
        imu_axes[1] = (int8_t)b;
    } else if (n == 4U && !strcmp(parts[1], "BIAS") && number(parts[2], -20000, 20000, &a) && number(parts[3], -20000, 20000, &b)) {
        gyro_bias[0] = (int32_t)a;
        gyro_bias[1] = (int32_t)b;
    } else if ((n == 3U || n == 4U) && !strcmp(parts[1], "KP") &&
               number(parts[2], GIMBAL_KP_MIN_PERMILLE, GIMBAL_KP_MAX_PERMILLE, &a) &&
               (n == 3U || number(parts[3], GIMBAL_KP_MIN_PERMILLE, GIMBAL_KP_MAX_PERMILLE, &b))) {
        kp_gains[0] = (int32_t)a;
        kp_gains[1] = (int32_t)(n == 3U ? a : b);
    } else if (n == 4U && !strcmp(parts[1], "KI") && number(parts[2], 0, 40000, &a) && number(parts[3], 0, 80000, &b)) {
        ki_gains[0] = (int32_t)a;
        ki_gains[1] = (int32_t)b;
    } else if (n == 3U && !strcmp(parts[1], "KD") && number(parts[2], 0, 1000, &a)) {
        gyro_gain = (int32_t)a;
    } else if (n == 4U && !strcmp(parts[1], "FF") && number(parts[2], 0, 120000, &a) && number(parts[3], 0, 120000, &b)) {
        ff_scale[0] = (int32_t)a;
        ff_scale[1] = (int32_t)b;
    } else if (n == 3U && !strcmp(parts[1], "ALIGN") && number(parts[2], 0, 1, &a)) {
        ff_align = (uint8_t)a;
    } else if (n == 4U && !strcmp(parts[1], "ACCEL") && number(parts[2], 10000, 600000, &a) && number(parts[3], 10000, 600000, &b)) {
        accel_limits[0] = (int32_t)a;
        accel_limits[1] = (int32_t)b;
    } else if (n == 5U && !strcmp(parts[1], "KF") &&
               number(parts[2], 1, 1000, &a) && number(parts[3], 5, 500, &b) && number(parts[4], 0, 100, &c)) {
        kf_cfg.q_base = (float)a;
        kf_cfg.r_meas = ((float)b * 0.001f) * ((float)b * 0.001f);
        kf_cfg.ka_sec = (float)c * 0.001f;
    } else {
        goto invalid;
    }
    gimbal_control_reset();
    printf("OK GIMBAL (RAM only)\r\n");
    return 1;
invalid:
    printf("GIMBAL STATUS | TIMING [RESET] | IMU <pitch> <yaw> | IMU OFF | BIAS <p> <y> | KD <0..1000> | KP <pitch_or_both> [yaw] (%ld..%ld) | KI <pitch> <yaw> | FF <pitch> <yaw> | ALIGN <0|1> | ACCEL <p> <y> | KF <q_base:1..1000> <r_mdeg:5..500> <ka_ms:0..100>\r\n",
        (long)GIMBAL_KP_MIN_PERMILLE, (long)GIMBAL_KP_MAX_PERMILLE);
    return 1;
}

