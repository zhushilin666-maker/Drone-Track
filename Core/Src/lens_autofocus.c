/* 变焦/对焦步数追踪、两段式光耦限位回零(PA12=变焦限位, PA11=对焦限位, 0V触发)、
 * 运行超程保护、换向虚拟齿隙补偿与二维(变焦四点三次曲线 × 1/距离)查表自动对焦。
 * 标定参数直接固化于代码中(不依赖内部 Flash 扇区)，更换任意新 F407 芯片烧录即用。
 * 坐标约定：物理限位点(0V下降沿)为逻辑 pos=0，远离限位方向递增至 max_steps。 */
#include "lens_autofocus.h"
#include "vision_track.h"
#include "sensors.h"
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#define LENS_ZOOM_MAX_STEPS 5200U
#define LENS_MAX_STROKE 16384U
#define LENS_MIN_STROKE 100U
#define LENS_MAX_BACKLASH 200U
#define LENS_MOVE_LIMIT 4096L
#define LENS_HOME_COARSE_STEP 24L
#define LENS_HOME_BACKOFF_STEP 12L
#define LENS_HOME_FINE_STEP 2L
#define LENS_HOME_CLEAR_STEPS 24L
#define LENS_HOME_EXTRA_BUDGET 400U
#define LENS_HOME_INIT_BACKOFF_BUDGET 1200U
#define LENS_HOME_BACKOFF_BUDGET 400U
#define LENS_AF_MANUAL_HOLD_MS 2000U
#define LENS_AZ_MANUAL_HOLD_MS 2500U   /* 手动推动变焦摇杆后暂停自动变焦 2.5s */
#define LENS_AF_MIN_INTERVAL_MS 14U
#define LENS_AZ_MIN_INTERVAL_MS 14U    /* 由 M1/M2 空闲状态自动对齐 2-VD 节拍(33.3ms)，与 M2 同帧同步 */
#define LENS_AF_MAX_STEP_PER_CMD 16L   /* 单次严格匹配 1 个 VD 分块(16步)，杜绝多块盲跑越过拱顶跑焦 */
#define LENS_AZ_MAX_IN_STEP 16L        /* 单拍放大上限匹配 VD 分块(16步) */
#define LENS_AZ_MAX_OUT_STEP 16L       /* 单拍缩小上限匹配 VD 分块(16步) */
#define LENS_AZ_CENTER_GATE_PPM 180000L/* 仅当目标位于中心 ±18% 内才允许放大变焦，防止边缘放大脱锁 */
#define LENS_AZ_LOST_HOLD_MS 1500U     /* 目标丢失保持当前焦段 1.5s，超时平滑退回广角重捕 */
#define LENS_AF_MIN_EXTRAP_DM 15U      /* 近距安全 1/R 外推下限 1.5m (15 dm)，覆盖室内 2m 近目标 */
#define LENS_AF_RANGE_HOLD_MS 1500U    /* 测距对空无回波保持时间，超时平滑回退无穷远 */
#define LENS_AF_RANGE_DECAY_MS 50U     /* 超时回退远距步进周期 */
#define LENS_AF_FAR_CONFIRM_SAMPLES 5U /* 近距目标防激光穿透背景所需的连续远距确认帧数 */

enum {
    AZ_MODE_OFF = 0,
    AZ_MODE_AUTO = 1, /* 默认：F103 自动跟踪模式或脱离 F103 自主运行时自动变焦 */
    AZ_MODE_ON = 2    /* 强制开启：只要视觉捕获有效目标即自动变焦 */
};

enum {
    HOME_IDLE = 0,
    HOME_BACKOFF_INIT = 1, /* 启动时已在0V限位，先退开至高电平+余量 */
    HOME_SEEK_COARSE = 2,  /* 快速(24步/次)向限位逼近，遇0V立即停 */
    HOME_BACKOFF_FINE = 3, /* 退开至高电平+余量，准备精找下降沿 */
    HOME_FINE = 4,         /* 低速(2步/次)精找 HIGH->LOW 下降沿 */
    HOME_DONE = 5
};

enum {
    BOOT_DONE = 0,
    BOOT_HOMING = 1,    /* 开机阶段1: 两段式光耦限位回零至 (0,0) */
    BOOT_GOTO_WIDE = 2  /* 开机阶段2: 回零后自动拉到最广角端 (5200) 并合焦 */
};

typedef struct {
    uint16_t max_steps[2];      /* M1 变焦、M2 对焦有效行程 (100..16384) */
    int8_t home_dir[2];         /* 指向限位开关的电机方向：-1=CW(负) 1=CCW(正) */
    int8_t az_tele_dir;         /* 光学放大(长焦)对应的逻辑坐标方向：-1=朝 pos=0 放大，+1=朝 max_steps 放大 */
    uint8_t az_mode;            /* 自动变焦模式：0=OFF, 1=AUTO(默认), 2=ON */
    uint16_t az_target_permille;/* 期望目标框 max(w,h) 占画面比例千分值，默认 120 (12.0%) */
    uint16_t zoom_max_mag_permille; /* 最长焦端相对最广角端光学放大倍率千分值，默认 6400 (6.40x) */
    int16_t iris_tele_offset;   /* 开启光圈后最长焦端球差焦点补偿步数(实测 IRIS 600 为 +30 步，随倍率自动缩放) */
    uint8_t n_zoom;             /* 变焦节点数 (2..LENS_AF_MAX_ZOOM_PTS) */
    uint8_t n_dist;             /* 距离节点数 (1..LENS_AF_MAX_DIST_PTS) */
    uint8_t af_default_on;      /* 回零后是否默认启用自动对焦 (0/1) */
    uint8_t af_deadband;        /* 自动对焦死区步数 (1..100) */
    uint8_t calibrated;         /* 是否已标定 (0/1) */
    uint8_t auto_home;          /* 上电自动执行光耦回零 (0/1) */
    uint8_t backlash[2];        /* M1/M2 换向齿轮回差补偿步数 (0..200) */
    uint16_t zoom_steps[LENS_AF_MAX_ZOOM_PTS];
    uint16_t dist_dm[LENS_AF_MAX_DIST_PTS]; /* 0.1m 单位，与 SPD1200N2 一致 */
    uint16_t focus_table[LENS_AF_MAX_ZOOM_PTS][LENS_AF_MAX_DIST_PTS];
} lens_cal_t;

static lens_cal_t cal;
static int32_t pos[2];
static int32_t play[2]; /* 齿轮啮合状态: 0=负向贴合, backlash[m]=正向贴合(与标定方向一致) */
static uint8_t homed, homing, boot_stage, af_enabled, auto_home_tries, auto_home_faulted;
static uint32_t auto_home_retry_after;
static uint8_t home_stage[2], home_clear_rem[2];
static uint32_t home_moved[2];
static uint8_t goto_active[2];
static int32_t goto_target[2];
static uint32_t manual_focus_until, manual_zoom_until, af_last_at, az_last_at;
static uint32_t az_last_seq, az_track_id, az_valid_at, az_size_ppm;
static uint8_t az_filter_ready, az_had_target, az_was_gated;
static uint16_t range_hist[3];
static uint8_t range_hist_cnt, range_hist_idx, range_far_confirm;
static uint32_t range_last_seq, range_valid_at, range_decay_at;
static uint16_t range_filtered_dm, last_target_focus;
static uint8_t iris_active;
static uint16_t iris_cur_target;
static int32_t zoom_inflight_motor;

/* 等效正向坐标系位置：正向贴合(play==backlash)时等于 pos；反向贴合(play==0)时为 pos+backlash。 */
static int32_t effective_pos(unsigned int m)
{
    int32_t eff = pos[m] + ((int32_t)cal.backlash[m] - play[m]);
    if (eff < 0) eff = 0;
    if (eff > (int32_t)cal.max_steps[m]) eff = (int32_t)cal.max_steps[m];
    return eff;
}

/* 加载实机标定固化的二维变焦×距离参数（IRIS 600 光圈原生三列分段标定：2.1m + 12.5m + 280m，15个变焦节点）。
 * 三列分段 1/R 插值可精确贴合内对焦变焦镜头的近距呼吸效应(非线性弓形移焦)，消除两列跨距过大的弦高偏差。 */
static void load_defaults(void)
{
    static const uint16_t builtin_zoom[15] = {
        0U, 200U, 400U, 600U, 800U, 1100U, 1400U, 1800U,
        2200U, 2700U, 3200U, 3800U, 4400U, 5000U, LENS_ZOOM_MAX_STEPS
    };
    static const uint16_t builtin_dist_dm[3] = {
        21U, 125U, 2800U /* 2.1m, 12.5m, 280.0m */
    };
    static const uint16_t builtin_focus[15][3] = {
        { 895U,  515U,  407U}, /* z[ 0] =    0 (最远长焦端) */
        {1273U,  993U,  928U}, /* z[ 1] =  200 */
        {1518U, 1304U, 1253U}, /* z[ 2] =  400 */
        {1673U, 1520U, 1466U}, /* z[ 3] =  600 */
        {1766U, 1651U, 1597U}, /* z[ 4] =  800 */
        {1795U, 1718U, 1681U}, /* z[ 5] = 1100 */
        {1746U, 1705U, 1672U}, /* z[ 6] = 1400 */
        {1642U, 1618U, 1596U}, /* z[ 7] = 1800 */
        {1518U, 1506U, 1486U}, /* z[ 8] = 2200 */
        {1354U, 1344U, 1330U}, /* z[ 9] = 2700 */
        {1203U, 1192U, 1186U}, /* z[10] = 3200 */
        {1036U, 1021U, 1016U}, /* z[11] = 3800 */
        { 887U,  879U,  876U}, /* z[12] = 4400 */
        { 754U,  756U,  757U}, /* z[13] = 5000 */
        { 700U,  696U,  695U}  /* z=5200：2.1 m 实测 700；12.5 m、280 m 按原广角行统一 +30 步估算 */
    };
    unsigned int i, j;
    memset(&cal, 0, sizeof(cal));
    cal.max_steps[0] = LENS_ZOOM_MAX_STEPS;
    cal.max_steps[1] = 2150U;      /* 避开实测 M2 上端机械硬限位(~2300步)，防止手动或标定撞顶丢步 */
    cal.home_dir[0] = -1;
    cal.home_dir[1] = -1;
    cal.az_tele_dir = -1;          /* PA12(pos=0)为最长焦端，max_steps(5200)为可用广角端 */
    cal.az_mode = AZ_MODE_AUTO;    /* 默认在自动跟踪模式(或脱离F103自主运行)时自动变焦 */
    cal.az_target_permille = 120U; /* 默认目标框占画面 12.0% */
    cal.zoom_max_mag_permille = 6400U; /* 实测标定表长焦/广角倍率约 6.40x */
    cal.iris_tele_offset = 0;      /* 已在默认光圈 IRIS 600 下直接完成原生二维标定 */
    cal.n_zoom = 15U;
    cal.n_dist = 3U;
    cal.af_default_on = 1U;
    cal.af_deadband = 6U;
    cal.calibrated = 1U;
    cal.auto_home = 1U;
    cal.backlash[0] = 0U;          /* 实测一体式镜头丝杆带弹簧消隙，无机械空程；设 >0 会在换向时过补偿跑焦 */
    cal.backlash[1] = 0U;
    for (i = 0; i < 15U; ++i) {
        cal.zoom_steps[i] = builtin_zoom[i];
        for (j = 0; j < 3U; ++j) {
            cal.focus_table[i][j] = builtin_focus[i][j];
        }
    }
    for (j = 0; j < 3U; ++j) {
        cal.dist_dm[j] = builtin_dist_dm[j];
    }
}

static uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

/* 距离维按高斯厚透镜/内对焦光学有理函数 f(u)=y0 + A*(u-u0)/(1+B*(u-u0)) (u=1/R) 插值：
 * - 三列及以上单调标定行精确还原内对焦镜头的近距呼吸效应弧度（消除 2.1m~12.5m 折线弦高欠补偿）；
 * - 近距安全受限外推至 1.5m (15 dm)，广角反向行自动钳位防反跑，远距钳位至最远列。 */
static float interp_dist_row(unsigned int zi, uint16_t dist_dm)
{
    unsigned int j;
    int32_t tele_idx, tele_dir, row_dir;
    uint16_t d;
    if (cal.n_dist == 1U) return (float)cal.focus_table[zi][0];
    if (dist_dm >= cal.dist_dm[cal.n_dist - 1U]) return (float)cal.focus_table[zi][cal.n_dist - 1U];

    tele_idx = (cal.az_tele_dir < 0) ? 0 : (int32_t)(cal.n_zoom - 1U);
    tele_dir = (int32_t)cal.focus_table[tele_idx][0] - (int32_t)cal.focus_table[tele_idx][1];
    row_dir = (int32_t)cal.focus_table[zi][0] - (int32_t)cal.focus_table[zi][1];
    if (dist_dm <= cal.dist_dm[0] &&
        ((tele_dir > 0 && row_dir <= 0) || (tele_dir < 0 && row_dir >= 0))) {
        return (float)cal.focus_table[zi][0];
    }
    d = (dist_dm < LENS_AF_MIN_EXTRAP_DM) ? LENS_AF_MIN_EXTRAP_DM : dist_dm;

    if (cal.n_dist == 3U) {
        float u0 = 1.0f / (float)cal.dist_dm[2];
        float u1 = 1.0f / (float)cal.dist_dm[1];
        float u2 = 1.0f / (float)cal.dist_dm[0];
        float y0 = (float)cal.focus_table[zi][2];
        float y1 = (float)cal.focus_table[zi][1];
        float y2 = (float)cal.focus_table[zi][0];
        float dy01 = y1 - y0;
        float dy12 = y2 - y1;
        if (dy01 * dy12 > 0.0f && (u1 - u0) > 1e-9f && (u2 - u1) > 1e-9f) {
            float s01 = dy01 / (u1 - u0);
            float s12 = dy12 / (u2 - u1);
            float b_coef = (s01 / s12 - 1.0f) / (u2 - u0);
            float u_max = 1.0f / (float)LENS_AF_MIN_EXTRAP_DM;
            if (1.0f + b_coef * (u_max - u0) > 0.25f) {
                float ud = 1.0f / (float)d;
                float a_coef = s01 * (1.0f + b_coef * (u1 - u0));
                return y0 + (a_coef * (ud - u0)) / (1.0f + b_coef * (ud - u0));
            }
        }
    }

    if (d <= cal.dist_dm[0]) {
        float inv0 = 1.0f / (float)cal.dist_dm[0];
        float inv1 = 1.0f / (float)cal.dist_dm[1];
        float invd = 1.0f / (float)d;
        float span = inv0 - inv1;
        float t = (span > 1e-9f) ? ((inv0 - invd) / span) : 0.0f;
        float f0 = (float)cal.focus_table[zi][0];
        float f1 = (float)cal.focus_table[zi][1];
        return f0 + t * (f1 - f0);
    }
    for (j = 0; j + 1U < cal.n_dist; ++j) {
        if (d <= cal.dist_dm[j + 1U]) {
            float inv0 = 1.0f / (float)cal.dist_dm[j];
            float inv1 = 1.0f / (float)cal.dist_dm[j + 1U];
            float invd = 1.0f / (float)d;
            float span = inv0 - inv1;
            float t = (span > 1e-9f) ? ((inv0 - invd) / span) : 0.0f;
            float f0 = (float)cal.focus_table[zi][j];
            float f1 = (float)cal.focus_table[zi][j + 1U];
            return f0 + t * (f1 - f0);
        }
    }
    return (float)cal.focus_table[zi][cal.n_dist - 1U];
}

/* 计算第 k 个变焦节点在非均匀网格上的平滑保单调切线斜率 df/dz（Steffen 四点三次 Hermite / PCHIP）：
 * 单调段精确拟合抛物线（零弓高误差），极值点(如拱顶)自动水平相切绝不过冲。 */
static float zoom_knot_slope(unsigned int k, uint16_t dist_dm)
{
    unsigned int n = cal.n_zoom;
    float h0, h1, s0, s1, a0, a1, d, lim;
    if (n < 2U) return 0.0f;
    if (n == 2U) {
        h0 = (float)((int32_t)cal.zoom_steps[1] - (int32_t)cal.zoom_steps[0]);
        return (h0 > 0.0f) ? ((interp_dist_row(1U, dist_dm) - interp_dist_row(0U, dist_dm)) / h0) : 0.0f;
    }
    if (k == 0U) {
        float y0 = interp_dist_row(0U, dist_dm);
        float y1 = interp_dist_row(1U, dist_dm);
        float y2 = interp_dist_row(2U, dist_dm);
        h0 = (float)((int32_t)cal.zoom_steps[1] - (int32_t)cal.zoom_steps[0]);
        h1 = (float)((int32_t)cal.zoom_steps[2] - (int32_t)cal.zoom_steps[1]);
        s0 = (y1 - y0) / h0;
        s1 = (y2 - y1) / h1;
        d = ((2.0f * h0 + h1) * s0 - h0 * s1) / (h0 + h1);
        if (d * s0 <= 0.0f) return 0.0f;
        lim = 3.0f * (s0 < 0.0f ? -s0 : s0);
        if (d > lim) d = lim;
        if (d < -lim) d = -lim;
        return d;
    }
    if (k >= n - 1U) {
        float y0 = interp_dist_row(n - 3U, dist_dm);
        float y1 = interp_dist_row(n - 2U, dist_dm);
        float y2 = interp_dist_row(n - 1U, dist_dm);
        h0 = (float)((int32_t)cal.zoom_steps[n - 2U] - (int32_t)cal.zoom_steps[n - 3U]);
        h1 = (float)((int32_t)cal.zoom_steps[n - 1U] - (int32_t)cal.zoom_steps[n - 2U]);
        s0 = (y1 - y0) / h0;
        s1 = (y2 - y1) / h1;
        d = ((2.0f * h1 + h0) * s1 - h1 * s0) / (h0 + h1);
        if (d * s1 <= 0.0f) return 0.0f;
        lim = 3.0f * (s1 < 0.0f ? -s1 : s1);
        if (d > lim) d = lim;
        if (d < -lim) d = -lim;
        return d;
    }
    {
        float ym = interp_dist_row(k - 1U, dist_dm);
        float y0 = interp_dist_row(k, dist_dm);
        float yp = interp_dist_row(k + 1U, dist_dm);
        h0 = (float)((int32_t)cal.zoom_steps[k] - (int32_t)cal.zoom_steps[k - 1U]);
        h1 = (float)((int32_t)cal.zoom_steps[k + 1U] - (int32_t)cal.zoom_steps[k]);
        s0 = (y0 - ym) / h0;
        s1 = (yp - y0) / h1;
        if (s0 * s1 <= 0.0f) return 0.0f;
        d = (h1 * s0 + h0 * s1) / (h0 + h1);
        a0 = s0 < 0.0f ? -s0 : s0;
        a1 = s1 < 0.0f ? -s1 : s1;
        lim = 2.0f * (a0 < a1 ? a0 : a1);
        if (d > lim) d = lim;
        if (d < -lim) d = -lim;
        return d;
    }
}

int32_t lens_af_lookup(int32_t zoom_pos, uint16_t dist_dm)
{
    unsigned int i;
    float f;
    if (cal.n_zoom < 2U || cal.n_dist < 1U) return 0;
    if (!dist_dm) dist_dm = cal.dist_dm[cal.n_dist - 1U];
    if (zoom_pos <= (int32_t)cal.zoom_steps[0]) {
        f = interp_dist_row(0U, dist_dm);
    } else if (zoom_pos >= (int32_t)cal.zoom_steps[cal.n_zoom - 1U]) {
        f = interp_dist_row((unsigned int)(cal.n_zoom - 1U), dist_dm);
    } else {
        f = interp_dist_row((unsigned int)(cal.n_zoom - 1U), dist_dm);
        for (i = 0; i + 1U < cal.n_zoom; ++i) {
            if (zoom_pos <= (int32_t)cal.zoom_steps[i + 1U]) {
                int32_t z0 = (int32_t)cal.zoom_steps[i];
                int32_t z1 = (int32_t)cal.zoom_steps[i + 1U];
                float h = (float)(z1 - z0);
                float t = (h > 0.0f) ? ((float)(zoom_pos - z0) / h) : 0.0f;
                float t2 = t * t;
                float t3 = t2 * t;
                float y0 = interp_dist_row(i, dist_dm);
                float y1 = interp_dist_row(i + 1U, dist_dm);
                float d0 = zoom_knot_slope(i, dist_dm);
                float d1 = zoom_knot_slope(i + 1U, dist_dm);
                f = (2.0f * t3 - 3.0f * t2 + 1.0f) * y0
                  + (t3 - 2.0f * t2 + t) * h * d0
                  + (-2.0f * t3 + 3.0f * t2) * y1
                  + (t3 - t2) * h * d1;
                break;
            }
        }
    }
    if (f < 0.0f) return 0;
    if (f > (float)cal.max_steps[1]) return (int32_t)cal.max_steps[1];
    return (int32_t)(f + 0.5f);
}

static void start_homing(uint8_t lim_mask)
{
    unsigned int m;
    homed = 0U;
    homing = 1U;
    goto_active[0] = goto_active[1] = 0U;
    for (m = 0; m < 2U; ++m) {
        home_moved[m] = 0U;
        home_clear_rem[m] = 0U;
        home_stage[m] = (lim_mask & (1U << m)) ? HOME_BACKOFF_INIT : HOME_SEEK_COARSE;
    }
}

void lens_af_init(void)
{
    pos[0] = pos[1] = 0;
    play[0] = play[1] = 0;
    homed = 0U;
    homing = 0U;
    auto_home_tries = 0U;
    auto_home_faulted = 0U;
    auto_home_retry_after = 0U;
    home_stage[0] = home_stage[1] = HOME_IDLE;
    home_moved[0] = home_moved[1] = 0U;
    home_clear_rem[0] = home_clear_rem[1] = 0U;
    goto_active[0] = goto_active[1] = 0U;
    manual_focus_until = manual_zoom_until = 0U;
    af_last_at = az_last_at = 0U;
    az_last_seq = az_track_id = az_valid_at = az_size_ppm = 0U;
    az_filter_ready = az_had_target = az_was_gated = 0U;
    range_hist_cnt = range_hist_idx = range_far_confirm = 0U;
    range_last_seq = range_valid_at = range_decay_at = 0U;
    range_filtered_dm = 0U;
    last_target_focus = 0U;
    iris_active = 0U;
    iris_cur_target = 0U;
    zoom_inflight_motor = 0;
    load_defaults();
    boot_stage = cal.auto_home ? BOOT_HOMING : BOOT_DONE;
    af_enabled = cal.af_default_on && cal.calibrated;
}

void lens_af_on_steps(unsigned int motor, int32_t signed_steps)
{
    int32_t logical, next;
    if (motor >= 2U || homing) return;
    if (motor == 0U) zoom_inflight_motor = 0;
    /* 远离 home_dir 的方向使逻辑坐标 pos 增大；朝向 home_dir 的方向减小至 0(限位点)。 */
    logical = (cal.home_dir[motor] < 0) ? signed_steps : -signed_steps;
    next = pos[motor] + logical;
    if (next < 0) next = 0;
    if (next > (int32_t)cal.max_steps[motor]) next = (int32_t)cal.max_steps[motor];
    pos[motor] = next;
    play[motor] += logical;
    if (play[motor] < 0) play[motor] = 0;
    if (play[motor] > (int32_t)cal.backlash[motor]) play[motor] = (int32_t)cal.backlash[motor];
}

void lens_af_on_limit_hit(unsigned int motor)
{
    if (motor >= 2U || homing) return;
    if (motor == 0U) zoom_inflight_motor = 0;
    pos[motor] = 0;
    play[motor] = 0;
    if (goto_active[motor] && goto_target[motor] == 0) goto_active[motor] = 0U;
}

void lens_af_on_fault(void)
{
    homed = 0U;
    homing = 0U;
    boot_stage = BOOT_DONE;
    zoom_inflight_motor = 0;
    home_stage[0] = home_stage[1] = HOME_IDLE;
    goto_active[0] = goto_active[1] = 0U;
}

void lens_af_on_manual_zoom(uint32_t now)
{
    goto_active[0] = 0U;
    manual_zoom_until = now + LENS_AZ_MANUAL_HOLD_MS;
}

void lens_af_on_manual_focus(uint32_t now)
{
    goto_active[1] = 0U;
    manual_focus_until = now + LENS_AF_MANUAL_HOLD_MS;
}

void lens_af_set_iris(uint8_t enabled, uint16_t target)
{
    iris_active = enabled ? 1U : 0U;
    iris_cur_target = target;
}

static uint16_t zoom_mag_at(int32_t eff_z)
{
    uint32_t u_pm, shape_pm, mag_pm;
    /* Optical scale follows the calibrated zoom span when travel is shortened. */
    uint32_t span = cal.max_steps[0];
    if (cal.n_zoom && cal.zoom_steps[cal.n_zoom - 1U] > span) span = cal.zoom_steps[cal.n_zoom - 1U];
    if (!span || cal.zoom_max_mag_permille <= 1000U) return 1000U;
    if (eff_z < 0) eff_z = 0;
    if (eff_z > (int32_t)cal.max_steps[0]) eff_z = (int32_t)cal.max_steps[0];
    u_pm = (cal.az_tele_dir < 0)
        ? (uint32_t)((int32_t)span - eff_z) * 1000U / span
        : (uint32_t)eff_z * 1000U / span;
    if (u_pm > 1000U) u_pm = 1000U;
    shape_pm = (u_pm * (300U + (700U * u_pm) / 1000U)) / 1000U;
    mag_pm = 1000U + ((uint32_t)(cal.zoom_max_mag_permille - 1000U) * shape_pm) / 1000U;
    return (uint16_t)mag_pm;
}

static int32_t iris_focus_offset_at(int32_t eff_z)
{
    uint16_t zmag, zmax;
    int32_t num;
    if (!iris_active || !cal.iris_tele_offset) return 0;
    zmag = zoom_mag_at(eff_z);
    zmax = cal.zoom_max_mag_permille >= 1000U ? cal.zoom_max_mag_permille : 1000U;
    num = (int32_t)cal.iris_tele_offset * (int32_t)zmag;
    return (num >= 0) ? (num + (int32_t)(zmax / 2U)) / (int32_t)zmax
                      : (num - (int32_t)(zmax / 2U)) / (int32_t)zmax;
}

static int32_t iris_focus_offset(void)
{
    return homed ? iris_focus_offset_at(effective_pos(0U)) : 0;
}

void lens_af_on_stop(void)
{
    if (boot_stage != BOOT_DONE) return; /* 开机初始化期间不受外部停止指令干扰 */
    if (homing) {
        auto_home_retry_after = HAL_GetTick() + 400U;
    }
    homing = 0U;
    zoom_inflight_motor = 0;
    home_stage[0] = home_stage[1] = HOME_IDLE;
    goto_active[0] = goto_active[1] = 0U;
}

int lens_af_limit_blocks(unsigned int motor, int32_t signed_steps, uint8_t lim_mask)
{
    if (motor >= 2U || homing || !signed_steps) return 0;
    if (!(lim_mask & (1U << motor))) return 0;
    /* 限位已触发(0V)时，禁止继续向 home_dir 方向移动；允许反向退开。 */
    return (cal.home_dir[motor] < 0) ? (signed_steps < 0) : (signed_steps > 0);
}

int8_t lens_af_home_dir(unsigned int motor)
{
    return motor < 2U ? cal.home_dir[motor] : 1;
}

uint8_t lens_af_is_homed(void) { return homed; }
uint8_t lens_af_is_homing(void) { return homing; }
uint8_t lens_af_is_initializing(void) { return (uint8_t)(boot_stage != BOOT_DONE); }
uint8_t lens_af_init_failed(void)
{
    return (uint8_t)(auto_home_faulted || (cal.auto_home && boot_stage == BOOT_DONE && !homed));
}
uint8_t lens_af_is_enabled(void) { return af_enabled; }
uint8_t lens_af_wants_range(void) { return (uint8_t)(homed && boot_stage == BOOT_DONE && af_enabled && cal.n_dist >= 2U); }
int32_t lens_af_pos(unsigned int motor) { return motor < 2U ? pos[motor] : 0; }

uint16_t lens_af_zoom_mag_permille(void)
{
    if (!homed) return 1000U;
    return zoom_mag_at(effective_pos(0U));
}

static int32_t logical_to_motor(unsigned int motor, int32_t logical_delta)
{
    return cal.home_dir[motor] < 0 ? logical_delta : -logical_delta;
}

int32_t lens_af_clamp_move(unsigned int motor, int32_t signed_steps)
{
    int32_t logical, avail;
    if (motor >= 2U || !homed || homing || !signed_steps) return signed_steps;
    logical = (cal.home_dir[motor] < 0) ? signed_steps : -signed_steps;
    if (logical > 0) {
        avail = (int32_t)cal.max_steps[motor] - pos[motor];
        if (avail <= 0) return 0;
        if (logical > avail) logical = avail;
        return logical_to_motor(motor, logical);
    }
    return signed_steps;
}

void lens_af_set_zoom_inflight(int32_t signed_motor_steps)
{
    zoom_inflight_motor = signed_motor_steps;
}

static int32_t focus_delta_for_zoom(int32_t cur_z, int32_t cur_f, int32_t dz, uint16_t dist)
{
    int32_t nz = cur_z + dz;
    int32_t nf, df;
    if (nz < 0) nz = 0;
    if (nz > (int32_t)cal.max_steps[0]) nz = (int32_t)cal.max_steps[0];
    nf = lens_af_lookup(nz, dist) + iris_focus_offset_at(nz);
    if (nf < 0) nf = 0;
    if (nf > (int32_t)cal.max_steps[1]) nf = (int32_t)cal.max_steps[1];
    df = nf - cur_f;
    return (df < 0) ? -df : df;
}

int32_t lens_af_limit_zoom_step(int32_t signed_steps, uint8_t chunk_cap)
{
    int32_t logical, dir, mag, cur_z, cur_f, lo, hi, best;
    uint16_t dist;
    if (!homed || homing || boot_stage != BOOT_DONE || !af_enabled ||
        goto_active[0] || goto_active[1] || !signed_steps || !chunk_cap) {
        return signed_steps;
    }
    logical = (cal.home_dir[0] < 0) ? signed_steps : -signed_steps;
    dir = (logical > 0) ? 1 : -1;
    mag = (logical > 0) ? logical : -logical;
    if (mag > (int32_t)chunk_cap) mag = (int32_t)chunk_cap;

    cur_z = effective_pos(0U);
    if ((dir < 0 && cur_z <= 0) || (dir > 0 && cur_z >= (int32_t)cal.max_steps[0])) {
        return signed_steps;
    }
    cur_f = effective_pos(1U);
    dist = range_filtered_dm ? range_filtered_dm : cal.dist_dm[cal.n_dist - 1U];

    /* 平缓焦段(|dF| <= chunk_cap)一次查表直接满速放行；陡峭长焦段二分求解 M2 同帧可追平的最大步数。 */
    if (focus_delta_for_zoom(cur_z, cur_f, dir * mag, dist) <= (int32_t)chunk_cap) {
        return logical_to_motor(0U, dir * mag);
    }
    best = (mag < 2) ? mag : 2;
    lo = best;
    hi = mag - 1;
    while (lo <= hi) {
        int32_t mid = (lo + hi) / 2;
        if (focus_delta_for_zoom(cur_z, cur_f, dir * mid, dist) <= (int32_t)chunk_cap) {
            best = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return logical_to_motor(0U, dir * best);
}

static void abort_homing(unsigned int axis, const char *reason)
{
    homing = 0U;
    homed = 0U;
    boot_stage = BOOT_DONE;
    auto_home_faulted = 1U;
    home_stage[0] = home_stage[1] = HOME_IDLE;
    printf("ERR LENS HOME M%u %s\r\n", axis + 1U, reason);
}

void lens_af_poll(uint32_t now, uint8_t connected, uint8_t busy_mask, uint8_t lim_mask,
                  uint8_t inhibit, uint8_t az_gate, lens_move_fn_t move_fn)
{
    unsigned int m;
    if (!connected || !move_fn) return;

    /* 0. 开机自动初始化阶段1：不受外部抑制影响，上电就绪后立即执行两段式光耦回零。 */
    if (!homed && !homing && !auto_home_faulted && auto_home_tries < 3U &&
        cal.auto_home && (boot_stage != BOOT_DONE || !inhibit) && !(busy_mask & 3U) &&
        (int32_t)(now - auto_home_retry_after) >= 0) {
        ++auto_home_tries;
        start_homing(lim_mask);
        printf("LENS AUTOHOME STARTED lim=%u,%u try=%u\r\n",
               (unsigned int)(lim_mask & 1U), (unsigned int)((lim_mask >> 1) & 1U),
               (unsigned int)auto_home_tries);
    }

    /* 1. 推进两段式光耦限位回零（PA12=M1变焦, PA11=M2对焦, 0V触发）。 */
    if (homing) {
        for (m = 0; m < 2U; ++m) {
            uint8_t at_lim = (uint8_t)((lim_mask >> m) & 1U);
            int32_t toward = (int32_t)cal.home_dir[m];
            if (home_stage[m] == HOME_DONE || (busy_mask & (1U << m))) continue;

            if (home_stage[m] == HOME_BACKOFF_INIT || home_stage[m] == HOME_BACKOFF_FINE) {
                if (!at_lim) {
                    if (home_clear_rem[m] == 0U) {
                        home_clear_rem[m] = (uint8_t)LENS_HOME_CLEAR_STEPS;
                    }
                    if (home_clear_rem[m] > 0U) {
                        int32_t step = home_clear_rem[m] > LENS_HOME_BACKOFF_STEP
                                           ? LENS_HOME_BACKOFF_STEP : (int32_t)home_clear_rem[m];
                        if (move_fn(m, -toward * step)) {
                            home_clear_rem[m] = (uint8_t)(home_clear_rem[m] - step);
                            busy_mask |= (uint8_t)(1U << m);
                            if (home_clear_rem[m] == 0U) {
                                home_stage[m] = HOME_FINE;
                                home_moved[m] = 0U;
                            }
                        }
                    }
                } else {
                    uint32_t bo_budget = (home_stage[m] == HOME_BACKOFF_INIT)
                        ? LENS_HOME_INIT_BACKOFF_BUDGET : LENS_HOME_BACKOFF_BUDGET;
                    if (home_moved[m] >= bo_budget) {
                        abort_homing(m, "STUCK_LOW (check PA12/PA11 or HOMEDIR)");
                        return;
                    }
                    if (move_fn(m, -toward * LENS_HOME_BACKOFF_STEP)) {
                        home_moved[m] += (uint32_t)LENS_HOME_BACKOFF_STEP;
                        busy_mask |= (uint8_t)(1U << m);
                    }
                }
            } else if (home_stage[m] == HOME_SEEK_COARSE) {
                if (at_lim) {
                    home_stage[m] = HOME_BACKOFF_FINE;
                    home_moved[m] = 0U;
                    home_clear_rem[m] = 0U;
                } else {
                    uint32_t budget = (uint32_t)cal.max_steps[m] + LENS_HOME_EXTRA_BUDGET;
                    if (home_moved[m] >= budget) {
                        abort_homing(m, "TIMEOUT_HIGH (check wiring or flip HOMEDIR)");
                        return;
                    }
                    if (move_fn(m, toward * LENS_HOME_COARSE_STEP)) {
                        home_moved[m] += (uint32_t)LENS_HOME_COARSE_STEP;
                        busy_mask |= (uint8_t)(1U << m);
                    }
                }
            } else if (home_stage[m] == HOME_FINE) {
                if (at_lim) {
                    pos[m] = 0;
                    home_stage[m] = HOME_DONE;
                } else {
                    if (home_moved[m] >= LENS_HOME_BACKOFF_BUDGET) {
                        abort_homing(m, "FINE_TIMEOUT (check sensor)");
                        return;
                    }
                    if (move_fn(m, toward * LENS_HOME_FINE_STEP)) {
                        home_moved[m] += (uint32_t)LENS_HOME_FINE_STEP;
                        busy_mask |= (uint8_t)(1U << m);
                    }
                }
            }
        }
        if (home_stage[0] == HOME_DONE && home_stage[1] == HOME_DONE && !(busy_mask & 3U)) {
            pos[0] = pos[1] = 0;
            play[0] = play[1] = 0;
            homed = 1U;
            homing = 0U;
            home_stage[0] = home_stage[1] = HOME_IDLE;
            printf("LENS HOME DONE pos=0,0 lim=%u,%u\r\n",
                   (unsigned int)(lim_mask & 1U), (unsigned int)((lim_mask >> 1) & 1U));
            if (boot_stage == BOOT_HOMING) {
                int32_t wide_z = (cal.az_tele_dir < 0) ? (int32_t)cal.max_steps[0] : 0;
                uint16_t far_d = cal.dist_dm[cal.n_dist - 1U];
                int32_t wide_f = lens_af_lookup(wide_z, far_d) + iris_focus_offset_at(wide_z);
                if (wide_f < 0) wide_f = 0;
                if (wide_f > (int32_t)cal.max_steps[1]) wide_f = (int32_t)cal.max_steps[1];
                goto_target[0] = wide_z; goto_active[0] = 1U;
                goto_target[1] = wide_f; goto_active[1] = 1U;
                last_target_focus = (uint16_t)wide_f;
                boot_stage = BOOT_GOTO_WIDE;
                printf("LENS INIT PULLING TO WIDE z=%ld f=%ld\r\n", (long)wide_z, (long)wide_f);
            }
        }
        return;
    }

    /* 2. 推进 LENS GOTO 绝对定位（含换向回差自动补偿与限位防超程）。 */
    for (m = 0; m < 2U; ++m) {
        if (goto_active[m] && !(busy_mask & (1U << m))) {
            int32_t step;
            if (goto_target[m] == 0) {
                step = -pos[m];
            } else {
                int32_t err = goto_target[m] - effective_pos(m);
                if (err > 0) step = err + ((int32_t)cal.backlash[m] - play[m]);
                else if (err < 0) step = err - play[m];
                else step = 0;
                if (pos[m] + step < 0) step = -pos[m];
                if (pos[m] + step > (int32_t)cal.max_steps[m]) step = (int32_t)cal.max_steps[m] - pos[m];
            }
            if (!step) {
                goto_active[m] = 0U;
            } else {
                int32_t motor_step;
                if (step > LENS_MOVE_LIMIT) step = LENS_MOVE_LIMIT;
                if (step < -LENS_MOVE_LIMIT) step = -LENS_MOVE_LIMIT;
                motor_step = logical_to_motor(m, step);
                if (lens_af_limit_blocks(m, motor_step, lim_mask)) {
                    pos[m] = 0;
                    play[m] = 0;
                    goto_active[m] = 0U;
                } else if (move_fn(m, motor_step)) {
                    busy_mask |= (uint8_t)(1U << m);
                }
            }
        }
    }

    /* 开机阶段2：拉回最广角端完成前完全隔离后续测距/自动变焦/外部动作。 */
    if (boot_stage != BOOT_DONE) {
        if (boot_stage == BOOT_GOTO_WIDE && !goto_active[0] && !goto_active[1] && !(busy_mask & 3U)) {
            boot_stage = BOOT_DONE;
            printf("LENS INIT READY wide_pos=%ld,%ld\r\n", (long)pos[0], (long)pos[1]);
        } else {
            return;
        }
    }

    /* 3. 持续采集并滤波 SPD1200N2 激光测距：
     * - 近距防穿透：突然跳远需连续 5 帧确认才切换，拉近则立即响应；
     * - 对空打空防卡死：连续 1.5s 无有效回波后，按光焦度平滑回退至无穷远列。 */
    {
        sensors_range_sample_t range;
        if (sensors_range_get(&range) && range.distance_dm > 0U) {
            range_valid_at = now;
            range_decay_at = now;
            if (range.seq != range_last_seq) {
                uint16_t med;
                range_last_seq = range.seq;
                if (!range_hist_cnt) {
                    range_hist[0] = range_hist[1] = range_hist[2] = range.distance_dm;
                    range_hist_cnt = 3U;
                    range_hist_idx = 1U;
                    range_far_confirm = 0U;
                    range_filtered_dm = range.distance_dm;
                } else if ((uint32_t)range.distance_dm > (uint32_t)range_filtered_dm * 3U / 2U + 50U) {
                    if (++range_far_confirm >= LENS_AF_FAR_CONFIRM_SAMPLES) {
                        range_hist[0] = range_hist[1] = range_hist[2] = range.distance_dm;
                        range_hist_idx = 1U;
                        range_far_confirm = 0U;
                        range_filtered_dm = range.distance_dm;
                    }
                } else {
                    range_far_confirm = 0U;
                    range_hist[range_hist_idx] = range.distance_dm;
                    range_hist_idx = (uint8_t)((range_hist_idx + 1U) % 3U);
                    med = median3_u16(range_hist[0], range_hist[1], range_hist[2]);
                    if ((uint32_t)med + 30U < (uint32_t)range_filtered_dm) {
                        range_filtered_dm = (uint16_t)(((uint32_t)range_filtered_dm + med + 1U) / 2U);
                    } else {
                        range_filtered_dm = (uint16_t)(((uint32_t)range_filtered_dm * 3U + med + 2U) / 4U);
                    }
                }
            }
        } else if (!range.enabled) {
            /* 测距模块未开启/已断电时冻结当前距离，绝不误判为对空无回波而退回远焦导致失焦。 */
            range_far_confirm = 0U;
            range_valid_at = now;
            range_decay_at = now;
        } else {
            range_far_confirm = 0U;
            if (range_filtered_dm > 0U &&
                (uint32_t)(now - range_valid_at) >= LENS_AF_RANGE_HOLD_MS &&
                (uint32_t)(now - range_decay_at) >= LENS_AF_RANGE_DECAY_MS) {
                uint16_t far_dm = cal.dist_dm[cal.n_dist - 1U];
                uint32_t next_dm = (uint32_t)range_filtered_dm * 5U / 4U + 20U;
                range_decay_at = now;
                if (next_dm >= (uint32_t)far_dm) {
                    range_filtered_dm = 0U;
                    range_hist_cnt = 0U;
                } else {
                    range_filtered_dm = (uint16_t)next_dm;
                }
            }
        }
    }

    /* 4. 根据 Jetson $DTRK 目标框大小自动变焦(M1)：
     * - IIR 平滑框尺寸 + 20% 相对迟滞死区防抖；
     * - 仅当目标处于画面中心 ±18% 内才允许放大(防边缘放大脱锁)，缩小则随时放行；
     * - 按当前焦面曲线局部斜率自适应限速，保证 M2 焦点时刻紧跟 M1 零虚焦；
     * - 丢失已锁定目标满 1.5s 后平滑退回广角端重捕。 */
    {
        uint8_t az_allow = (uint8_t)(cal.az_mode == AZ_MODE_ON ||
                           (cal.az_mode == AZ_MODE_AUTO && (az_gate & LENS_AZ_GATE_TRACK)));
        const vision_track_state_t *v = vision_track_state();
        if (!az_allow) {
            az_had_target = 0U;
            az_filter_ready = 0U;
            az_was_gated = 0U;
        } else {
            if (!az_was_gated) {
                az_was_gated = 1U;
                az_valid_at = now;
            }
            if (v->valid) {
                uint32_t raw_ppm = (v->width >= v->height) ? v->width : v->height;
                if (raw_ppm > 0U && (!az_filter_ready || v->seq != az_last_seq)) {
                    if (!az_filter_ready || v->track_id != az_track_id ||
                        (uint32_t)(now - az_valid_at) > 500U) {
                        az_size_ppm = raw_ppm;
                        az_filter_ready = 1U;
                        az_track_id = v->track_id;
                    } else {
                        az_size_ppm = (uint32_t)(((uint64_t)az_size_ppm * 7U + raw_ppm + 4U) / 8U);
                    }
                    az_last_seq = v->seq;
                }
                if (raw_ppm > 0U) {
                    az_valid_at = now;
                    az_had_target = 1U;
                }
            }
            if (homed && !inhibit && !goto_active[0] && !(busy_mask & 1U) &&
                !(af_enabled && (busy_mask & 2U)) &&
                (int32_t)(now - manual_zoom_until) >= 0 &&
                (uint32_t)(now - az_last_at) >= LENS_AZ_MIN_INTERVAL_MS) {
                int32_t mag_step = 0; /* >0 放大长焦，<0 缩小广角 */
                if (v->valid && az_filter_ready) {
                    int32_t target_ppm = (int32_t)cal.az_target_permille * 1000L;
                    int32_t db_ppm = target_ppm / 5L;
                    if (db_ppm < 8000L) db_ppm = 8000L;
                    if ((int32_t)az_size_ppm < target_ppm - db_ppm) {
                        int32_t off_x = (int32_t)v->cx - 500000L;
                        int32_t off_y = (int32_t)v->cy - 500000L;
                        if (off_x < 0) off_x = -off_x;
                        if (off_y < 0) off_y = -off_y;
                        if (off_x <= LENS_AZ_CENTER_GATE_PPM && off_y <= LENS_AZ_CENTER_GATE_PPM) {
                            int32_t deficit = (target_ppm - db_ppm) - (int32_t)az_size_ppm;
                            mag_step = 6L + (int32_t)((int64_t)deficit * 26L / target_ppm);
                            if (mag_step > LENS_AZ_MAX_IN_STEP) mag_step = LENS_AZ_MAX_IN_STEP;
                        }
                    } else if ((int32_t)az_size_ppm > target_ppm + db_ppm) {
                        int32_t excess = (int32_t)az_size_ppm - (target_ppm + db_ppm);
                        mag_step = -(6L + (int32_t)((int64_t)excess * 30L / target_ppm));
                        if (mag_step < -LENS_AZ_MAX_OUT_STEP) mag_step = -LENS_AZ_MAX_OUT_STEP;
                    }
                } else if ((az_had_target || ((az_gate & LENS_AZ_GATE_SEARCH) && v->have_seq)) &&
                           (uint32_t)(now - az_valid_at) >= LENS_AZ_LOST_HOLD_MS) {
                    mag_step = -LENS_AZ_MAX_OUT_STEP; /* 丢失目标超时：平滑退向最广角端扩大搜索视场 */
                }

                if (mag_step != 0) {
                    int32_t eff_z = effective_pos(0U);
                    int32_t logical_step = (cal.az_tele_dir < 0) ? -mag_step : mag_step;
                    int32_t cmd, motor_step;
                    if ((logical_step < 0 && eff_z <= 0) ||
                        (logical_step > 0 && eff_z >= (int32_t)cal.max_steps[0])) {
                        cmd = 0;
                        if (mag_step < 0 && !v->valid) {
                            az_had_target = 0U;
                            az_filter_ready = 0U;
                        }
                    } else {
                        cmd = (logical_step > 0)
                            ? (logical_step + ((int32_t)cal.backlash[0] - play[0]))
                            : (logical_step - play[0]);
                        if (pos[0] + cmd < 0) cmd = -pos[0];
                        if (pos[0] + cmd > (int32_t)cal.max_steps[0]) cmd = (int32_t)cal.max_steps[0] - pos[0];
                    }
                    if (cmd) {
                        motor_step = logical_to_motor(0U, cmd);
                        motor_step = lens_af_limit_zoom_step(motor_step, (uint8_t)LENS_AF_MAX_STEP_PER_CMD);
                        if (motor_step && !lens_af_limit_blocks(0U, motor_step, lim_mask) && move_fn(0U, motor_step)) {
                            az_last_at = now;
                            busy_mask |= 1U;
                            zoom_inflight_motor = motor_step;
                        }
                    }
                }
            }
        }
    }

    /* 5. 变焦+测距二维查表自动对焦（含 M1 在途步数前馈同帧同步跟焦）： */
    if (!homed || !af_enabled || inhibit || goto_active[1] || (busy_mask & 2U)) return;
    if ((int32_t)(now - manual_focus_until) < 0) return;
    if (!zoom_inflight_motor && (uint32_t)(now - af_last_at) < LENS_AF_MIN_INTERVAL_MS) return;

    {
        int32_t z_lead = (cal.home_dir[0] < 0) ? zoom_inflight_motor : -zoom_inflight_motor;
        int32_t pred_z = effective_pos(0U) + z_lead;
        uint16_t dist = range_filtered_dm ? range_filtered_dm : cal.dist_dm[cal.n_dist - 1U];
        int32_t target, err, db;
        if (pred_z < 0) pred_z = 0;
        if (pred_z > (int32_t)cal.max_steps[0]) pred_z = (int32_t)cal.max_steps[0];
        target = lens_af_lookup(pred_z, dist) + iris_focus_offset_at(pred_z);
        if (target < 0) target = 0;
        if (target > (int32_t)cal.max_steps[1]) target = (int32_t)cal.max_steps[1];
        err = target - effective_pos(1U);
        last_target_focus = (uint16_t)target;
        /* 变焦进行中死区收紧至 1 步实现同帧零滞后齐焦；变焦静止时恢复 af_deadband (6步) 防抖。 */
        db = (z_lead != 0) ? 1L : (int32_t)cal.af_deadband;
        if (err >= db || err <= -db) {
            int32_t cmd = (err > 0) ? (err + ((int32_t)cal.backlash[1] - play[1])) : (err - play[1]);
            int32_t motor_step;
            if (pos[1] + cmd < 0) cmd = -pos[1];
            if (pos[1] + cmd > (int32_t)cal.max_steps[1]) cmd = (int32_t)cal.max_steps[1] - pos[1];
            if (cmd > LENS_AF_MAX_STEP_PER_CMD) cmd = LENS_AF_MAX_STEP_PER_CMD;
            if (cmd < -LENS_AF_MAX_STEP_PER_CMD) cmd = -LENS_AF_MAX_STEP_PER_CMD;
            motor_step = logical_to_motor(1U, cmd);
            if (cmd && !lens_af_limit_blocks(1U, motor_step, lim_mask) && move_fn(1U, motor_step)) {
                af_last_at = now;
            }
        }
    }
}

static int parse_long(const char *s, long low, long high, long *out)
{
    char *end;
    long v;
    if (!s || !*s) return 0;
    errno = 0;
    v = strtol(s, &end, 10);
    if (errno || *end || v < low || v > high) return 0;
    *out = v;
    return 1;
}

static int parse_u16_csv(const char *csv, uint16_t *arr, unsigned int max_n,
                         uint16_t low, uint16_t high, unsigned int *count_out)
{
    char buf[120], *tok;
    unsigned int n = 0;
    long v;
    if (!csv || strlen(csv) >= sizeof(buf)) return 0;
    strcpy(buf, csv);
    tok = strtok(buf, ",");
    while (tok) {
        if (n >= max_n || !parse_long(tok, (long)low, (long)high, &v)) return 0;
        if (n && (uint16_t)v <= arr[n - 1U]) return 0;
        arr[n++] = (uint16_t)v;
        tok = strtok(NULL, ",");
    }
    *count_out = n;
    return n > 0U;
}

static void print_table(void)
{
    unsigned int i, j;
    printf("LENS TABLE zoom_pts=%u dist_pts=%u calibrated=%u builtin=1\r\n",
           cal.n_zoom, cal.n_dist, cal.calibrated);
    printf("  zoom\\dist_dm:");
    for (j = 0; j < cal.n_dist; ++j) printf(" %u", cal.dist_dm[j]);
    printf("\r\n");
    for (i = 0; i < cal.n_zoom; ++i) {
        printf("  z[%u]=%4u:", i, cal.zoom_steps[i]);
        for (j = 0; j < cal.n_dist; ++j) printf(" %4u", cal.focus_table[i][j]);
        printf("\r\n");
    }
}

static void print_cexport(void)
{
    unsigned int i, j;
    printf("/* Copy into load_defaults() in lens_autofocus.c (set cal.iris_tele_offset = %d;) */\r\n",
           (int)cal.iris_tele_offset);
    printf("static const uint16_t builtin_dist_dm[%u] = {", cal.n_dist);
    for (j = 0; j < cal.n_dist; ++j) printf("%s%uU", j ? ", " : "", cal.dist_dm[j]);
    printf("};\r\nstatic const uint16_t builtin_focus[%u][%u] = {\r\n", cal.n_zoom, cal.n_dist);
    for (i = 0; i < cal.n_zoom; ++i) {
        printf("    {");
        for (j = 0; j < cal.n_dist; ++j) printf("%s%4uU", j ? ", " : "", cal.focus_table[i][j]);
        printf("}%s /* z[%2u] = %4u */\r\n", (i + 1U < cal.n_zoom) ? "," : " ", i, cal.zoom_steps[i]);
    }
    printf("};\r\n");
}

int lens_af_console(const char *line, int allow_config, uint8_t connected, uint8_t busy_mask,
                    uint8_t lim_mask, lens_move_fn_t move_fn)
{
    char copy[128], *p[6], *s;
    unsigned int n = 0;
    long a, b, c;

    if (strcmp(line, "LENS") && strncmp(line, "LENS ", 5)) return 0;
    if (!strcmp(line, "LENS") || !strcmp(line, "LENS STATUS")) {
        uint16_t zmag = lens_af_zoom_mag_permille();
        const char *az_str = cal.az_mode == AZ_MODE_ON ? "ON" : cal.az_mode == AZ_MODE_AUTO ? "AUTO" : "OFF";
        printf("LENS homed=%u homing=%u init=%u lim(PA12,PA11)=%u,%u pos=%ld,%ld limit=%u,%u homedir=%d,%d bl=%u,%u\r\n",
               homed, homing, (unsigned int)(boot_stage != BOOT_DONE),
               (unsigned int)(lim_mask & 1U), (unsigned int)((lim_mask >> 1) & 1U),
               (long)pos[0], (long)pos[1], cal.max_steps[0], cal.max_steps[1],
               (int)cal.home_dir[0], (int)cal.home_dir[1],
               (unsigned int)cal.backlash[0], (unsigned int)cal.backlash[1]);
        printf("LENS AF=%u default=%u autohome=%u deadband=%u range_dm=%u target_focus=%u cal=%u builtin=1\r\n",
               af_enabled, cal.af_default_on, cal.auto_home, cal.af_deadband,
               range_filtered_dm, last_target_focus, cal.calibrated);
        printf("LENS AZ=%s target_pm=%u cur_pm=%lu azdir=%d zoom_mag=%u.%02ux(max=%u.%02ux) iris=%u/%u(off=%ld)\r\n",
               az_str, cal.az_target_permille, (unsigned long)((az_size_ppm + 500U) / 1000U),
               (int)cal.az_tele_dir, zmag / 1000U, (zmag % 1000U) / 10U,
               cal.zoom_max_mag_permille / 1000U, (cal.zoom_max_mag_permille % 1000U) / 10U,
               iris_active, iris_cur_target, (long)iris_focus_offset());
        return 1;
    }
    if (!strcmp(line, "LENS TABLE")) {
        print_table();
        return 1;
    }
    if (!strcmp(line, "LENS CEXPORT")) {
        print_cexport();
        return 1;
    }
    if (!allow_config) {
        printf("BUSY REMOTE\r\n");
        return 1;
    }
    if (strlen(line) >= sizeof(copy)) goto help;
    strcpy(copy, line);
    s = strtok(copy, " \t");
    while (s && n < 6U) { p[n++] = s; s = strtok(NULL, " \t"); }
    if (s || n < 2U) goto help;

    if (n == 2U && !strcmp(p[1], "HOME")) {
        if (!connected || busy_mask || homing) { printf("ERR LENS BUSY/OFFLINE\r\n"); return 1; }
        auto_home_tries = 3U;
        auto_home_faulted = 0U;
        start_homing(lim_mask);
        printf("LENS OPTICAL HOMING STARTED lim=%u,%u dir=%d,%d\r\n",
               (unsigned int)(lim_mask & 1U), (unsigned int)((lim_mask >> 1) & 1U),
               (int)cal.home_dir[0], (int)cal.home_dir[1]);
        return 1;
    }
    if (n == 2U && !strcmp(p[1], "ZERO")) {
        if (busy_mask || homing) { printf("ERR LENS BUSY\r\n"); return 1; }
        pos[0] = pos[1] = 0;
        play[0] = play[1] = 0;
        homed = 1U;
        boot_stage = BOOT_DONE;
        goto_active[0] = goto_active[1] = 0U;
        printf("OK LENS ZERO pos=0,0\r\n");
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "GOTO") &&
        parse_long(p[2], 0, cal.max_steps[0], &a) &&
        parse_long(p[3], 0, cal.max_steps[1], &b)) {
        if (!connected || !homed || homing || !move_fn) {
            printf("ERR LENS NOT HOMED/OFFLINE\r\n"); return 1;
        }
        goto_target[0] = (int32_t)a; goto_active[0] = 1U;
        goto_target[1] = (int32_t)b; goto_active[1] = 1U;
        printf("OK LENS GOTO %ld,%ld\r\n", a, b);
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "LIMIT") &&
        parse_long(p[2], LENS_MIN_STROKE, LENS_ZOOM_MAX_STEPS, &a) &&
        parse_long(p[3], LENS_MIN_STROKE, LENS_MAX_STROKE, &b)) {
        cal.max_steps[0] = (uint16_t)a;
        cal.max_steps[1] = (uint16_t)b;
        if (pos[0] > a) pos[0] = (int32_t)a;
        if (pos[1] > b) pos[1] = (int32_t)b;
        printf("OK LENS LIMIT %u,%u (unsaved)\r\n", cal.max_steps[0], cal.max_steps[1]);
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "HOMEDIR") &&
        parse_long(p[2], -1, 1, &a) && parse_long(p[3], -1, 1, &b) && a != 0 && b != 0) {
        cal.home_dir[0] = (int8_t)a;
        cal.home_dir[1] = (int8_t)b;
        homed = 0U;
        printf("OK LENS HOMEDIR %d,%d (re-home required)\r\n", (int)cal.home_dir[0], (int)cal.home_dir[1]);
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "BACKLASH") &&
        parse_long(p[2], 0, LENS_MAX_BACKLASH, &a) &&
        parse_long(p[3], 0, LENS_MAX_BACKLASH, &b)) {
        cal.backlash[0] = (uint8_t)a;
        cal.backlash[1] = (uint8_t)b;
        if (play[0] > a) play[0] = (int32_t)a;
        if (play[1] > b) play[1] = (int32_t)b;
        printf("OK LENS BACKLASH %u,%u (unsaved)\r\n", cal.backlash[0], cal.backlash[1]);
        return 1;
    }
    if (n == 3U && !strcmp(p[1], "AUTOHOME")) {
        if (!strcmp(p[2], "ON")) { cal.auto_home = 1U; printf("OK LENS AUTOHOME ON (unsaved)\r\n"); return 1; }
        if (!strcmp(p[2], "OFF")) { cal.auto_home = 0U; printf("OK LENS AUTOHOME OFF (unsaved)\r\n"); return 1; }
    }
    if (n == 3U && !strcmp(p[1], "AF")) {
        if (!strcmp(p[2], "ON")) {
            af_enabled = 1U;
            cal.af_default_on = 1U;
            printf("OK LENS AF ON%s\r\n", homed ? "" : " (waiting HOME/ZERO)");
            return 1;
        }
        if (!strcmp(p[2], "OFF")) {
            af_enabled = 0U;
            cal.af_default_on = 0U;
            printf("OK LENS AF OFF\r\n");
            return 1;
        }
    }
    if (n == 3U && !strcmp(p[1], "AFDB") && parse_long(p[2], 1, 100, &a)) {
        cal.af_deadband = (uint8_t)a;
        printf("OK LENS AFDB %u\r\n", cal.af_deadband);
        return 1;
    }
    if (n == 3U && !strcmp(p[1], "AZ")) {
        if (!strcmp(p[2], "OFF")) { cal.az_mode = AZ_MODE_OFF; printf("OK LENS AZ OFF\r\n"); return 1; }
        if (!strcmp(p[2], "AUTO")) { cal.az_mode = AZ_MODE_AUTO; printf("OK LENS AZ AUTO\r\n"); return 1; }
        if (!strcmp(p[2], "ON")) { cal.az_mode = AZ_MODE_ON; printf("OK LENS AZ ON\r\n"); return 1; }
    }
    if (n == 3U && !strcmp(p[1], "AZSIZE") && parse_long(p[2], 30, 500, &a)) {
        cal.az_target_permille = (uint16_t)a;
        printf("OK LENS AZSIZE %u\r\n", cal.az_target_permille);
        return 1;
    }
    if (n == 3U && !strcmp(p[1], "AZDIR") && parse_long(p[2], -1, 1, &a) && a != 0) {
        cal.az_tele_dir = (int8_t)a;
        printf("OK LENS AZDIR %d\r\n", (int)cal.az_tele_dir);
        return 1;
    }
    if (n == 3U && !strcmp(p[1], "ZOOMMAG") && parse_long(p[2], 1000, 20000, &a)) {
        cal.zoom_max_mag_permille = (uint16_t)a;
        printf("OK LENS ZOOMMAG %u\r\n", cal.zoom_max_mag_permille);
        return 1;
    }
    if (n == 3U && !strcmp(p[1], "IRISOFF") && parse_long(p[2], -400, 400, &a)) {
        cal.iris_tele_offset = (int16_t)a;
        printf("OK LENS IRISOFF %d\r\n", (int)cal.iris_tele_offset);
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "GRID")) {
        uint16_t z_tmp[LENS_AF_MAX_ZOOM_PTS] = {0}, d_tmp[LENS_AF_MAX_DIST_PTS] = {0};
        unsigned int nz = 0, nd = 0;
        if (parse_u16_csv(p[2], z_tmp, LENS_AF_MAX_ZOOM_PTS, 0U, cal.max_steps[0], &nz) &&
            nz >= 2U &&
            parse_u16_csv(p[3], d_tmp, LENS_AF_MAX_DIST_PTS, 1U, 65000U, &nd) &&
            nd >= 1U) {
            cal.n_zoom = (uint8_t)nz;
            cal.n_dist = (uint8_t)nd;
            memcpy(cal.zoom_steps, z_tmp, sizeof(z_tmp));
            memcpy(cal.dist_dm, d_tmp, sizeof(d_tmp));
            memset(cal.focus_table, 0, sizeof(cal.focus_table));
            cal.iris_tele_offset = 0; /* 新标定表直接在当前开启光圈(IRIS 600)下采样，无需附加光圈偏置 */
            cal.calibrated = 0U;
            printf("OK LENS GRID zoom=%u dist=%u (table cleared)\r\n", nz, nd);
            return 1;
        }
        printf("ERR LENS GRID (need >=2 strict asc zoom, >=1 strict asc dist_dm)\r\n");
        return 1;
    }
    if (n == 5U && !strcmp(p[1], "SET") &&
        parse_long(p[2], 0, (long)cal.n_zoom - 1L, &a) &&
        parse_long(p[3], 0, (long)cal.n_dist - 1L, &b) &&
        parse_long(p[4], 0, cal.max_steps[1], &c)) {
        cal.focus_table[a][b] = (uint16_t)c;
        cal.calibrated = 1U;
        printf("OK LENS SET [%ld][%ld]=%ld (z=%u,d=%udm)\r\n",
               a, b, c, cal.zoom_steps[a], cal.dist_dm[b]);
        return 1;
    }
    if (n == 4U && !strcmp(p[1], "MARK") &&
        parse_long(p[2], 0, (long)cal.n_zoom - 1L, &a) &&
        parse_long(p[3], 0, (long)cal.n_dist - 1L, &b)) {
        if (!homed) { printf("ERR LENS NOT HOMED\r\n"); return 1; }
        cal.focus_table[a][b] = (uint16_t)pos[1];
        cal.calibrated = 1U;
        printf("OK LENS MARK [%ld][%ld]=%ld (z=%u,d=%udm)\r\n",
               a, b, (long)pos[1], cal.zoom_steps[a], cal.dist_dm[b]);
        return 1;
    }
    if (n == 2U && !strcmp(p[1], "SAVE")) {
        if (busy_mask || homing) { printf("ERR LENS BUSY\r\n"); return 1; }
        print_cexport();
        printf("OK LENS BUILTIN (RAM active; C array printed above)\r\n");
        return 1;
    }
    if (n == 2U && (!strcmp(p[1], "LOAD") || !strcmp(p[1], "DEFAULT"))) {
        if (busy_mask || homing) { printf("ERR LENS BUSY\r\n"); return 1; }
        load_defaults();
        af_enabled = cal.af_default_on && cal.calibrated;
        printf("OK LENS LOADED BUILTIN DEFAULTS\r\n");
        return 1;
    }

help:
    printf("LENS STATUS | TABLE | CEXPORT | HOME | ZERO | GOTO <z> <f> | AF ON|OFF | AZ ON|OFF|AUTO\r\n"
           "LENS AZSIZE <30..500> | AZDIR <-1|1> | ZOOMMAG <1000..20000> | AUTOHOME ON|OFF | AFDB <1..100>\r\n"
           "LENS LIMIT <zmax> <fmax> | HOMEDIR <-1|1> <-1|1> | BACKLASH <z> <f> | GRID <z0,z1..> <d0,d1..>\r\n"
           "LENS SET <zi> <di> <focus> | MARK <zi> <di> | SAVE | LOAD | DEFAULT\r\n");
    return 1;
}
