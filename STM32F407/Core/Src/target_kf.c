/* 惯性系 3 状态 Singer 自适应卡尔曼预测器实现 */
#include "target_kf.h"
#include <math.h>
#include <string.h>

void target_kf_default_cfg(target_kf_cfg_t *cfg)
{
    if (!cfg) return;
    cfg->alpha       = 2.0f;    /* 约 0.5s 机动时间常数，匀速时加速度自动衰减归零 */
    cfg->q_base      = 40.0f;   /* 匀速基准过程噪声 */
    cfg->r_meas      = 0.0025f; /* 默认 0.05 deg 标准差观测噪声 */
    cfg->nis_thresh  = 4.0f;    /* 95% 置信度机动门限 */
    cfg->q_max_scale = 40.0f;   /* 突然反向时最高放大 40 倍带宽 */
    cfg->ka_sec      = 0.03f;   /* 30ms 加速度前馈超前量 */
}

void target_kf_reset(target_kf_t *kf)
{
    if (!kf) return;
    memset(kf, 0, sizeof(*kf));
}

static void init_state(target_kf_t *kf, float z)
{
    memset(kf->P, 0, sizeof(kf->P));
    kf->x[0] = z;
    kf->x[1] = 0.0f;
    kf->x[2] = 0.0f;
    kf->P[0][0] = 1.0f;
    kf->P[1][1] = 100.0f;
    kf->P[2][2] = 400.0f;
    kf->nis = 0.0f;
    kf->q_scale = 1.0f;
    kf->initialized = 1U;
}

void target_kf_update(target_kf_t *kf, const target_kf_cfg_t *cfg,
                      float err_deg, float gyro_avg_dps, float dt_s)
{
    if (!kf || !cfg) return;

    /* 长时间跟踪时平移局部惯性系零点，防止 float 大数精度丢失 */
    if (kf->initialized && fabsf(kf->cam_angle) > 1000.0f) {
        kf->x[0] -= kf->cam_angle;
        kf->cam_angle = 0.0f;
    }

    /* 若未初始化或帧间隔异常，直接以当前观测重启 */
    if (!kf->initialized || dt_s < 0.004f || dt_s > 0.20f) {
        kf->cam_angle = 0.0f;
        init_state(kf, err_deg);
        return;
    }

    /* 1. 更新局部相机惯性角并合成惯性系目标观测角 z */
    kf->cam_angle += gyro_avg_dps * dt_s;
    float z = kf->cam_angle + err_deg;

    /* 2. 构造 Singer 状态转移矩阵 F (3x3 上三角) */
    float a = cfg->alpha > 0.1f ? cfg->alpha : 0.1f;
    float at = a * dt_s;
    float decay = expf(-at);
    float f01 = dt_s;
    float f02 = (at - 1.0f + decay) / (a * a);
    float f12 = (1.0f - decay) / a;
    float f22 = decay;

    /* 3. 状态先验预测 x_pred = F * x */
    float x0 = kf->x[0] + f01 * kf->x[1] + f02 * kf->x[2];
    float x1 = kf->x[1] + f12 * kf->x[2];
    float x2 = f22 * kf->x[2];

    /* 4. 协方差转移项 FP = F * P, FPFt = F * P * F^T */
    float (*P)[3] = kf->P;
    float fp00 = P[0][0] + f01 * P[1][0] + f02 * P[2][0];
    float fp01 = P[0][1] + f01 * P[1][1] + f02 * P[2][1];
    float fp02 = P[0][2] + f01 * P[1][2] + f02 * P[2][2];

    float fp11 = P[1][1] + f12 * P[2][1];
    float fp12 = P[1][2] + f12 * P[2][2];

    float fp22 = f22 * P[2][2];

    float p00 = fp00 + f01 * fp01 + f02 * fp02;
    float p01 = fp01 + f12 * fp02;
    float p02 = f22 * fp02;
    float p11 = fp11 + f12 * fp12;
    float p12 = f22 * fp12;
    float p22 = f22 * fp22;

    /* 5. 计算新息与 NIS，自适应调整过程噪声倍率 q_scale */
    float dt2 = dt_s * dt_s;
    float dt3 = dt2 * dt_s;
    float dt4 = dt3 * dt_s;
    float dt5 = dt4 * dt_s;
    float q00_unit = dt5 / 20.0f;

    float innov = z - x0;
    float S_nom = p00 + cfg->q_base * q00_unit + cfg->r_meas;
    if (S_nom < 1e-6f) S_nom = 1e-6f;
    kf->nis = (innov * innov) / S_nom;

    float scale = 1.0f;
    if (kf->nis > cfg->nis_thresh) {
        scale = 1.0f + 2.5f * (kf->nis - cfg->nis_thresh);
        if (scale > cfg->q_max_scale) scale = cfg->q_max_scale;
    }
    kf->q_scale = scale;

    /* 6. 叠加连续白噪声加加速度离散化 Q 矩阵（对称） */
    float q = cfg->q_base * scale;
    p00 += q * (dt5 / 20.0f);
    p01 += q * (dt4 / 8.0f);
    p02 += q * (dt3 / 6.0f);
    p11 += q * (dt3 / 3.0f);
    p12 += q * (dt2 / 2.0f);
    p22 += q * dt_s;

    /* 7. 卡尔曼增益 K = P * H^T / S (H = [1, 0, 0]) */
    float S = p00 + cfg->r_meas;
    if (S < 1e-6f || !isfinite(S)) {
        init_state(kf, z);
        return;
    }
    float invS = 1.0f / S;
    float k0 = p00 * invS;
    float k1 = p01 * invS;
    float k2 = p02 * invS;

    /* 8. 后验状态更新 */
    kf->x[0] = x0 + k0 * innov;
    kf->x[1] = x1 + k1 * innov;
    kf->x[2] = x2 + k2 * innov;

    /* 9. 后验协方差更新（对称化保护，防止数值漂移导致非正定） */
    float np00 = (1.0f - k0) * p00;
    float np01 = (1.0f - k0) * p01;
    float np02 = (1.0f - k0) * p02;
    float np11 = p11 - k1 * p01;
    float np12 = p12 - k1 * p02;
    float np22 = p22 - k2 * p02;

    if (np00 < 1e-7f) np00 = 1e-7f;
    if (np11 < 1e-7f) np11 = 1e-7f;
    if (np22 < 1e-7f) np22 = 1e-7f;

    P[0][0] = np00; P[0][1] = np01; P[0][2] = np02;
    P[1][0] = np01; P[1][1] = np11; P[1][2] = np12;
    P[2][0] = np02; P[2][1] = np12; P[2][2] = np22;
}

void target_kf_predict(const target_kf_t *kf, const target_kf_cfg_t *cfg,
                       float delay_s, float gyro_delay_avg_dps,
                       float *out_err_deg, float *out_vff_dps)
{
    if (!kf || !cfg || !kf->initialized) {
        if (out_err_deg) *out_err_deg = 0.0f;
        if (out_vff_dps) *out_vff_dps = 0.0f;
        return;
    }

    /* 限制最大外推时长 120ms，防止掉帧时二次项发散 */
    if (delay_s < 0.0f) delay_s = 0.0f;
    if (delay_s > 0.12f) delay_s = 0.12f;

    /* Singer 衰减外推（与更新模型严格一致） */
    float a = cfg->alpha > 0.1f ? cfg->alpha : 0.1f;
    float at = a * delay_s;
    float decay = expf(-at);
    float f02 = (at - 1.0f + decay) / (a * a);
    float f12 = (1.0f - decay) / a;

    float pred_angle = kf->x[0] + kf->x[1] * delay_s + kf->x[2] * f02;
    float pred_vel   = kf->x[1] + kf->x[2] * f12;
    float pred_acc   = kf->x[2] * decay;

    /* 当前时刻相机惯性角 = 上次曝光时相机角 + 延迟期间相机转角 */
    float cam_now = kf->cam_angle + gyro_delay_avg_dps * delay_s;

    if (out_err_deg) *out_err_deg = pred_angle - cam_now;
    if (out_vff_dps) *out_vff_dps = pred_vel + cfg->ka_sec * pred_acc;
}

