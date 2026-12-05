/* 惯性系 3 状态 Singer 自适应卡尔曼预测器（兼顾高机动与匀速通用视觉跟踪）
 * 仅在 LensTask 中调用；依赖 STM32F407 硬件 FPU 单精度运算。 */
#ifndef TARGET_KF_H
#define TARGET_KF_H

#include <stdint.h>

typedef struct {
    float alpha;          /* Singer 加速度衰减系数 (1/s)，典型值 1.5 ~ 3.0 */
    float q_base;         /* 匀速/平稳基准过程噪声，典型值 20.0 ~ 80.0 (deg^2/s^6) */
    float r_meas;         /* 视觉角度观测噪声方差 (deg^2)，如 0.05 deg 抖动对应 0.0025 */
    float nis_thresh;     /* 机动判定新息阈值 (NIS)，典型值 4.0 */
    float q_max_scale;    /* 强机动时 Q 最大放大倍数，典型值 40.0 */
    float ka_sec;         /* 加速度前馈时间常数 (s)，补偿电机/减速器滞后，典型 0.02 ~ 0.05 */
} target_kf_cfg_t;

typedef struct {
    float x[3];           /* [0]: 目标惯性角(deg), [1]: 角速度(deg/s), [2]: 角加速度(deg/s^2) */
    float P[3][3];        /* 3x3 状态协方差矩阵 */
    float cam_angle;      /* 局部相机惯性积分角(deg)，与 x[0] 共用零点 */
    float nis;            /* 最近一帧归一化新息平方，> nis_thresh 判定目标正在机动 */
    float q_scale;        /* 最近一帧自适应过程噪声倍率 */
    uint8_t initialized;  /* 滤波器是否已初始化 */
} target_kf_t;

/* 填充通用默认参数（兼顾匀速平稳与突然变向机动）。 */
void target_kf_default_cfg(target_kf_cfg_t *cfg);

/* 复位滤波器状态（切换目标、超时或切手动时调用）。 */
void target_kf_reset(target_kf_t *kf);

/* 收到新 $DTRK 视觉帧时更新一次：
 * err_deg       : 当前帧目标相对画面中心的角度误差 (deg)，与电机正方向一致
 * gyro_avg_dps  : 两帧曝光间隔内相机平均角速度 (deg/s)
 * dt_s          : 两帧曝光时间间隔 (s) */
void target_kf_update(target_kf_t *kf, const target_kf_cfg_t *cfg,
                      float err_deg, float gyro_avg_dps, float dt_s);

/* 在 1ms 控制周期调用，前向预测扣除延迟后的零滞后误差与双前馈速度：
 * delay_s            : now - last_captured_at (s)
 * gyro_delay_avg_dps : [last_captured_at, now] 期间相机平均角速度 (deg/s)
 * out_err_deg        : 输出预测后的实时中心误差 (deg)
 * out_vff_dps        : 输出速度+加速度双前馈 (deg/s) */
void target_kf_predict(const target_kf_t *kf, const target_kf_cfg_t *cfg,
                       float delay_s, float gyro_delay_avg_dps,
                       float *out_err_deg, float *out_vff_dps);

#endif /* TARGET_KF_H */
