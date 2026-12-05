/* 自动云台参数和接口；速度按电机轴单位，比例/KD 使用千分值，串口调参仅本次上电有效。 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H
#include <stdint.h>
/* 正俯仰时 IMU X 轴角速度为负，映射取负 X。 */
#define GIMBAL_IMU_PITCH_AXIS (-1) /* Camera IMU: positive pitch decreases roll (X). */
/* 正水平时 IMU Z 轴角速度为正，映射取正 Z；零表示未配置。 */
#define GIMBAL_IMU_YAW_AXIS 3 /* Positive yaw increases yaw (Z); signed 1..3, 0 disables. */
/* 校准后的两轴陀螺仪静止零偏（对齐轴向后，单位 mdps）。 */
#define GIMBAL_PITCH_GYRO_BIAS 61L
#define GIMBAL_YAW_GYRO_BIAS (-305L)
/* 俯仰电机轴加速度；按 10:1 换算约为输出轴 250°/s²。 */
#define GIMBAL_PITCH_ACCEL 250000L
/* 水平电机轴加速度；按 10:1 换算约为输出轴 450°/s²。 */
#define GIMBAL_YAW_ACCEL 450000L
/* 串口 KP 允许范围，单位为千分值：500..20000 对应 0.5..20.0 倍。 */
#define GIMBAL_KP_MIN_PERMILLE 500L
#define GIMBAL_KP_MAX_PERMILLE 20000L
/* 两轴上电默认比例倍率（适配 KF 前馈与急停抑振）。 */
#define GIMBAL_PITCH_KP_PERMILLE 9500L
#define GIMBAL_YAW_KP_PERMILLE 10000L
/* 默认俯仰积分增益。 */
#define GIMBAL_PITCH_KI 3000L
/* 默认水平积分增益。 */
#define GIMBAL_YAW_KI 6000L
/* 积分允许更新的中心误差范围，超出时冻结已有积分。 */
#define GIMBAL_I_ZONE 250000L
/* 角速度一阶低通的时间常数，单位毫秒（匹配 100Hz IMU 采样）。 */
#define GIMBAL_GYRO_FILTER_MS 10U
/* 默认 IMU 速度误差修正系数 400/1000，即 0.40。 */
#define GIMBAL_GYRO_GAIN_PERMILLE 400L
/* 默认全画幅视场角（毫度），上电即启用 KF 前馈与延迟预测；设为 0 则默认关闭。 */
#define GIMBAL_PITCH_FF_MDEG 22883L
#define GIMBAL_YAW_FF_MDEG 37992L
/* 额外机械与 RS485 总线滞后前向补偿时长，单位毫秒。 */
#define GIMBAL_PREDICT_EXTRA_MS 10U
/* LensTask only. Reset dynamic state on manual takeover, stop or invalid vision. */
/* 清除两轴自动控制的积分、滤波和输出历史。 */
void gimbal_control_reset(void);
/* 读取控制运行或失效的诊断原因。 */
const char *gimbal_control_reason(void);
/* 根据当前观测计算两轴电机速度；now 是 F407 本地毫秒时间。 */
void gimbal_control_command(int32_t *pitch, int32_t *yaw, uint32_t now);
/* 处理 GIMBAL 状态及参数命令；allow_config 控制是否允许修改。 */
int gimbal_control_console(const char *line, int allow_config);
#endif

