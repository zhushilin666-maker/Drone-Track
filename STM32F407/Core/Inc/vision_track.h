/* 视觉坐标为归一化值乘 1000000，中心为 500000；速度上限和 P_SCALE 使用电机轴单位。 */
#ifndef VISION_TRACK_H
#define VISION_TRACK_H
#include <stdint.h>
/* Speeds are motor-axis 0.01 deg/s, including the existing 10:1 gearbox. */
/* 本地通信的独立超时上限，单位毫秒。 */
#define VISION_UART_BAUD 460800U
#define VISION_TIMEOUT_MS 200U
/* 观测编码年龄、线传输及本地等待时间的总年龄上限。 */
#define VISION_MAX_AGE_MS 150U
/* 单个半包允许的最长组装时间。 */
#define VISION_PACKET_TIMEOUT_MS 100U
/* 图像坐标中心死区，对应画面宽或高的 0.2%。 */
#define VISION_DEADBAND 2000L
/* 自动俯仰速度上限，按 10:1 换算约为输出轴 90°/s；底层指令限幅为 90000。 */
#define VISION_PITCH_MAX 90000L
/* 自动水平速度上限，按 10:1 换算约为输出轴 90°/s；不超过底层指令限幅 90000。 */
#define VISION_YAW_MAX 90000L
/* 俯仰比例及 IMU 修正采用原基准，提高最高速度不改变响应斜率和反馈幅度。 */
#define VISION_PITCH_P_SCALE 10000L
/* 水平比例项采用独立基准，调整最终限速时不自动改变比例斜率。 */
#define VISION_YAW_P_SCALE 20000L /* Preserve the pre-r23 proportional response. */
typedef struct {
    /* 依次为接受/拒绝/旧帧计数、当前序号、目标编号和本地接收时间。 */
    uint32_t accepted, rejected, old_packets, seq, track_id, received_ms;
    /* Jetson 编码年龄、估算线传输时间、原始检测中心 (raw_cx, raw_cy) 及目标框宽高与置信度(ppm)。 */
    uint32_t age_ms, wire_ms, cx, cy, width, height, confidence;
    /* 是否已有序号基准、当前观测是否可用、协议中的原始状态。 */
    uint8_t have_seq, valid, status;
} vision_track_state_t;
/* 清空全部视觉会话和统计状态。 */
void vision_track_reset(void);
/* 串口接收错误时使观测及半包失效。 */
void vision_track_fault(void);
/* Pass local byte arrival time, not host_ms. Called only from LensTask. */
/* 按字节输入报文及该字节在 F407 的到达时间。 */
void vision_track_feed(uint8_t byte, uint32_t now);
/* 处理半包和目标观测超时。 */
void vision_track_poll(uint32_t now);
/* 输出基于中心误差的两轴比例速度。 */
void vision_track_command(int32_t *pitch, int32_t *yaw, uint32_t now);
/* 取得视觉解析状态，调用方需遵循单任务访问约定。 */
const vision_track_state_t *vision_track_state(void);
#endif

