/* 传感器快照接口；时间戳使用 F407 本地毫秒，控制前必须检查 valid。 */
#ifndef SENSORS_H
#define SENSORS_H
#include <stdint.h>
#define SENSORS_IMU_PERIOD_MS 10U
#define SENSORS_IMU_TIMEOUT_MS 100U
typedef struct {
    int32_t acc_mg[3];
    int32_t gyro_mdps[3];
    int32_t angle_mdeg[3];
    uint32_t sampled_ms;
    uint8_t valid;
} sensors_imu_sample_t;
/* Atomic snapshot; valid requires a successful, recent I2C read. */
int sensors_imu_get(sensors_imu_sample_t *sample);
#define SENSORS_RANGE_TIMEOUT_MS 1000U
typedef struct {
    uint32_t seq, sampled_ms, age_ms;
    uint16_t distance_dm;
    uint8_t enabled, seen, valid, function, status;
} sensors_range_sample_t;
int sensors_range_get(sensors_range_sample_t *sample);
void sensors_range_target(uint8_t valid);
void sensors_init(void);
void sensors_poll(void);
void sensors_uart_irq(void);
int sensors_command(const char *line);
#endif
