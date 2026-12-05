/* 双轴 RS485 接口；速度设定单位为电机轴 0.01°/s，反馈有独立新鲜度。 */
#ifndef RS485_MOTOR_H
#define RS485_MOTOR_H
#include <stdint.h>
void rs485_motor_init(void);
void rs485_motor_irq(void);
void rs485_motor_poll(void);
int rs485_motor_command(char *line);
void rs485_remote_set(int32_t pitch, int32_t yaw);
void rs485_remote_stop(void);
void rs485_remote_poll(void);
uint8_t rs485_remote_faults(void);
void rs485_remote_feedback(uint8_t data[8]);
/* Called by LensTask; reports cached data, does not issue motor requests. */
void rs485_remote_diagnostics(void);
/* Read or clear per-axis speed-command timing counters. LensTask only. */
void rs485_remote_statistics(uint8_t reset);
#endif
