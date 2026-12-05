/* 遥控 CAN 和镜头回调接口；模式、锁定与看门狗由实现文件维护。 */
#ifndef REMOTE_CAN_H
#define REMOTE_CAN_H
#include <stdint.h>
void remote_can_init(void);
void remote_can_poll(void);
int remote_can_online(void);
int remote_can_motion_enabled(void);
int remote_can_auto_active(void);
void remote_can_laser_off(void);
void remote_can_emergency(void);
void remote_can_diagnostics(void);
/* Called exclusively by LensTask. */
void lens_remote_motion(int16_t steps, uint8_t focus);
void lens_remote_stop(uint8_t full);
uint8_t lens_remote_command(uint8_t op, int32_t value);
uint8_t lens_remote_flags(void);
uint16_t lens_remote_iris(void);
#endif
