/* LensTask 所有的镜组和应用控制入口。 */
#ifndef LENS_APP_H
#define LENS_APP_H
#include <stdint.h>
enum {
    LENS_LED_INIT = 0,  /* 镜头初始化未完成：PC13 保持熄灭不闪烁 */
    LENS_LED_READY = 1, /* 镜头初始化成功就绪：PC13 周期闪烁 */
    LENS_LED_FAULT = 2  /* 镜头驱动离线或回零失败：PC13 常亮告警 */
};
void lens_app_init(void);
void lens_app_poll(void);
uint8_t lens_app_led_state(void);
#endif
