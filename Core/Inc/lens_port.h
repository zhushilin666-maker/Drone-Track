/* 镜头驱动延时和 DWT 初始化接口。 */
#ifndef LENS_PORT_H
#define LENS_PORT_H
#include <stdint.h>
void lens_port_init(void);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
#endif
