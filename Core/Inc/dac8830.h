/* DAC8830 双通道 SPI 输出接口。 */
#ifndef DAC8830_H
#define DAC8830_H
#include "main.h"
extern int16_t ZeroCode[2];
#define dac8830_range 20000.0f
#define dac8830_shifting 10000.0f
void dac8830_init(void);
void dac8830_write_data1(uint16_t code);
void dac8830_write_data2(uint16_t code);
void dac8830_write_data12(uint16_t code);
HAL_StatusTypeDef dac8830_last_status(void);
#endif
