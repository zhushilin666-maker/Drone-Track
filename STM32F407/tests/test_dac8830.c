#include <assert.h>
#include <stdint.h>
#include <stdio.h>
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define HAL_TIMEOUT 3
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define DAC_TEST_CS1_GPIO_Port 1
#define DAC_TEST_CS2_GPIO_Port 2
#define DAC_TEST_CS1_Pin 4
#define DAC_TEST_CS2_Pin 3
static int hspi1, fail, cs[3] = {0, 1, 1}, expected;
static void HAL_GPIO_WritePin(int port, int pin, int level)
{ (void)pin; cs[port] = level; }
static HAL_StatusTypeDef HAL_SPI_Transmit(int *handle, uint8_t *data, int count, int timeout)
{
    assert(handle == &hspi1 && count == 2 && timeout == 2);
    assert(data[0] == 0xA5 && data[1] == 0x69);
    assert(cs[1] == !(expected & 1) && cs[2] == !(expected & 2));
    return fail ? HAL_TIMEOUT : HAL_OK;
}
#include "dac8830_under_test.c"
int main(void)
{
    dac8830_init(); assert(cs[1] && cs[2]);
    expected = 1; dac8830_write_data1(0xA569); assert(cs[1] && cs[2]);
    expected = 2; dac8830_write_data2(0xA569); assert(cs[1] && cs[2]);
    expected = 3; dac8830_write_data12(0xA569); assert(cs[1] && cs[2]);
    fail = 1; dac8830_write_data12(0xA569);
    assert(dac8830_last_status() == HAL_TIMEOUT && cs[1] && cs[2]);
    puts("PASS: DAC8830 MSB-first 16 clock bits, independent/shared chip selects, timeout cleanup.");
    return 0;
}
