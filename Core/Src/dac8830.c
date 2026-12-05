/* DAC8830 双通道 SPI 输出，ZeroCode 是各通道零点补偿。 */
#include "dac8830.h"
#include "spi.h"

int16_t ZeroCode[2] = {0, 0}; /* Same module: preserve F103 millivolt calibration. */
static HAL_StatusTypeDef status = HAL_OK;

void dac8830_init(void)
{
    HAL_GPIO_WritePin(DAC_TEST_CS1_GPIO_Port, DAC_TEST_CS1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DAC_TEST_CS2_GPIO_Port, DAC_TEST_CS2_Pin, GPIO_PIN_SET);
}

/* 发送高字节在前的 16 位值；即使 SPI 超时也释放片选。 */
static void write_code(uint16_t code, uint8_t channels)
{
    uint8_t data[2] = {(uint8_t)(code >> 8), (uint8_t)code};
    if (channels & 1U) HAL_GPIO_WritePin(DAC_TEST_CS1_GPIO_Port, DAC_TEST_CS1_Pin, GPIO_PIN_RESET);
    if (channels & 2U) HAL_GPIO_WritePin(DAC_TEST_CS2_GPIO_Port, DAC_TEST_CS2_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi1, data, 2, 2);
    /* Always release both chip selects, including on timeout. */
    HAL_GPIO_WritePin(DAC_TEST_CS1_GPIO_Port, DAC_TEST_CS1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DAC_TEST_CS2_GPIO_Port, DAC_TEST_CS2_Pin, GPIO_PIN_SET);
}

void dac8830_write_data1(uint16_t code) { write_code(code, 1); }
void dac8830_write_data2(uint16_t code) { write_code(code, 2); }
void dac8830_write_data12(uint16_t code) { write_code(code, 3); }
HAL_StatusTypeDef dac8830_last_status(void) { return status; }
