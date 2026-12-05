/* Exercise actual driver functions; literal register expectations come from
 * supplied MS41908M-2.pdf pp14,36,39, independent of driver field macros. */
#include <assert.h>
#include <stdio.h>
#include "MS41908.h"
MockTimer mock_timer;
static struct ms41908m_dev_s device;
static uint16_t registers[64];
static uint32_t elapsed_us, primask, frames;
static int frozen;
#define MS_LOGI(...) ((void)0)
#define __get_PRIMASK() primask
#define __disable_irq() (primask = 1)
#define __set_PRIMASK(x) (primask = (x))
uint32_t HAL_GetTick(void) { return elapsed_us / 1000U; }
static void delay_us(uint32_t us)
{
    elapsed_us += us;
    if (!frozen && (mock_timer.CR1 & TIM_CR1_CEN))
        mock_timer.CNT = (mock_timer.CNT + us) % (mock_timer.ARR + 1U);
}
static void bb_send_frame(ms41908m_handle_t h, uint8_t addr, uint16_t data,
                          uint8_t read, uint16_t *value)
{
    (void)h; (void)data; assert(read);
    if (addr == 0x0C) {
        assert(primask == 1U);
        assert(mock_timer.CNT >= mock_timer.CCR3 + 50U);
        assert(mock_timer.CNT + 400U < mock_timer.ARR);
    }
    ++frames;
    *value = registers[addr];
}
esp_err_t ms41908m_write_reg(ms41908m_handle_t h, uint8_t addr, uint16_t data)
{
    assert(h);
    registers[addr] = data;
    if (addr == 0x0B) h->iris_mode_cache = data;
    if (addr == 0x20) h->spwm_ctrl_cache = data;
    if (addr == 0x24) h->alpha_ctrl_cache = data;
    if (addr == 0x29) h->beta_ctrl_cache = data;
    return ESP_OK;
}
#include "iris_driver_under_test.c"

int main(void)
{
    uint16_t adc;
    device.sout_pin = 30;
    device.spwm_ctrl_cache = 0x000A;
    assert(ms41908m_motor_set_pwm(&device, 28, 1) == ESP_OK);
    assert(registers[0x20] == 0x3C0A); /* PWMRES=1 is D14:D13. */
    device.alpha_ctrl_cache = 0x0800;
    assert(ms41908m_motor_move_steps(&device, MS41908M_MOTOR_ALPHA, 22,
           MS41908M_DIR_CW, MS41908M_MICRO_256, 0x55, 0xAA) == ESP_OK);
    assert(registers[0x23] == 0xAA55 && registers[0x24] == 0x0D16);
    assert(ms41908m_motor_stop(&device, MS41908M_MOTOR_ALPHA) == ESP_OK);
    assert(registers[0x24] == 0x0D00);
    assert(ms41908m_motor_set_enable(&device, MS41908M_MOTOR_ALPHA, false) == ESP_OK);
    assert(registers[0x24] == 0x0900);
    assert(ms41908m_led_set(&device, MS41908M_LED_B, false) == ESP_OK);
    assert(registers[0x24] == 0x0100);
    assert(ms41908m_motor_set_enable(&device, (ms41908m_motor_t)2, true) == ESP_ERR_INVALID_ARG);
    mock_timer.ARR = 16665;
    mock_timer.CCR3 = 166;
    mock_timer.CR1 = TIM_CR1_CEN;
    registers[0x0C] = 0xF123;
    mock_timer.CNT = 30; /* Starts during VD high: must defer ADC read. */
    assert(ms41908m_iris_closed_loop_init(&device, 130) == ESP_OK);
    assert(registers[0x03] == 0x0400); /* PWM_IRIS=2 in D11:D9, not D13:D11. */
    assert(registers[0x04] == 0x8200 && registers[0x0B] == 0);
    assert(registers[0x01] == 0x2000 && registers[0x05] == 0);
    device.iris_mode_cache = 0x0400;
    assert(ms41908m_iris_get_adc(&device, &adc) == ESP_OK && adc == 0x123);
    assert(elapsed_us >= 186 && primask == 0);
    mock_timer.CNT = 16500; elapsed_us = 0;
    assert(ms41908m_read_reg(&device, 0x0C, &adc) == ESP_OK);
    assert(elapsed_us > 300); /* Must cross next VD pulse before reading. */
    mock_timer.CR1 = 0;
    assert(ms41908m_read_reg(&device, 0x0C, &adc) == ESP_ERR_TIMEOUT);
    mock_timer.CR1 = TIM_CR1_CEN; frozen = 1; mock_timer.CNT = 0;
    elapsed_us = 0;
    assert(ms41908m_read_reg(&device, 0x0C, &adc) == ESP_ERR_TIMEOUT);
    assert(elapsed_us >= 5000 && primask == 0);
    /* Ordinary registers remain readable even if VD is stopped. */
    mock_timer.CR1 = 0;
    assert(ms41908m_read_reg(&device, 0x04, &adc) == ESP_OK && adc == 0x8200);
    assert(ms41908m_read_reg(&device, 0x40, &adc) == ESP_ERR_INVALID_ARG);
    device.sout_pin = -1;
    assert(ms41908m_read_reg(&device, 0x04, &adc) == ESP_ERR_NOT_SUPPORTED);
    assert(frames >= 3U);
    puts("PASS: real iris initialization register values, ADC low-window/edge guard, timeout, IRQ restoration.");
    return 0;
}
