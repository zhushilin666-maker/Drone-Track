/* F407 port: GPIO serial on SPI2 connector, TIM3_CH3 VD. */
/* 镜头驱动使用 GPIO 模拟串口访问寄存器，TIM3_CH3 提供 VD；上层负责串行调度。 */
#include "MS41908.h"

#include "lens_port.h"
#include <string.h>
#include <stdio.h>

#define MS41908_PIN_MASK(n) ((uint16_t)(1U << ((n) & 15)))
#define MS_LOGI(...)   ((void)0)

static struct ms41908m_dev_s g_ms41908m_dev;
static bool g_ms41908m_inited = false;

static ms41908m_handle_t ms41908m_default_handle(void)
{
    if (g_ms41908m_inited) {
        return &g_ms41908m_dev;
    }
    return NULL;
}

static uint16_t pin_mask(int pin)
{
    if ((pin < 0) || (pin > 79)) {
        return 0;
    }
    return MS41908_PIN_MASK(pin);
}

static GPIO_TypeDef *pin_port(int pin)
{
    static GPIO_TypeDef *const ports[] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE};
    return (pin >= 0 && pin <= 79) ? ports[(unsigned int)pin / 16U] : GPIOA;
}

static void pin_write(int pin, uint8_t level)
{
    uint16_t mask = pin_mask(pin);

    if (mask == 0) {
        return;
    }
    if (level) {
        pin_port(pin)->BSRR = (uint32_t)mask;
    } else {
        pin_port(pin)->BSRR = ((uint32_t)mask << 16);
    }
}

static uint8_t pin_read(int pin)
{
    uint16_t mask = pin_mask(pin);

    if (mask == 0) {
        return 0;
    }
    return ((pin_port(pin)->IDR & mask) != 0U) ? 1 : 0;
}

static void pin_config_output(int pin)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = pin_mask(pin);
    if (!gpio.Pin) return;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(pin_port(pin), &gpio);
}

static void pin_config_input(int pin)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = pin_mask(pin);
    if (!gpio.Pin) return;
    gpio.Mode = GPIO_MODE_INPUT;
    /* Match the working SPL reference: SOUT is a floating input. */
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(pin_port(pin), &gpio);
}

static void bb_sck_high(ms41908m_handle_t handle)  { pin_write(handle->sck_pin, 1); }
static void bb_sck_low(ms41908m_handle_t handle)   { pin_write(handle->sck_pin, 0); }
static void bb_sin_high(ms41908m_handle_t handle)  { pin_write(handle->sin_pin, 1); }
static void bb_sin_low(ms41908m_handle_t handle)   { pin_write(handle->sin_pin, 0); }
static void bb_cs_high(ms41908m_handle_t handle)   { pin_write(handle->cs_pin, 1); }
static void bb_cs_low(ms41908m_handle_t handle)    { pin_write(handle->cs_pin, 0); }
static uint8_t bb_sout_read(ms41908m_handle_t handle) { return pin_read(handle->sout_pin); }

/* MS41908 serial clock supports up to 5 MHz (tHIGH/tLOW >= 100 ns).
 * 400 ns half-period (~1.2 MHz SCK) keeps a full 24-bit IRQ-masked frame
 * around ~23 us (< 86.8 us per 115200 bps RS485 byte), preventing USART3 ORE. */
static void bb_delay(void)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = SystemCoreClock / 2500000U;
    if (cycles < 16U) cycles = 16U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) __NOP();
}

void MS41908_Diagnostics(void)
{
    ms41908m_handle_t h = ms41908m_default_handle();
    GPIO_InitTypeDef gpio = {0};
    uint16_t a = 0, b = 0, c = 0;
    uint8_t idle_down, idle_up, selected_up;
    unsigned int i;
    uint32_t cnt;
    if (!h) { printf("DIAG: driver not initialized\r\n"); return; }
    printf("DIAG pins PB13=SCK PB15=SIN PB14=SOUT PB12=CS PE5=RSTB PB0=VD\r\n");
    printf("GPIOB MODER=%08lX IDR=%04lX ODR=%04lX\r\n",
           (unsigned long)GPIOB->MODER, (unsigned long)GPIOB->IDR, (unsigned long)GPIOB->ODR);
    printf("RSTB pad=%u (expected 1); VD chip pins=35+36, NOT 37\r\n",
           (unsigned int)pin_read(h->rstb_pin));
    for (i = 0; i < 3; ++i) {
        ms41908m_read_reg(h, MS41908M_REG_SPWM_CTRL, &a);
        ms41908m_read_reg(h, MS41908M_REG_HALL_BIAS, &b);
        ms41908m_read_reg(h, MS41908M_REG_IRIS_MODE, &c);
        printf("RD%u 20=%04X (expected %04X) 04=%04X 0B=%04X\r\n",
               i + 1U, a, h->spwm_ctrl_cache, b, c);
    }
    /* CS low: SOUT should be Hi-Z. CS high without a read: driven low.
     * Weak pulls distinguish a floating line from a line held low. This
     * cannot prove cable continuity or identify the cause of a stuck line. */
    pin_write(h->cs_pin, 0);
    pin_write(h->sck_pin, 0);
    pin_write(h->sin_pin, 0);
    gpio.Pin = pin_mask(h->sout_pin);
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(pin_port(h->sout_pin), &gpio);
    delay_us(20); idle_down = pin_read(h->sout_pin);
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(pin_port(h->sout_pin), &gpio);
    delay_us(20); idle_up = pin_read(h->sout_pin);
    pin_write(h->cs_pin, 1);
    delay_us(20); selected_up = pin_read(h->sout_pin);
    pin_write(h->cs_pin, 0);
    pin_config_input(h->sout_pin);
    printf("SOUT idle_PD=%u idle_PU=%u CS1_PU=%u (nominal 0/1/0)\r\n",
           idle_down, idle_up, selected_up);
    cnt = TIM3->CNT;
    delay_ms(2);
    printf("TIM3 PSC=%lu ARR=%lu CCR3=%lu CNT=%lu->%lu CR1=%04lX\r\n",
           (unsigned long)TIM3->PSC, (unsigned long)TIM3->ARR,
           (unsigned long)TIM3->CCR3, (unsigned long)cnt,
           (unsigned long)TIM3->CNT, (unsigned long)TIM3->CR1);
    printf("DIAG cannot measure board supply or external 27MHz; check at driver board.\r\n");
}

/* 逐位发送 24 位帧；帧期间屏蔽中断保证时序，结束时恢复进入函数前的中断屏蔽状态。 */
static void bb_send_frame(ms41908m_handle_t handle, uint8_t addr,
                          uint16_t data, uint8_t is_read, uint16_t *rx_data)
{
    uint32_t frame;
    uint32_t rx_frame = 0;
    uint32_t irq_mask = __get_PRIMASK();
    int      i;

    frame = (uint32_t)(addr & 0x3F)
          | ((uint32_t)(is_read & 0x01) << 6)
          | ((uint32_t)data << 8);

    /* Keep the complete 24-bit frame uninterrupted under FreeRTOS. */
    __disable_irq();
    bb_sck_low(handle);
    bb_cs_low(handle);
    bb_delay();
    bb_cs_high(handle);
    bb_delay();

    for (i = 0; i < 24; i++) {
        bb_sck_low(handle);

        if (frame & (1U << (unsigned int)i)) {
            bb_sin_high(handle);
        } else {
            bb_sin_low(handle);
        }
        bb_delay();

        bb_sck_high(handle);
        bb_delay();

        if (is_read && (handle->sout_pin >= 0)) {
            if (bb_sout_read(handle)) {
                rx_frame |= (1U << (unsigned int)i);
            }
        }
    }

    bb_sck_low(handle);
    bb_delay();

    bb_cs_low(handle);
    bb_delay();
    __set_PRIMASK(irq_mask);

    if (is_read && (rx_data != NULL)) {
        *rx_data = (uint16_t)((rx_frame >> 8) & 0xFFFFU);
    }
}


/* Only registers with fields shared by independent actuators are cached. */
static uint16_t *cache_for(ms41908m_handle_t h, uint8_t addr)
{
    switch (addr) {
    case MS41908M_REG_SPWM_CTRL: return &h->spwm_ctrl_cache;
    case MS41908M_REG_IRIS_MODE: return &h->iris_mode_cache;
    case MS41908M_REG_ALPHA_CTRL: return &h->alpha_ctrl_cache;
    case MS41908M_REG_BETA_CTRL: return &h->beta_ctrl_cache;
    default: return NULL;
    }
}
esp_err_t ms41908m_write_reg(ms41908m_handle_t h, uint8_t addr, uint16_t value)
{
    uint16_t *cache;
    if (!h || addr > 0x3FU) return ESP_ERR_INVALID_ARG;
    bb_send_frame(h, addr, value, 0, NULL);
    cache = cache_for(h, addr);
    if (cache) *cache = value;
    return ESP_OK; /* A write-only serial bus has no acknowledgement. */
}
esp_err_t ms41908m_read_reg(ms41908m_handle_t handle, uint8_t addr, uint16_t *data)
{
    if ((handle == NULL) || (data == NULL) || addr > 0x3FU) {
        return ESP_ERR_INVALID_ARG;
    }
    if (handle->sout_pin < 0) {
        *data = 0;
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (addr == MS41908M_REG_ADC) {
        uint32_t start = HAL_GetTick();
        /* Datasheet p39: IRSAD is valid only while VD_IS is low.
         * Reserve one serial frame before the next edge; do not let IRQs
         * stretch this short read across an edge. Never wait with IRQs off. */
        for (;;) {
            uint32_t phase = TIM3->CNT;
            uint32_t mask;
            if (!(TIM3->CR1 & TIM_CR1_CEN)) { *data = 0; return ESP_ERR_TIMEOUT; }
            if (phase >= TIM3->CCR3 + 50U && phase + 400U < TIM3->ARR) {
                mask = __get_PRIMASK();
                __disable_irq();
                phase = TIM3->CNT;
                if (phase >= TIM3->CCR3 + 50U && phase + 400U < TIM3->ARR) {
                    bb_send_frame(handle, addr, 0, 1, data);
                    __set_PRIMASK(mask);
                    break;
                }
                __set_PRIMASK(mask);
            }
            if ((uint32_t)(HAL_GetTick() - start) >= 5U) {
                *data = 0; return ESP_ERR_TIMEOUT;
            }
            delay_us(5);
        }
    } else bb_send_frame(handle, addr, 0, 1, data);
    MS_LOGI("[MS41908M] RD 0x%02X = 0x%04X\r\n", addr, *data);
    return ESP_OK;
}

/* PB0 is the board's TIM3_CH3 VD output. The peripheral is exclusively owned
 * by this driver. A stopped or disconnected remote VD cannot be detected here. */
static esp_err_t vd_start(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t clk = HAL_RCC_GetPCLK1Freq(), period = 1000000U / 60U;
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U) clk *= 2U;
    if (clk < 1000000U || clk % 1000000U) return ESP_ERR_NOT_SUPPORTED;
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_TIM3_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0; gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF2_TIM3; gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    TIM3->CR1 = 0; TIM3->DIER = 0;
    TIM3->PSC = clk / 1000000U - 1U; TIM3->ARR = period - 1U;
    TIM3->CCR3 = period / 100U;
    TIM3->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    TIM3->CCER = TIM_CCER_CC3E; TIM3->EGR = TIM_EGR_UG; TIM3->SR = 0;
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    return ESP_OK;
}
esp_err_t ms41908m_init(const ms41908m_config_t *config, ms41908m_handle_t *out)
{
    ms41908m_handle_t h = &g_ms41908m_dev;
    if (!out) return ESP_ERR_INVALID_ARG;
    *out = NULL;
    g_ms41908m_inited = false;
    if (config) return ESP_ERR_NOT_SUPPORTED; /* Fixed F407 schematic wiring. */
    memset(h, 0, sizeof(*h));
    h->sck_pin = 29; h->sin_pin = 31; h->cs_pin = 28;
    h->sout_pin = 30; h->rstb_pin = 69;
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    pin_write(h->cs_pin, 0); pin_write(h->sck_pin, 0);
    pin_write(h->sin_pin, 0); pin_write(h->rstb_pin, 0);
    pin_config_output(h->cs_pin); pin_config_output(h->sck_pin);
    pin_config_output(h->sin_pin); pin_config_input(h->sout_pin);
    pin_config_output(h->rstb_pin);
    delay_ms(5); pin_write(h->rstb_pin, 1); delay_ms(20);
    if (vd_start() != ESP_OK) return ESP_ERR_NOT_SUPPORTED;
    /* Match F103 board: both active-low open-drain LED outputs low at idle. */
    ms41908m_write_reg(h, MS41908M_REG_ALPHA_CTRL, 0x0800U);
    ms41908m_write_reg(h, MS41908M_REG_BETA_CTRL, 0x0800U);
    ms41908m_write_reg(h, MS41908M_REG_IRIS_MODE, 0);
    ms41908m_write_reg(h, MS41908M_REG_SPWM_CTRL, 0x3C0AU);
    ms41908m_write_reg(h, MS41908M_REG_HALL_BIAS, 0x8200U);
    delay_ms(35); /* wait at least two VD periods before application readback */
    g_ms41908m_inited = true; *out = h;
    return ESP_OK;
}

esp_err_t ms41908m_iris_set_target(ms41908m_handle_t handle, uint16_t target)
{
    if (!handle || target > 1023U) return ESP_ERR_INVALID_ARG;
    return ms41908m_write_reg(handle, MS41908M_REG_IRIS_CTRL1, target);
}
esp_err_t ms41908m_iris_set_enable(ms41908m_handle_t handle, bool enable)
{
    uint16_t value;
    if (!handle) return ESP_ERR_INVALID_ARG;
    value = handle->iris_mode_cache;
    if (enable) value |= MS41908M_IRIS_PDWNB_Msk;
    else value &= (uint16_t)~MS41908M_IRIS_PDWNB_Msk;
    return ms41908m_write_reg(handle, MS41908M_REG_IRIS_MODE, value);
}
esp_err_t ms41908m_iris_stop(ms41908m_handle_t handle)
{
    return ms41908m_write_reg(handle, MS41908M_REG_IRIS_DUTY, 0);
}
/* 配置光圈闭环相关寄存器；通信成功不代表机械已经到位。 */
esp_err_t ms41908m_iris_closed_loop_init(ms41908m_handle_t handle, uint8_t hall_offset)
{
    uint16_t hall_reg, pid_gain_reg, pid_adv_reg;
    if (!handle) return ESP_ERR_INVALID_ARG;
    /* Configure with the output disabled; caller writes target before enabling. */
    ms41908m_write_reg(handle, MS41908M_REG_IRIS_MODE, 0);
    ms41908m_write_reg(handle, MS41908M_REG_IRIS_DUTY, 0);
    hall_reg = (uint16_t)((uint16_t)hall_offset << MS41908M_HALL_OFFSET_Pos);
    ms41908m_write_reg(handle, MS41908M_REG_HALL_BIAS, hall_reg);
    ms41908m_write_reg(handle, MS41908M_REG_IRIS_FILTER, 0);
    pid_gain_reg = (uint16_t)(0x10U << MS41908M_DGAIN_Pos);
    ms41908m_write_reg(handle, MS41908M_REG_IRIS_CTRL2, pid_gain_reg);
    ms41908m_write_reg(handle, MS41908M_REG_PID_PARAM, 0);
    pid_adv_reg = (uint16_t)(2U << MS41908M_IRIS_PWM_Pos);
    ms41908m_write_reg(handle, MS41908M_REG_PID_ADV, pid_adv_reg);
    return ms41908m_write_reg(handle, MS41908M_REG_SPEED, 0);
}
esp_err_t ms41908m_iris_get_adc(ms41908m_handle_t handle, uint16_t *adc_val)
{
    uint16_t value = 0;
    esp_err_t ret;
    if (!handle || !adc_val || !(handle->iris_mode_cache & MS41908M_IRIS_PDWNB_Msk))
        return ESP_ERR_INVALID_ARG;
    ret = ms41908m_read_reg(handle, MS41908M_REG_ADC, &value);
    *adc_val = (uint16_t)(value & 0x03FFU);
    return ret;
}
esp_err_t ms41908m_motor_set_pwm(ms41908m_handle_t handle, uint8_t pwmmode, uint8_t pwmres)
{
    uint16_t value;
    if (!handle || pwmmode > 31U || pwmres > 2U) return ESP_ERR_INVALID_ARG;
    value = (uint16_t)(handle->spwm_ctrl_cache & ~(MS41908M_SPWM_MODE_Msk | MS41908M_SPWM_RES_Msk));
    value |= (uint16_t)((uint16_t)pwmmode << MS41908M_SPWM_MODE_Pos);
    value |= (uint16_t)((uint16_t)pwmres << MS41908M_SPWM_RES_Pos);
    return ms41908m_write_reg(handle, MS41908M_REG_SPWM_CTRL, value);
}
static uint8_t motor_addr(ms41908m_motor_t m)
{ return m == MS41908M_MOTOR_ALPHA ? MS41908M_REG_ALPHA_CTRL : MS41908M_REG_BETA_CTRL; }
static uint16_t motor_cache(ms41908m_handle_t h, ms41908m_motor_t m)
{ return m == MS41908M_MOTOR_ALPHA ? h->alpha_ctrl_cache : h->beta_ctrl_cache; }
static int valid_motor(ms41908m_motor_t m)
{ return m == MS41908M_MOTOR_ALPHA || m == MS41908M_MOTOR_BETA; }
esp_err_t ms41908m_motor_stop(ms41908m_handle_t h, ms41908m_motor_t m)
{
    if (!h || !valid_motor(m)) return ESP_ERR_INVALID_ARG;
    return ms41908m_write_reg(h, motor_addr(m), (uint16_t)(motor_cache(h,m) & ~0x02FFU));
}
esp_err_t ms41908m_motor_set_enable(ms41908m_handle_t h, ms41908m_motor_t m, bool en)
{
    uint16_t value;
    if (!h || !valid_motor(m)) return ESP_ERR_INVALID_ARG;
    value = motor_cache(h,m);
    value = en ? (uint16_t)(value | 0x0400U) : (uint16_t)(value & ~0x0400U);
    return ms41908m_write_reg(h, motor_addr(m), value);
}
esp_err_t ms41908m_motor_set_period(ms41908m_handle_t h, ms41908m_motor_t m, uint16_t period)
{
    if (!h || !valid_motor(m) || !period) return ESP_ERR_INVALID_ARG;
    return ms41908m_write_reg(h, m == MS41908M_MOTOR_ALPHA ? MS41908M_REG_ALPHA_PERIOD : MS41908M_REG_BETA_PERIOD, period);
}
/* 配置所选镜头电机的一批步数和方向；上层负责批次完成判断。 */
esp_err_t ms41908m_motor_move_steps(ms41908m_handle_t h, ms41908m_motor_t m,
                                   uint8_t steps, ms41908m_dir_t dir,
                                   ms41908m_micro_t micro, uint8_t pa, uint8_t pb)
{
    uint16_t value;
    if (!h || !valid_motor(m) || !steps || (dir != MS41908M_DIR_CCW && dir != MS41908M_DIR_CW) ||
        (micro != MS41908M_MICRO_256 && micro != MS41908M_MICRO_128 && micro != MS41908M_MICRO_64))
        return ESP_ERR_INVALID_ARG;
    ms41908m_write_reg(h, m == MS41908M_MOTOR_ALPHA ? MS41908M_REG_ALPHA_PPW : MS41908M_REG_BETA_PPW,
                       (uint16_t)pa | ((uint16_t)pb << 8));
    value = (uint16_t)(motor_cache(h,m) & ~0x33FFU);
    ms41908m_write_reg(h, motor_addr(m), value);
    value |= (uint16_t)(0x0400U | steps | ((uint16_t)micro << 12));
    if (dir == MS41908M_DIR_CW) value |= 0x0100U;
    return ms41908m_write_reg(h, motor_addr(m), value);
}
esp_err_t ms41908m_led_set(ms41908m_handle_t h, ms41908m_led_t led, bool on)
{
    ms41908m_motor_t m;
    uint16_t value;
    if (!h || (led != MS41908M_LED_A && led != MS41908M_LED_B)) return ESP_ERR_INVALID_ARG;
    m = led == MS41908M_LED_B ? MS41908M_MOTOR_ALPHA : MS41908M_MOTOR_BETA;
    value = motor_cache(h,m);
    value = on ? (uint16_t)(value | 0x0800U) : (uint16_t)(value & ~0x0800U);
    return ms41908m_write_reg(h, motor_addr(m), value);
}
