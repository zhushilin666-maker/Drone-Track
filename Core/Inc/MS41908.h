/* MS41908 寄存器、设备配置及镜头驱动接口。 */
/* MS41908M on the F407 lens connector. Single LensTask owns this driver. */
#ifndef MS41908_H
#define MS41908_H
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_ARG (-1)
#define ESP_ERR_NOT_SUPPORTED (-3)
#define ESP_ERR_TIMEOUT (-4)
#define MS41908M_REG_IRIS_CTRL1 0x00U
#define MS41908M_REG_IRIS_CTRL2 0x01U
#define MS41908M_REG_PID_PARAM 0x02U
#define MS41908M_REG_PID_ADV 0x03U
#define MS41908M_REG_HALL_BIAS 0x04U
#define MS41908M_REG_IRIS_FILTER 0x05U
#define MS41908M_REG_IRIS_DUTY 0x0AU
#define MS41908M_REG_IRIS_MODE 0x0BU
#define MS41908M_REG_ADC 0x0CU
#define MS41908M_REG_SPEED 0x0EU
#define MS41908M_REG_SPWM_CTRL 0x20U
#define MS41908M_REG_ALPHA_PPW 0x23U
#define MS41908M_REG_ALPHA_CTRL 0x24U
#define MS41908M_REG_ALPHA_PERIOD 0x25U
#define MS41908M_REG_BETA_PPW 0x28U
#define MS41908M_REG_BETA_CTRL 0x29U
#define MS41908M_REG_BETA_PERIOD 0x2AU
#define MS41908M_IRIS_PDWNB_Msk 0x0400U
#define MS41908M_SPWM_MODE_Msk 0x1F00U
#define MS41908M_SPWM_RES_Msk 0x6000U
#define MS41908M_SPWM_MODE_Pos 8U
#define MS41908M_SPWM_RES_Pos 13U
#define MS41908M_IRIS_PWM_Pos 9U
#define MS41908M_HALL_OFFSET_Pos 8U
#define MS41908M_DGAIN_Pos 9U
#define MS41908M_VD_FREQ_HZ 60U
#define MS41908M_VD_DUTY_PERCENT 1U
typedef enum { MS41908M_MICRO_256=0, MS41908M_MICRO_128=2, MS41908M_MICRO_64=3 } ms41908m_micro_t;
typedef enum { MS41908M_DIR_CCW=0, MS41908M_DIR_CW=1 } ms41908m_dir_t;
typedef enum { MS41908M_MOTOR_ALPHA=0, MS41908M_MOTOR_BETA=1 } ms41908m_motor_t;
typedef enum { MS41908M_LED_A=0, MS41908M_LED_B=1 } ms41908m_led_t;
typedef struct { int unused; } ms41908m_config_t;
struct ms41908m_dev_s {
    int sck_pin, sin_pin, cs_pin, sout_pin, rstb_pin;
    uint16_t spwm_ctrl_cache, iris_mode_cache, alpha_ctrl_cache, beta_ctrl_cache;
};
typedef struct ms41908m_dev_s *ms41908m_handle_t;
esp_err_t ms41908m_init(const ms41908m_config_t *, ms41908m_handle_t *);
esp_err_t ms41908m_read_reg(ms41908m_handle_t, uint8_t, uint16_t *);
esp_err_t ms41908m_write_reg(ms41908m_handle_t, uint8_t, uint16_t);
esp_err_t ms41908m_motor_set_pwm(ms41908m_handle_t, uint8_t, uint8_t);
esp_err_t ms41908m_motor_move_steps(ms41908m_handle_t, ms41908m_motor_t, uint8_t, ms41908m_dir_t, ms41908m_micro_t, uint8_t, uint8_t);
esp_err_t ms41908m_motor_stop(ms41908m_handle_t, ms41908m_motor_t);
esp_err_t ms41908m_motor_set_enable(ms41908m_handle_t, ms41908m_motor_t, bool);
esp_err_t ms41908m_motor_set_period(ms41908m_handle_t, ms41908m_motor_t, uint16_t);
esp_err_t ms41908m_led_set(ms41908m_handle_t, ms41908m_led_t, bool);
esp_err_t ms41908m_iris_closed_loop_init(ms41908m_handle_t, uint8_t);
esp_err_t ms41908m_iris_set_target(ms41908m_handle_t, uint16_t);
esp_err_t ms41908m_iris_set_enable(ms41908m_handle_t, bool);
esp_err_t ms41908m_iris_stop(ms41908m_handle_t);
esp_err_t ms41908m_iris_get_adc(ms41908m_handle_t, uint16_t *);
void MS41908_Diagnostics(void);
#endif
