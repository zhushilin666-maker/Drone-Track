/* USER CODE BEGIN Header */
/* SensorTask 采集传感器；LensTask 串行执行云台、镜组和通信处理。 */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lens_app.h"
#include "lens_port.h"
#include "debug_console.h"
#include "boot_diag.h"
#include "sensors.h"
#include "vision_uart.h"
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static volatile uint32_t health_runs, health_last_ms;
static volatile uint32_t lens_task_beats, sensor_task_beats;
static volatile uint32_t led_mode; /* 0 automatic; 1 GPIO low; 2 GPIO high. */
/* USER CODE END Variables */
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LensTask */
osThreadId_t LensTaskHandle;
const osThreadAttr_t LensTask_attributes = {
  .name = "LensTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for HealthTask */
osThreadId_t HealthTaskHandle;
const osThreadAttr_t HealthTask_attributes = {
  .name = "HealthTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void iwdg_start_2s(void)
{
  /* 调试器暂停内核时冻结 IWDG，防止单步调试误触发复位。 */
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  /* LSI ~32 kHz / 64 = 500 Hz，重装载 2000 约 4.0 秒超时（兼容 Flash 128KB Sector11 擦写）。 */
  IWDG->KR = 0x5555U;
  IWDG->PR = 4U;
  IWDG->RLR = 2000U;
  IWDG->KR = 0xAAAAU;
  IWDG->KR = 0xCCCCU;
}
/* USER CODE END FunctionPrototypes */

void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask05(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartTask02, NULL, &SensorTask_attributes);

  /* creation of LensTask */
  LensTaskHandle = osThreadNew(StartTask03, NULL, &LensTask_attributes);

  /* creation of HealthTask */
  HealthTaskHandle = osThreadNew(StartTask05, NULL, &HealthTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (!SensorTaskHandle || !LensTaskHandle || !HealthTaskHandle) Error_Handler();
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  sensors_init();
  /* Infinite loop */
  for(;;)
  {
    sensors_poll();
    vision_uart_telemetry_poll();
    ++sensor_task_beats;
    osDelay(1);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the LensTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  boot_stage = 8;
  boot_diag_write("BOOT LENS TASK RUNNING\r\n");
  lens_port_init();
  debug_console_init();
  /* 等待 400ms 让双机与镜组 5V/12V 供电轨彻底平稳，消除开关抖动与串口寄生电残留影响。 */
  osDelay(400);
  lens_app_init();
  /* Single owner of both DAC and lens; UART IRQ only buffers bytes. */
  for(;;)
  {
    lens_app_poll();
    ++lens_task_beats;
    osDelay(1);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the HealthTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void *argument)
{
  /* USER CODE BEGIN StartTask05 */
  uint32_t last_lens = 0, last_sensor = 0;
  uint8_t tasks_started = 0;
  iwdg_start_2s();
  for(;;)
  {
    uint32_t cur_lens = lens_task_beats;
    uint32_t cur_sensor = sensor_task_beats;
    if (!tasks_started) {
      if (cur_lens && cur_sensor) {
        tasks_started = 1;
        last_lens = cur_lens;
        last_sensor = cur_sensor;
      }
      /* 启动初期允许 LensTask 完成 MS41908 初始化，先正常喂狗。 */
      IWDG->KR = 0xAAAAU;
    } else if (cur_lens != last_lens && cur_sensor != last_sensor) {
      last_lens = cur_lens;
      last_sensor = cur_sensor;
      IWDG->KR = 0xAAAAU;
    }
    uint8_t lst = lens_app_led_state();
    taskENTER_CRITICAL();
    ++health_runs;
    health_last_ms = HAL_GetTick();
    if (led_mode == 0U) {
      if (lst == LENS_LED_INIT) {
        HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET); /* 初始化中：灭 */
      } else if (lst == LENS_LED_FAULT) {
        HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET); /* 初始化失败：常亮 */
      } else {
        HAL_GPIO_TogglePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin); /* 初始化完成：闪烁 */
      }
    }
    taskEXIT_CRITICAL();
    osDelay(500);
  }
  /* USER CODE END StartTask05 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
int board_diag_led(const char *mode)
{
  uint32_t value;
  if (!strcmp(mode, "AUTO")) value = 0;
  else if (!strcmp(mode, "LOW")) value = 1;
  else if (!strcmp(mode, "HIGH")) value = 2;
  else return 0;
  taskENTER_CRITICAL();
  led_mode = value;
  if (value) HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                              value == 1U ? GPIO_PIN_RESET : GPIO_PIN_SET);
  taskEXIT_CRITICAL();
  return 1;
}

void board_diag_status(void)
{
  uint32_t runs, age, mode, odr, idr, moder;
  taskENTER_CRITICAL();
  runs = health_runs;
  age = HAL_GetTick() - health_last_ms;
  mode = led_mode;
  odr = (GPIOC->ODR >> 13) & 1U;
  idr = (GPIOC->IDR >> 13) & 1U;
  moder = (GPIOC->MODER >> 26) & 3U;
  taskEXIT_CRITICAL();
  printf("HEALTH runs=%lu age_ms=%lu HAL_ms=%lu RTOS_tick=%lu\r\n",
         (unsigned long)runs, (unsigned long)age, (unsigned long)HAL_GetTick(),
         (unsigned long)xTaskGetTickCount());
  printf("LED PC13 mode=%s MODER=%lu ODR=%lu IDR=%lu\r\n",
         mode == 0U ? "AUTO" : (mode == 1U ? "LOW" : "HIGH"),
         (unsigned long)moder, (unsigned long)odr, (unsigned long)idr);
}
/* USER CODE END Application */

