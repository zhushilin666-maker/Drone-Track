/* 镜头驱动时间接口：DWT 周期计数实现微秒延时；RTOS 运行时毫秒延时使用任务等待。 */
#include "lens_port.h"
#include "main.h"
#include "cmsis_os2.h"

void lens_port_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000U) * us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) __NOP();
}

void delay_ms(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning) {
        uint32_t ticks = (ms * osKernelGetTickFreq() + 999U) / 1000U;
        /* A one-tick sleep can otherwise return in only a few us. */
        if (ticks) osDelay(ticks + 1U);
    } else HAL_Delay(ms);
}
