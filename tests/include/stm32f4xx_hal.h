#ifndef MOCK_HAL_H
#define MOCK_HAL_H
#include <stdint.h>
typedef struct { uint32_t CNT, SR, PSC, ARR, CCR3, CR1; } MockTimer;
extern MockTimer mock_timer;
#define TIM3 (&mock_timer)
#define TIM_SR_UIF 1U
#define TIM_CR1_CEN 1U
#define HAL_OK 0
uint32_t HAL_GetTick(void);
#endif
