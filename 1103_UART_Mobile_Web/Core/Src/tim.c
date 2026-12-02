#include "tim.h"

/* APB1定时器时钟为84MHz。TIM6每秒触发一次，TIM7每毫秒扫描一位数码管。 */
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

void MX_TIM6_Init(void)
{
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399U;       /* 84MHz / (8399+1) = 10kHz */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 9999U;          /* 10kHz / (9999+1) = 1Hz */
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
}

void MX_TIM7_Init(void)
{
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 8399U;       /* 先将计数器时钟分频到10kHz */
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 9U;             /* 每1ms产生一次扫描中断 */
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK) Error_Handler();
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM6)
  {
    __HAL_RCC_TIM6_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  }
  else if (timer->Instance == TIM7)
  {
    __HAL_RCC_TIM7_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM7_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
  }
}
