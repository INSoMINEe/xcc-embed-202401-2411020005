/*
 * DHT11非阻塞驱动：PC13作为开漏单总线，板上外接上拉电阻。
 * 主循环调用DHT11_Task()推进状态机；EXTI捕获传感器返回和40位数据脉冲。
 * 等待时不关闭全局中断，也不使用忙等延时，所以软件时钟和数码管照常运行。
 */
#include "dht11.h"

volatile DHT11_State dht11;
static volatile uint32_t pulse_width_cycles[41];
static volatile uint32_t rise_cycle;
static volatile uint8_t pulse_count, armed, have_rise, have_low;
static uint8_t phase;
static uint32_t phase_tick;

/* STM32F4位带别名：可直接控制GPIOC ODR的第13位。 */
#define DHT11_DQ_OUT (*(volatile uint32_t *)(0x42000000UL + \
  ((GPIOC_BASE + 0x14UL - 0x40000000UL) * 32UL) + (13UL * 4UL)))

void DHT11_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  /* 用DWT周期计数器测量每个高电平宽度，避免在中断里延时。 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  DHT11_DQ_OUT = 1U;               /* 开漏输出写1即释放总线 */
  gpio.Pin = GPIO_PIN_13;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;         /* 板上已有上拉电阻 */
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &gpio);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  dht11.status = 1U;               /* 1表示尚未完成首次读取/等待中 */
  dht11.valid = 0U;
  phase_tick = HAL_GetTick();      /* 首次采样至少等待2秒 */
  phase = 0U;
}

/* GPIO边沿中断回调：只记录时间戳和高电平宽度，不解码、不刷新LCD。 */
void DHT11_EdgeIRQ(void)
{
  uint32_t now = DWT->CYCCNT;
  if (armed == 0U) return;
  if ((GPIOC->IDR & GPIO_PIN_13) != 0U)
  {
    if (have_low != 0U) { rise_cycle = now; have_rise = 1U; }
  }
  else
  {
    have_low = 1U;
    if (have_rise != 0U && pulse_count < 41U)
    {
      pulse_width_cycles[pulse_count++] = now - rise_cycle;
      have_rise = 0U;
    }
  }
}

void DHT11_Task(void)
{
  uint32_t now = HAL_GetTick();
  GPIO_InitTypeDef gpio = {0};
  uint8_t raw[5] = {0U,0U,0U,0U,0U};
  uint8_t result = 1U;
  uint8_t i;

  if (phase == 0U)
  {
    /* 首次上电或上次通信结束后均至少等2100ms再开始下一次采样。 */
    if ((uint32_t)(now - phase_tick) < 2100U) return;
    EXTI->IMR &= ~GPIO_PIN_13;
    armed = 0U;
    DHT11_DQ_OUT = 0U;
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
    phase_tick = now;
    phase = 1U;
    ++dht11.attempts;
    return;
  }

  if (phase == 1U)
  {
    /* 主机拉低至少18ms启动DHT11，然后释放总线并捕获双边沿。 */
    if ((uint32_t)(now - phase_tick) < 20U) return;
    pulse_count = 0U;
    have_low = 1U;
    have_rise = 0U;
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_13);
    HAL_GPIO_Init(GPIOC, &gpio);   /* 输入模式使开漏线释放 */
    DHT11_DQ_OUT = 1U;
    armed = 1U;
    phase_tick = now;
    phase = 2U;
    return;
  }

  /* 数据脉冲通常约4ms结束；10ms仍未收齐则认定本次超时。 */
  if (pulse_count < 41U && (uint32_t)(now - phase_tick) < 10U) return;
  armed = 0U;
  EXTI->IMR &= ~GPIO_PIN_13;
  if (pulse_count == 41U)
  {
    result = 0U;
    for (i = 0U; i < 40U; ++i)
    {
      uint32_t pulse_us = pulse_width_cycles[i + 1U] / (SystemCoreClock / 1000000UL);
      if (pulse_us < 15U || pulse_us > 100U) result = 2U; /* 脉冲宽度异常 */
      raw[i / 8U] = (uint8_t)((raw[i / 8U] << 1) | ((pulse_us > 48U) ? 1U : 0U));
    }
    /* 数据格式：湿度整数、小数、温度整数、小数、前四字节低8位和。 */
    if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4]) result = 3U;
  }
  else result = 4U;                  /* 没收齐41个高脉冲：通信超时 */

  if (result == 0U)
  {
    for (i = 0U; i < 5U; ++i) dht11.raw[i] = raw[i];
    dht11.valid = 1U;
    ++dht11.successes;
  }
  /* 失败时不覆盖raw和valid，LCD继续显示上一次有效温湿度。 */
  else ++dht11.failures;
  dht11.status = result;
  ++dht11.completed;
  phase_tick = HAL_GetTick();
  phase = 0U;
}



