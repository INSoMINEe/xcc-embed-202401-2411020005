/**
  ******************************************************************************
  * @file    app.c
  * @brief   呼吸灯应用层实现：三种灯效 + 按键消抖 + PWM 输入捕获（只驱动 L7）
  ******************************************************************************
  * 分工（对应实验报告「程序结构」一节）：
  *   EXTI0 中断      : 只把「PE0 出现下降沿」这件事记成一次候选事件，立即返回
  *   TIM6 更新中断   : 只做 1 ms 计数（应用节拍），不做业务
  *   TIM3 捕获中断   : 只做输入捕获读数与边沿极性切换
  *   主循环          : 取走候选事件 → 1 ms 采样消抖 → 切换模式 → 按时间更新 CCR1
  *   TIM10 硬件      : 按 CCR1 持续输出 10 kHz PWM 到 PF6，不占用 CPU
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "app.h"
#include "tim.h"

/* Private define ------------------------------------------------------------*/

/* 呼吸效果的更新间隔与步长。
 * 基础版：每 5 ms 更新一次，每次 ±4 → 单程 800/4 = 200 步 → 200×5 ms = 1000 ms
 *        一个完整周期 = 变亮 1000 ms + 变暗 1000 ms ≈ 2 s
 * 改速版：每 10 ms 更新一次，每次 ±4 → 单程 200×10 ms = 2000 ms
 *        一个完整周期 ≈ 4 s（PWM 频率 10 kHz、CCR 范围 0~800 都不变） */
#if APP_BREATH_4S_VERSION
  #define BREATH_STEP_MS    10U
#else
  #define BREATH_STEP_MS    5U
#endif
#define BREATH_STEP_CCR     4U

/* 闪烁模式：500 ms 翻转一次，完整周期约 1 s */
#define BLINK_HALF_MS       500U

/* 按键消抖：连续 20 ms 低电平确认按下；连续 20 ms 高电平确认释放 */
#define KEY_DEBOUNCE_MS     20U

/* 其余 7 个灯的熄灭掩码：L1~L6 在 PF0~PF5（普通 GPIO），L8 在 PF7（TIM11 通道）。
 * 初始化时统一置为高电平，此后全程不再改动，保证只有 L7 参与灯效。 */
#define LED_SW_PINS         (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | \
                             GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5)
#define LED_SW_OFF_MASK     (LED_SW_PINS << 16)        /* BSRR 高 16 位：写 1 → 高电平熄灭 */

/* Private variables ---------------------------------------------------------*/

volatile uint32_t g_app_tick_ms = 0U;
volatile uint8_t  g_app_mode    = APP_MODE_STEADY;
volatile uint16_t g_app_ccr     = APP_PWM_ARR_PLUS1;

/* 灯效状态 */
static uint16_t s_ccr         = APP_PWM_ARR_PLUS1;   /* 当前比较值 0~800 */
static int8_t   s_breath_dir  = 1;                   /* +1 变亮，-1 变暗 */
static uint32_t s_breath_last = 0U;                  /* 上次呼吸步进的节拍 */
static uint32_t s_blink_last  = 0U;                  /* 上次闪烁翻转的节拍 */
static uint8_t  s_blink_on    = 1U;

/* 按键状态机 */
static volatile uint8_t s_key_event    = 0U;   /* EXTI 置位，主循环取走清零 */
static uint8_t  s_key_settling = 0U;           /* 正在采样，判断是否为真实按下 */
static uint8_t  s_key_active   = 0U;           /* 已确认按下，等待释放 */
static uint32_t s_key_sample_t = 0U;           /* 上次 1 ms 采样时刻 */
static uint8_t  s_key_low_cnt  = 0U;           /* 连续低/高电平的采样次数 */

/* 输入捕获测量结果 */
volatile uint32_t g_ic_period_us         = 0U;
volatile uint32_t g_ic_high_us           = 0U;
volatile uint32_t g_ic_freq_hz           = 0U;
volatile uint32_t g_ic_low_duty_permille = 0U;
volatile uint32_t g_ic_capture_cnt       = 0U;

static uint32_t s_ic_rise = 0U;                /* 上升沿时刻（计数器值，1 us/tick） */
static uint32_t s_ic_fall = 0U;                /* 下降沿时刻 */
static uint8_t  s_ic_stage = 0U;               /* 0 等上升沿 / 1 等下降沿 / 2 等下一个上升沿 */

/* Private function prototypes -----------------------------------------------*/
static void     App_ApplyBrightness(uint16_t ccr);
static void     App_EnterMode(uint8_t mode);
static void     App_NextMode(void);
static uint8_t  App_TakeKeyEvent(void);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  把亮度值写到 TIM10_CH1 的 CCR1（只有 L7 会跟着变）
  * @param  ccr 0 ~ 800，对应有效（低电平）占空比 0% ~ 100%
  * @note   本板 LED 低电平点亮，且 TIM10 配置为 PWM1 + 低极性，
  *         因此 CCR1 越大 → 低电平占比越大 → 灯越亮。
  */
static void App_ApplyBrightness(uint16_t ccr)
{
  if (ccr > APP_PWM_ARR_PLUS1)
  {
    ccr = APP_PWM_ARR_PLUS1;
  }

  s_ccr     = ccr;
  g_app_ccr = ccr;

  /* L7：TIM10_CH1 硬件 PWM（PF6，AF3）—— 全工程唯一驱动灯光的语句 */
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr);
}

/**
  * @brief  进入某个模式，并重置亮度 / 方向 / 计时基准，保证效果可重复
  */
static void App_EnterMode(uint8_t mode)
{
  uint32_t now = g_app_tick_ms;

  g_app_mode    = mode;
  s_breath_dir  = 1;            /* 呼吸总是从“变亮”开始 */
  s_breath_last = now;
  s_blink_last  = now;
  s_blink_on    = 1U;           /* 闪烁总是从“亮”开始 */

  switch (mode)
  {
    case APP_MODE_STEADY:       /* 常亮：CCR1 保持 800 */
      App_ApplyBrightness(APP_PWM_ARR_PLUS1);
      break;

    case APP_MODE_BLINK:        /* 闪烁：从亮态开始 */
      App_ApplyBrightness(APP_PWM_ARR_PLUS1);
      break;

    case APP_MODE_BREATH:       /* 呼吸：从最暗开始向上爬 */
    default:
      App_ApplyBrightness(0U);
      break;
  }
}

/**
  * @brief  切换到下一个模式：常亮 → 闪烁 → 呼吸 → 常亮
  */
static void App_NextMode(void)
{
  uint8_t next = (uint8_t)((g_app_mode + 1U) % 3U);
  App_EnterMode(next);
}

/**
  * @brief  在短临界区里“取走并清零”候选事件，避免读写交错丢事件
  * @retval 1 表示期间至少发生过一次下降沿
  * @note   volatile 只保证每次都从内存读，不保证“读-改-写”三步的原子性，
  *         所以这里关中断保护，并保存/恢复 PRIMASK，避免破坏调用者的中断状态。
  */
static uint8_t App_TakeKeyEvent(void)
{
  uint32_t primask = __get_PRIMASK();
  uint8_t  ev;

  __disable_irq();
  ev = s_key_event;
  s_key_event = 0U;
  __set_PRIMASK(primask);

  return ev;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  应用初始化（在 main 里所有 MX_xxx_Init() 之后调用一次）
  */
void App_Init(void)
{
  /* 1 ms 应用节拍：TIM6 更新中断（84 MHz /(84×1000) = 1 kHz） */
  HAL_TIM_Base_Start_IT(&htim6);

  /* 其余 7 个灯一律熄灭，保证上电后只有 L7 参与灯效：
   *   L1~L6：PF0~PF5 是普通推挽输出，BSRR 一次置高即可
   *   L8   ：PF7 已被 TIM11_CH1 的 CCR=0 拉成常高（见 MX_TIM11_Init）
   * 注意：TIM7 软件 PWM 载波默认不启动（HAL_TIM_Base_Start_IT(&htim7) 已去掉），
   *       这样 PF0~PF5 会稳定保持高电平，不会出现微亮或闪烁。 */
  GPIOF->BSRR = LED_SW_OFF_MASK;

#if APP_DEMO_FIXED_DUTY
  /* 任务1：固定占空比调光测试，屏蔽灯效与按键 */
  App_ApplyBrightness(APP_FIXED_CCR);
#else
  /* 上电默认进入常亮模式 */
  App_EnterMode(APP_MODE_STEADY);
#endif
}

/**
  * @brief  主循环任务，所有阻塞操作都不用，保证按键随时可响应
  */
void App_Process(void)
{
  uint32_t now = g_app_tick_ms;

  /* ---------------- 1. 取走 EXTI 记录的候选事件 ---------------- */
  if (App_TakeKeyEvent() != 0U)
  {
    if ((s_key_settling == 0U) && (s_key_active == 0U))
    {
      s_key_settling = 1U;
      s_key_low_cnt  = 0U;
      s_key_sample_t = now;
    }
  }

  /* ---------------- 2. 按下消抖：每 1 ms 采样一次 PE0 ---------------- */
  if ((s_key_settling != 0U) && ((now - s_key_sample_t) >= 1U))
  {
    s_key_sample_t = now;

    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET)
    {
      s_key_low_cnt++;
      if (s_key_low_cnt >= KEY_DEBOUNCE_MS)     /* 连续 20 ms 低电平 → 确认按下 */
      {
        s_key_settling = 0U;
        s_key_active   = 1U;                    /* 锁定，按住不放不会重复切换 */
        s_key_low_cnt  = 0U;
        s_key_sample_t = now;
#if (APP_DEMO_FIXED_DUTY == 0)
        App_NextMode();
#endif
      }
    }
    else
    {
      s_key_settling = 0U;                      /* 中途回高 → 判为抖动，放弃 */
    }
  }

  /* ---------------- 3. 释放确认：连续 20 ms 高电平才允许下一次按下 ---------------- */
  if ((s_key_active != 0U) && ((now - s_key_sample_t) >= 1U))
  {
    s_key_sample_t = now;

    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_SET)
    {
      s_key_low_cnt++;
      if (s_key_low_cnt >= KEY_DEBOUNCE_MS)
      {
        s_key_active  = 0U;
        s_key_low_cnt = 0U;
      }
    }
    else
    {
      s_key_low_cnt = 0U;
    }
  }

#if APP_DEMO_FIXED_DUTY
  /* 固定占空比测试时不做任何灯效更新 */
  return;
#else
  /* ---------------- 4. 按时间条件更新灯效（不阻塞） ---------------- */
  switch (g_app_mode)
  {
    case APP_MODE_STEADY:
      /* CCR1 由 App_EnterMode() 一次写成 800，这里不需要做任何事 */
      break;

    case APP_MODE_BLINK:
      if ((now - s_blink_last) >= BLINK_HALF_MS)      /* 每 500 ms 翻转一次 */
      {
        s_blink_last += BLINK_HALF_MS;
        s_blink_on = (uint8_t)(s_blink_on == 0U) ? 1U : 0U;
        App_ApplyBrightness((s_blink_on != 0U) ? APP_PWM_ARR_PLUS1 : 0U);
      }
      break;

    case APP_MODE_BREATH:
    {
      uint32_t elapsed = now - s_breath_last;

      /* 调试暂停等异常情况下时间会突然跳变，这里做个上限保护，避免一次补齐几百步 */
      if (elapsed > (10U * BREATH_STEP_MS))
      {
        s_breath_last = now;
        elapsed = 0U;
      }

      /* 用“累加时间基准 + while”代替 delay：即使主循环被短暂打断也不会积累误差 */
      while (elapsed >= BREATH_STEP_MS)
      {
        s_breath_last += BREATH_STEP_MS;
        elapsed       -= BREATH_STEP_MS;

        if (s_breath_dir > 0)                        /* 变亮：0 → 800 */
        {
          if ((uint32_t)s_ccr + BREATH_STEP_CCR >= APP_PWM_ARR_PLUS1)
          {
            s_ccr        = APP_PWM_ARR_PLUS1;
            s_breath_dir = -1;
          }
          else
          {
            s_ccr = (uint16_t)(s_ccr + BREATH_STEP_CCR);
          }
        }
        else                                         /* 变暗：800 → 0 */
        {
          if (s_ccr <= BREATH_STEP_CCR)
          {
            s_ccr        = 0U;
            s_breath_dir = 1;
          }
          else
          {
            s_ccr = (uint16_t)(s_ccr - BREATH_STEP_CCR);
          }
        }

        App_ApplyBrightness(s_ccr);
      }
      break;
    }

    default:
      break;
  }
#endif /* APP_DEMO_FIXED_DUTY */
}

/* ============================== HAL 回调 ============================== */
/* 全工程只保留一份同名回调，集中在这里，方便对照“谁在哪里干活”。 */

/**
  * @brief  EXTI 回调：只记一次候选事件，不做延时、不判模式
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == KEY1_Pin)      /* PE0 */
  {
    s_key_event = 1U;
  }
}

/**
  * @brief  定时器更新中断回调
  *   TIM6：累加 1 ms 应用节拍（TIM7 本版本未启动，不再需要软件 PWM 分支）
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    g_app_tick_ms++;
  }
}

/**
  * @brief  输入捕获回调：交替捕获上升沿/下降沿，算出周期、高电平时间与有效低电平占空比
  * @note   TIM3 计数器时基 = 84 MHz/(83+1) = 1 MHz，即 1 个计数 = 1 us。
  *         阶段 0 记上升沿 → 阶段 1 记下降沿（得到高电平时间）→ 阶段 2 记下一个上升沿（得到周期）。
  */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  uint32_t ts;
  uint32_t period;
  uint32_t high;

  if (htim->Instance != TIM3)
  {
    return;
  }

  ts = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

  switch (s_ic_stage)
  {
    case 0U:                                     /* 上升沿：周期起点 */
      s_ic_rise = ts;
      __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
      s_ic_stage = 1U;
      break;

    case 1U:                                     /* 下降沿：高电平结束 */
      s_ic_fall = ts;
      __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
      s_ic_stage = 2U;
      break;

    default:                                     /* 下一个上升沿：算一个完整周期 */
      period = (ts >= s_ic_rise) ? (ts - s_ic_rise) : (0x10000UL + ts - s_ic_rise);
      high   = (s_ic_fall >= s_ic_rise) ? (s_ic_fall - s_ic_rise)
                                        : (0x10000UL + s_ic_fall - s_ic_rise);

      if (period > 0U)
      {
        g_ic_period_us  = period;
        g_ic_high_us    = high;
        g_ic_freq_hz    = 1000000UL / period;
        g_ic_low_duty_permille = ((period - high) * 1000UL) / period;
        g_ic_capture_cnt++;
      }

      s_ic_rise  = ts;                           /* 本次上升沿作为下一组的起点 */
      __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
      s_ic_stage = 1U;
      break;
  }
}
