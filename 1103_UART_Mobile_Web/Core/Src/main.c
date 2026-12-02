/*
 * 实验6：USART串口校时 + DHT11温湿度监测
 * 主循环负责协议解析、LCD局部刷新和按键消抖；中断只负责收发缓冲、
 * TIM6软件时钟以及TIM7数码管扫描。这样DHT11等待不会阻塞其他功能。
 */
#include "main.h"
#include "gpio.h"
#include "fsmc.h"
#include "usart.h"
#include "tim.h"
#include "lcd.h"
#include "dht11.h"
#include <string.h>

/* 六位数码管位选与段选均为低电平有效；数码管使用FSMC NE3。 */
#define SEG_BASE       (0x68000000UL)
#define SEG_PORT       (*(volatile uint16_t *)SEG_BASE)
#define RX_QUEUE_SIZE  64U
#define TX_QUEUE_SIZE  128U
#define RX_QUEUE_MASK  (RX_QUEUE_SIZE - 1U)
#define TX_QUEUE_MASK  (TX_QUEUE_SIZE - 1U)
#define BUTTON_PERIOD  10U

/* 日期不自动进位：午夜仅将时分秒归零，日期和星期维持校时值。 */
typedef struct
{
  uint16_t year;
  uint8_t month, day, weekday;
  uint8_t hour, minute, second;
} ClockState;

static volatile ClockState g_clock = {2026U, 11U, 28U, 6U, 9U, 41U, 0U};
static volatile uint8_t g_clock_dirty = 1U;
static const uint8_t g_seg_code[11] = {0xC0,0xF9,0xA4,0xB0,0x99,0x92,
                                       0x82,0xF8,0x80,0x90,0xFF};
static const uint8_t g_seg_select[6] = {0xFE,0xFD,0xFB,0xF7,0xEF,0xDF};
static const char * const g_week_name[7] = {
  "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"
};

/* UART中断只写入接收队列；主循环取出字节组成固定7字节数据包。 */
static uint8_t g_rx_queue[RX_QUEUE_SIZE];
static volatile uint8_t g_rx_head = 0U, g_rx_tail = 0U;
static uint8_t g_uart_rx_byte;
static volatile uint32_t g_rx_queue_overflow = 0U;

/* 上行使用可读的行协议，发送队列仅由主循环写入。 */
static uint8_t g_tx_queue[TX_QUEUE_SIZE];
static volatile uint8_t g_tx_head = 0U, g_tx_tail = 0U;
static volatile uint32_t g_tx_queue_overflow = 0U;

static uint8_t g_packet[7];
static uint8_t g_packet_index = 0U;
static uint8_t g_display_digits[6];
static uint8_t g_scan_index = 0U;
static uint32_t g_button_poll_tick = 0U;
static uint8_t g_button_stable[3] = {1U,1U,1U};
static uint8_t g_button_candidate[3] = {1U,1U,1U};
static uint8_t g_button_same_count[3] = {0U,0U,0U};
static uint8_t g_dht_old_status = 0xFFU, g_dht_old_valid = 0xFFU;
static uint8_t g_dht_old_raw[5] = {0xFFU,0xFFU,0xFFU,0xFFU,0xFFU};
static uint32_t g_dht_reported_completed = 0U;
static uint32_t g_env_sequence = 0U;

void SystemClock_Config(void);
static void App_ButtonsInit(void);
static void App_ButtonTask(void);
static void App_UartTask(void);
static void App_PacketByte(uint8_t byte);
static uint8_t App_ValidatePacket(const uint8_t p[7], ClockState *result);
static uint8_t App_DaysInMonth(uint16_t year, uint8_t month);
static void App_UpdateClockDisplay(void);
static void App_UpdateEnvironmentDisplay(void);
static void App_SnapshotClock(ClockState *copy);
static void App_SetClock(const ClockState *value);
static void App_RenderStatic(void);
static void App_RenderDate(const ClockState *clock);
static void App_RenderTime(const ClockState *clock);
static void App_QueueByte(uint8_t value);
static void App_QueueText(const char *text);
static void App_ReportEnvironment(void);
static void App_QueueUnsigned(char *text, uint16_t *index, uint32_t value);

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_FSMC_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();

  App_ButtonsInit();
  LCD_Init();
  App_RenderStatic();
  App_UpdateClockDisplay();

  /* 两个定时器分别维持1秒软件时钟与1kHz数码管位扫描。 */
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7);
  /* DHT11驱动采用状态机和边沿中断；上电后先等待超过2秒。 */
  DHT11_Init();
  HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1U);

  while (1)
  {
    App_UartTask();          /* 解析校时字节；上行消息由发送队列异步排出 */
    DHT11_Task();            /* 状态机每次只做短操作，不忙等传感器 */
    App_ButtonTask();        /* 主循环中轮询消抖，按键不放进高频中断 */
    App_UpdateClockDisplay();
    App_UpdateEnvironmentDisplay();
    App_ReportEnvironment();
  }
}

/* HSE=8MHz，SYSCLK=168MHz，APB1=42MHz，APB1定时器时钟为84MHz。 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 4; osc.PLL.PLLN = 168; osc.PLL.PLLP = RCC_PLLP_DIV2; osc.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;
  clk.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

/* PE0/PE1/PE2为低电平按下，分别增加小时、分钟和秒。 */
static void App_ButtonsInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOE_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &gpio);
}

static void App_ButtonTask(void)
{
  static const uint16_t pins[3] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2};
  uint32_t now = HAL_GetTick();
  uint8_t i;
  if ((uint32_t)(now - g_button_poll_tick) < BUTTON_PERIOD) return;
  g_button_poll_tick = now;
  for (i = 0U; i < 3U; ++i)
  {
    uint8_t sample = (HAL_GPIO_ReadPin(GPIOE, pins[i]) == GPIO_PIN_SET) ? 1U : 0U;
    if (sample == g_button_candidate[i])
    {
      if (g_button_same_count[i] < 3U) ++g_button_same_count[i];
    }
    else
    {
      g_button_candidate[i] = sample;
      g_button_same_count[i] = 0U;
    }
    if ((g_button_same_count[i] >= 3U) && (g_button_stable[i] != sample))
    {
      g_button_stable[i] = sample;
      if (sample == 0U)
      {
        ClockState value;
        App_SnapshotClock(&value);
        if (i == 0U) value.hour = (uint8_t)((value.hour + 1U) % 24U);
        else if (i == 1U) value.minute = (uint8_t)((value.minute + 1U) % 60U);
        else value.second = (uint8_t)((value.second + 1U) % 60U);
        App_SetClock(&value);
      }
    }
  }
}

/* 对每月天数做日历范围检查；基础任务采用公历闰年规则验证日期。 */
static uint8_t App_DaysInMonth(uint16_t year, uint8_t month)
{
  static const uint8_t days[12] = {31U,28U,31U,30U,31U,30U,31U,31U,30U,31U,30U,31U};
  if (month < 1U || month > 12U) return 0U;
  if (month == 2U && (((year % 4U) == 0U && (year % 100U) != 0U) || ((year % 400U) == 0U))) return 29U;
  return days[month - 1U];
}

/* 七字节格式：年(相对2000)、月、日、星期(周一=1)、时、分、秒。 */
static uint8_t App_ValidatePacket(const uint8_t p[7], ClockState *result)
{
  uint16_t year = (uint16_t)(2000U + p[0]);
  if (p[0] > 99U || p[1] < 1U || p[1] > 12U) return 0U;
  if (p[2] < 1U || p[2] > App_DaysInMonth(year, p[1])) return 0U;
  if (p[3] < 1U || p[3] > 7U || p[4] > 23U || p[5] > 59U || p[6] > 59U) return 0U;
  result->year = year; result->month = p[1]; result->day = p[2]; result->weekday = p[3];
  result->hour = p[4]; result->minute = p[5]; result->second = p[6];
  return 1U;
}

static void App_PacketByte(uint8_t byte)
{
  ClockState incoming;
  /* 0xFF不可能是合法“相对2000年”（仅0--99），因此可作无帧头协议的
     明确重同步探测字节。上位机总是在校时前发送它，再连续发送7字节。 */
  if (byte == 0xFFU)
  {
    g_packet_index = 0U;
    App_QueueText("ACK,SYNC\n");
    return;
  }
  g_packet[g_packet_index++] = byte;
  if (g_packet_index == 7U)
  {
    g_packet_index = 0U;
    if (App_ValidatePacket(g_packet, &incoming))
    {
      App_SetClock(&incoming);
      App_QueueText("TIME,OK\n");
    }
    else App_QueueText("TIME,REJECT\n");
  }
}

static void App_QueueByte(uint8_t value)
{
  uint8_t next = (uint8_t)((g_tx_head + 1U) & TX_QUEUE_MASK);
  if (next != g_tx_tail)
  {
    g_tx_queue[g_tx_head] = value;
    __DMB();
    g_tx_head = next;
  }
  else ++g_tx_queue_overflow;
}

static void App_QueueText(const char *text)
{
  while (*text != '\0') App_QueueByte((uint8_t)*text++);
}

static void App_UartTask(void)
{
  /* 先排空接收队列，避免显示更新期间串口中断积压。 */
  while (g_rx_tail != g_rx_head)
  {
    uint8_t value = g_rx_queue[g_rx_tail];
    g_rx_tail = (uint8_t)((g_rx_tail + 1U) & RX_QUEUE_MASK);
    App_PacketByte(value);
  }
  if (g_tx_tail != g_tx_head)
  {
    uint8_t value = g_tx_queue[g_tx_tail];
    if (HAL_UART_Transmit(&huart1, &value, 1U, 2U) == HAL_OK)
      g_tx_tail = (uint8_t)((g_tx_tail + 1U) & TX_QUEUE_MASK);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance == USART1)
  {
    uint8_t next = (uint8_t)((g_rx_head + 1U) & RX_QUEUE_MASK);
    if (next != g_rx_tail)
    {
      g_rx_queue[g_rx_head] = g_uart_rx_byte;
      __DMB();
      g_rx_head = next;
    }
    else ++g_rx_queue_overflow;
    (void)HAL_UART_Receive_IT(uart, &g_uart_rx_byte, 1U); /* 继续接收下一个字节 */
  }
}

/* 将无符号数附加到ASCII行；不用printf以免引入浮点格式化和半主机依赖。 */
static void App_QueueUnsigned(char *text, uint16_t *index, uint32_t value)
{
  char reverse[10];
  uint8_t count = 0U;
  do { reverse[count++] = (char)('0' + (value % 10U)); value /= 10U; } while (value != 0U);
  while (count != 0U) text[(*index)++] = reverse[--count];
}

/* 每个DHT11事务只上报一次：成功为ENV，失败为ERR。失败时DHT驱动仍保留
   上次有效值；上位机据此保持数值但显示故障，且不会把ERR当成新鲜样本。 */
static void App_ReportEnvironment(void)
{
  uint32_t completed;
  uint8_t status, valid, raw[5], i;
  char line[64];
  uint16_t n = 0U;
  __disable_irq();
  completed = dht11.completed;
  status = dht11.status;
  valid = dht11.valid;
  for (i = 0U; i < 5U; ++i) raw[i] = dht11.raw[i];
  __enable_irq();
  if (completed == g_dht_reported_completed) return;
  g_dht_reported_completed = completed;

  if (status == 0U && valid != 0U)
  {
    line[n++] = 'E'; line[n++] = 'N'; line[n++] = 'V'; line[n++] = ',';
    App_QueueUnsigned(line, &n, ++g_env_sequence); line[n++] = ',';
    App_QueueUnsigned(line, &n, raw[2]); line[n++] = '.';
    App_QueueUnsigned(line, &n, raw[3]); line[n++] = ',';
    App_QueueUnsigned(line, &n, raw[0]); line[n++] = '.';
    App_QueueUnsigned(line, &n, raw[1]); line[n++] = ',';
    line[n++] = 'O'; line[n++] = 'K'; line[n++] = '\n'; line[n] = '\0';
  }
  else
  {
    const char *reason = (status == 2U) ? "DHT_PULSE" :
                         (status == 3U) ? "DHT_CHECKSUM" : "DHT_TIMEOUT";
    line[n++] = 'E'; line[n++] = 'R'; line[n++] = 'R'; line[n++] = ',';
    while (*reason != '\0') line[n++] = *reason++;
    line[n++] = ','; App_QueueUnsigned(line, &n, g_env_sequence);
    line[n++] = '\n'; line[n] = '\0';
  }
  App_QueueText(line);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(uart);
    (void)HAL_UART_Receive_IT(uart, &g_uart_rx_byte, 1U);
  }
}

/* USART ISR仅把每字节应答放入队列；串口发送由主循环短暂阻塞完成。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM6)
  {
    if (++g_clock.second >= 60U)
    {
      g_clock.second = 0U;
      if (++g_clock.minute >= 60U)
      {
        g_clock.minute = 0U;
        if (++g_clock.hour >= 24U) g_clock.hour = 0U;
      }
    }
    g_clock_dirty = 1U;
  }
  else if (timer->Instance == TIM7)
  {
    uint8_t digit = g_display_digits[g_scan_index];
    uint8_t seg = g_seg_code[digit];
    if (g_scan_index == 1U || g_scan_index == 3U) seg &= 0x7FU;
    SEG_PORT = (uint16_t)(((uint16_t)g_seg_select[g_scan_index] << 8) | seg);
    g_scan_index = (uint8_t)((g_scan_index + 1U) % 6U);
  }
}

static void App_SnapshotClock(ClockState *copy)
{
  __disable_irq();
  copy->year = g_clock.year; copy->month = g_clock.month; copy->day = g_clock.day;
  copy->weekday = g_clock.weekday; copy->hour = g_clock.hour;
  copy->minute = g_clock.minute; copy->second = g_clock.second;
  __enable_irq();
}

static void App_SetClock(const ClockState *value)
{
  __disable_irq();
  g_clock.year = value->year; g_clock.month = value->month; g_clock.day = value->day;
  g_clock.weekday = value->weekday; g_clock.hour = value->hour;
  g_clock.minute = value->minute; g_clock.second = value->second;
  g_clock_dirty = 1U;
  __enable_irq();
}

static void App_RenderStatic(void)
{
  LCD_Fill(0U, 0U, 319U, 119U, WHITE);
  LCD_Fill(0U, 120U, 319U, 239U, BLUE);
  /* 与实验要求的效果图一致：上半白底时钟，下半蓝底环境信息。 */
  LCD_ShowString(52U, 12U, (const uint8_t *)"USART Clock + DHT11 Monitor", GRAYBLUE, WHITE, 16U, 0U);
  LCD_ShowString(24U, 135U, (const uint8_t *)"Temp:", WHITE, BLUE, 32U, 0U);
  LCD_ShowString(24U, 178U, (const uint8_t *)"Humi:", WHITE, BLUE, 32U, 0U);
  LCD_ShowString(24U, 218U, (const uint8_t *)"DHT11:", WHITE, BLUE, 16U, 0U);
}

/* 小型十进制格式化函数，不依赖printf浮点/半主机库。 */
static void App_WriteTwoDigits(char *dst, uint8_t value)
{
  dst[0] = (char)('0' + (value / 10U));
  dst[1] = (char)('0' + (value % 10U));
}

/* 将0—255的无符号数写到字符串中，返回写入的字符数。 */
static uint8_t App_AppendByte(char *dst, uint8_t value)
{
  uint8_t count = 0U;
  if (value >= 100U) dst[count++] = (char)('0' + (value / 100U));
  if (value >= 10U) dst[count++] = (char)('0' + ((value / 10U) % 10U));
  dst[count++] = (char)('0' + (value % 10U));
  return count;
}

static void App_RenderTime(const ClockState *clock)
{
  char text[9];
  App_WriteTwoDigits(&text[0], clock->hour);
  text[2] = ':';
  App_WriteTwoDigits(&text[3], clock->minute);
  text[5] = ':';
  App_WriteTwoDigits(&text[6], clock->second);
  text[8] = '\0';
  /* 绿色框中的红色大号软件时钟，便于与六位数码管比对。 */
  LCD_Fill(76U, 37U, 244U, 78U, GREEN);
  LCD_ShowString(92U, 42U, (const uint8_t *)text, RED, GREEN, 32U, 0U);
}

static void App_RenderDate(const ClockState *clock)
{
  char text[32];
  uint16_t width, x;
  const char *week = g_week_name[clock->weekday - 1U];
  text[0] = (char)('0' + (clock->year / 1000U));
  text[1] = (char)('0' + ((clock->year / 100U) % 10U));
  text[2] = (char)('0' + ((clock->year / 10U) % 10U));
  text[3] = (char)('0' + (clock->year % 10U));
  text[4] = '-';
  App_WriteTwoDigits(&text[5], clock->month);
  text[7] = '-';
  App_WriteTwoDigits(&text[8], clock->day);
  text[10] = ' ';
  text[11] = ' ';
  (void)strcpy(&text[12], week);
  width = (uint16_t)(strlen(text) * 8U); /* 16像素字体的字符宽度为8像素 */
  x = (width < 320U) ? (uint16_t)((320U - width) / 2U) : 0U;
  LCD_Fill(0U, 88U, 319U, 111U, WHITE); /* 清整行，星期变短时清掉旧字 */
  LCD_ShowString(x, 91U, (const uint8_t *)text, GRAYBLUE, WHITE, 16U, 0U);
}

static void App_UpdateClockDisplay(void)
{
  ClockState copy;
  if (g_clock_dirty == 0U) return;
  __disable_irq();
  g_clock_dirty = 0U;
  copy.year = g_clock.year; copy.month = g_clock.month; copy.day = g_clock.day;
  copy.weekday = g_clock.weekday; copy.hour = g_clock.hour;
  copy.minute = g_clock.minute; copy.second = g_clock.second;
  __enable_irq();
  __disable_irq();
  g_display_digits[0] = (uint8_t)(copy.hour / 10U);
  g_display_digits[1] = (uint8_t)(copy.hour % 10U);
  g_display_digits[2] = (uint8_t)(copy.minute / 10U);
  g_display_digits[3] = (uint8_t)(copy.minute % 10U);
  g_display_digits[4] = (uint8_t)(copy.second / 10U);
  g_display_digits[5] = (uint8_t)(copy.second % 10U);
  __enable_irq();
  App_RenderTime(&copy);
  App_RenderDate(&copy);
}

static void App_UpdateEnvironmentDisplay(void)
{
  uint8_t raw[5], status, valid, i;
  char line[32];
  __disable_irq();
  status = dht11.status;
  valid = dht11.valid;
  for (i = 0U; i < 5U; ++i) raw[i] = dht11.raw[i];
  __enable_irq();
  if (status == g_dht_old_status && valid == g_dht_old_valid &&
      memcmp(raw, g_dht_old_raw, 5U) == 0) return;
  g_dht_old_status = status; g_dht_old_valid = valid;
  memcpy(g_dht_old_raw, raw, 5U);

  LCD_Fill(120U, 135U, 319U, 166U, BLUE);
  LCD_Fill(120U, 178U, 319U, 209U, BLUE);
  LCD_Fill(86U, 216U, 319U, 238U, BLUE);
  if (valid != 0U)
  {
    /* DHT11格式是湿度整数/小数、温度整数/小数、校验和。 */
    uint8_t n = App_AppendByte(line, raw[2]);
    line[n++] = '.';
    n = (uint8_t)(n + App_AppendByte(&line[n], raw[3]));
    line[n++] = ' '; line[n++] = 'C'; line[n] = '\0';
    LCD_ShowString(120U, 135U, (const uint8_t *)line, WHITE, BLUE, 32U, 0U);
    n = App_AppendByte(line, raw[0]);
    line[n++] = '.';
    n = (uint8_t)(n + App_AppendByte(&line[n], raw[1]));
    line[n++] = ' '; line[n++] = '%'; line[n++] = 'R'; line[n++] = 'H'; line[n] = '\0';
    LCD_ShowString(120U, 178U, (const uint8_t *)line, WHITE, BLUE, 32U, 0U);
  }
  else
  {
    LCD_ShowString(120U, 135U, (const uint8_t *)"--.- C", WHITE, BLUE, 32U, 0U);
    LCD_ShowString(120U, 178U, (const uint8_t *)"--.- %RH", WHITE, BLUE, 32U, 0U);
  }
  if (status == 0U && valid != 0U)
    LCD_ShowString(88U, 218U, (const uint8_t *)"OK", WHITE, BLUE, 16U, 0U);
  else if (valid != 0U)
    LCD_ShowString(88U, 218U, (const uint8_t *)"ERROR - last value kept", WHITE, BLUE, 16U, 0U);
  else if (status == 1U)
    LCD_ShowString(88U, 218U, (const uint8_t *)"WAITING", WHITE, BLUE, 16U, 0U);
  else
    LCD_ShowString(88U, 218U, (const uint8_t *)"ERROR - no valid data", WHITE, BLUE, 16U, 0U);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (pin == GPIO_PIN_13) DHT11_EdgeIRQ();
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}



