/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "gpio.h"
#include "fsmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* 直接对一个绝对地址做 16 位读写的宏：
 * volatile 保证编译器不会把访问优化掉或缓存到寄存器——
 * 每次 读/写 都必须真实地出现在 FSMC 总线上（存储器映射 I/O）。 */
#define PORT16(addr)   (*(volatile uint16_t *)(addr))
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t lab_hclk;   /* 断点查看，应为 168000000 */
volatile uint16_t lab_id;     /* 第三关拼 ILI9341 ID = 0x9341 时使用 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ---------------- FSMC 地址空间（第一关） ----------------
 * NE3 数码管：0x68000000
 * NE4 LCD   ：0x6C000000
 *
 * LCD 的 RS 接在 FSMC_A6 上。FSMC 数据宽度为 16 位时，
 * 地址引脚 A[n] 对应 CPU 字节地址（HADDR）的 bit[n+1]，
 * 所以 A6 由字节地址 bit7 决定：
 *   bit7=0 -> A6=0 -> RS=0 -> 写命令   （0x6C000000~0x6C00007F）
 *   bit7=1 -> A6=1 -> RS=1 -> 写参数/像素（0x6C000080~0x6C0000FF）
 * 作者的命令端口 0x6C00007E 中 0x7E=0111_1110B，bit7=0，
 * 与这里算出的 0x6C000000 一样使 A6 保持为低，二者等效。
 * ------------------------------------------------------ */
#define SEG_BASE       0x68000000UL           /* NE3：数码管锁存器 */
#define LCD_BASE       0x6C000000UL           /* NE4：LCD */
#define LCD_CMD_ADDR   (LCD_BASE)             /* A6=0，RS=0，命令口 */
#define LCD_DATA_ADDR  (LCD_BASE + 0x80UL)    /* A6=1，RS=1，数据口 */

/* 写一次半字到 NE3：位选<<8 | 段码，锁存器（U4/U5）随后更新 */
static void seg_write(uint16_t word)
{
  PORT16(SEG_BASE) = word;
}

/* RS=0：向 LCD 发送一个 8 位命令 */
static void cmd(uint8_t c)
{
  PORT16(LCD_CMD_ADDR) = c;
}

/* RS=1：向 LCD 发送一个 8 位参数或一个 16 位 RGB565 像素 */
static void data(uint16_t d)
{
  PORT16(LCD_DATA_ADDR) = d;
}

/* RS=1：从数据口读一个半字，取低 8 位（读 ID/寄存器用） */
static uint8_t read8(void)
{
  return (uint8_t)(PORT16(LCD_DATA_ADDR) & 0xFFU);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FSMC_Init();
  /* USER CODE BEGIN 2 */
  /* 第一关：确认系统时钟真的跑在 168 MHz（断点/Watch 查看 lab_hclk）。
   * 只观察 RAM 变量，避免调试器经 FSMC 去读 LCD 数据口。 */
  lab_hclk = HAL_RCC_GetHCLKFreq();

  /* 第一关只定义驱动函数并在断点处验证，主循环保持为空。
   * seg_write/cmd/data/read8 将在第二、三关起逐关调用。 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
