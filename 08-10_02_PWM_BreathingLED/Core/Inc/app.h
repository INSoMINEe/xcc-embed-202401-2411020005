/**
  ******************************************************************************
  * @file    app.h
  * @brief   呼吸灯应用层接口
  ******************************************************************************
  * 星火 STM32F407ZET6 开发板硬件对应关系：
  *   L7      : PF6        TIM10_CH1 硬件 PWM（AF3），**本实验唯一参与灯效的灯**
  *   L8      : PF7        TIM11_CH1 硬件 PWM（AF3），CCR 恒为 0 → 输出恒高 → 保持熄灭
  *   L1 ~ L6 : PF0 ~ PF5  普通 GPIO 输出高电平 → 保持熄灭
  *   K1      : PE0        下降沿外部中断（只记事件）+ 主循环 1 ms 采样消抖
  *   PA6     : TIM3_CH1   输入捕获，杜邦线把 PF6 的输出接过来，测 PWM 周期与占空比
  *
  * 说明：按任务书要求，灯效只作用在 L7 一个灯上。其余 7 个灯在初始化阶段就被置为
  *       熄灭状态，全程不再改动；TIM7 软件 PWM 载波也不再启动（保留配置但未使用）。
  ******************************************************************************
  */

#ifndef __APP_H__
#define __APP_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ============================ 版本 / 实验开关 ============================ */

/* 呼吸速度版本：0 = 基础版（完整周期约 2 s）；1 = 改速验证版（完整周期约 4 s）
 * 两种设置的区别只有 BREATH_STEP_MS 一个参数（见 app.c），PWM 频率与 CCR 范围不变。 */
#define APP_BREATH_4S_VERSION     0

/* 任务1「固定占空比调光」测试开关：
 * 置 1 后程序不再运行灯效逻辑，CCR1 固定为 APP_FIXED_CCR，便于逐档观察亮度。
 * 测完把这里改回 0，恢复三种灯效的综合程序。 */
#define APP_DEMO_FIXED_DUTY       0
#define APP_FIXED_CCR             200U     /* 依次可改 0 / 200 / 400 / 800 */

/* ================================ 常量 ================================== */

#define APP_PWM_ARR_PLUS1         800U     /* TIM10 的 ARR+1，即 CCR 满量程 */

/* 三种灯效的模式编号，顺序即按键切换顺序 */
typedef enum
{
  APP_MODE_STEADY = 0,      /* 常亮 */
  APP_MODE_BLINK  = 1,      /* 闪烁 */
  APP_MODE_BREATH = 2       /* 呼吸 */
} AppMode_t;

/* ============================== 对外接口 ================================ */

/* 应用初始化：启动 TIM6 节拍、TIM7 软件 PWM 载波，并进入默认模式（常亮） */
void App_Init(void);

/* 应用主循环任务：取按键事件 → 1 ms 采样消抖 → 切换模式 → 按时间条件更新 CCR1 */
void App_Process(void);

/* ============================== 对外变量 ================================ */

/* 由 TIM6 更新中断累加的 1 ms 应用节拍（volatile：中断写、主循环读） */
extern volatile uint32_t g_app_tick_ms;

/* 当前生效的模式编号（0 常亮 / 1 闪烁 / 2 呼吸），可在 Keil Watch 窗口观察 */
extern volatile uint8_t  g_app_mode;

/* 当前 CCR1 值（0 ~ 800），可在 Keil Watch 窗口观察 */
extern volatile uint16_t g_app_ccr;

/* ---- TIM3_CH1 输入捕获测量结果（把 PF6 用杜邦线接到 PA6 后才有意义） ---- */
extern volatile uint32_t g_ic_period_us;        /* 实测 PWM 周期，单位 us        */
extern volatile uint32_t g_ic_high_us;          /* 实测高电平时间，单位 us       */
extern volatile uint32_t g_ic_freq_hz;          /* 实测 PWM 频率，单位 Hz        */
extern volatile uint32_t g_ic_low_duty_permille;/* 实测“有效低电平”占空比，千分比 */
extern volatile uint32_t g_ic_capture_cnt;      /* 已完成的捕获组数（判断是否在跳）*/

#ifdef __cplusplus
}
#endif

#endif /* __APP_H__ */
