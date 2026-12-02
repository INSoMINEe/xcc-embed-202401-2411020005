#ifndef DHT11_H
#define DHT11_H
#include "main.h"

/* 状态码：0成功，1等待/尚未完成首次采样，2脉冲异常，3校验和错误，4通信超时。 */
typedef struct
{
  uint32_t attempts;       /* 已发起的读取次数 */
  uint32_t successes;      /* 校验通过次数 */
  uint32_t failures;       /* 超时、脉冲异常或校验和失败次数 */
  uint32_t completed;      /* 已完成的读取次数（成功或失败），供上层上报一次结果 */
  uint8_t raw[5];          /* DHT11原始5字节：湿度整数/小数、温度整数/小数、校验和 */
  uint8_t valid;           /* 曾否读取到有效数据；失败后仍保留旧读数 */
  uint8_t status;          /* 最近一次读取状态 */
} DHT11_State;

extern volatile DHT11_State dht11;
void DHT11_Init(void);
void DHT11_Task(void);
void DHT11_EdgeIRQ(void);
#endif
