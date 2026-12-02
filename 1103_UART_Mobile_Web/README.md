# STM32F407ZET6 DHT11 Web Gateway（CubeMX + Keil5）

这是以前一实验 `Lab6_TimeDHT` 为基础升级的本实验工程：原 LCD 日期时间、DHT11、TIM6 1 Hz 软件时钟、TIM7 1 kHz 数码管扫描和 PE0/PE1/PE2 调时均保留；USART1 通过板载 USB 串口桥连接 Windows。电脑运行 `host_gateway.py`，手机浏览器只访问电脑，开发板不需要 Wi-Fi 或 ESP。

## 工程与硬件配置

- CubeMX 文件：[Lab6_TimeDHT.ioc](Lab6_TimeDHT.ioc)；Keil 工程：[MDK-ARM/Lab6_TimeDHT.uvprojx](MDK-ARM/Lab6_TimeDHT.uvprojx)。
- MCU：STM32F407ZET6；HSE 8 MHz，SYSCLK 168 MHz，APB1 定时器时钟 84 MHz。
- TIM6：PSC=8399、ARR=9999，1 Hz；TIM7：PSC=8399、ARR=9，1 kHz。
- USART1：PA9/PA10、115200 8N1、无流控、开启中断。SWD（PA13/PA14）只用于下载，与运行串口分离。
- DHT11：PC13 动态开漏单总线。首次和每次事务后至少等待 2.1 秒；失败不覆盖上次有效温湿度。
- Keil：选择 ARM Compiler 6、C99/C11、MicroLIB，Flash `0x08000000, 0x80000`，SRAM `0x20000000, 0x20000`，定义 `USE_HAL_DRIVER,STM32F407xx`。只使用 `startup_stm32f407xx.s`，不要混入 GCC startup/syscalls。

CubeMX 重新生成前请备份 `Core`，并保留用户代码；生成后检查 USART1 和 TIM6/TIM7 的 NVIC 入口没有重复定义。

## 业务协议

串口上行是 ASCII 行（LF 结尾），由电脑完整按行解析，而不是旧版“每收一个字节就回一个二进制计数 ACK”。

| 方向 | 消息 | 含义 |
| --- | --- | --- |
| 板→电脑 | `ENV,序号,温度,湿度,OK\n` | 成功采样，例如 `ENV,12,25.00,60.00,OK` |
| 板→电脑 | `ERR,DHT_TIMEOUT,序号\n` | DHT 脉冲/校验/超时失败；旧有效值仍在 LCD 和电脑缓存中，但网页标错 |
| 板→电脑 | `ACK,SYNC\n` | 收到校时前的重同步探测字节 |
| 板→电脑 | `TIME,OK\n` 或 `TIME,REJECT\n` | 七字节日期合法性检查后的校时结果 |
| 电脑→板 | `FF YY MM DD WD HH MM SS` | `FF` 先清除组包边界，后面恰好 7 个原始字节；不附加 CR/LF |

不能继续按旧版固定读取 7 个二进制 ACK：现在上行有长度不同的文本 `ENV/ERR/ACK/TIME`，而且文本可能和采样消息交错；固定读字节会截断一条或吞掉下一条的开头。网关因而持续读串口、按 LF 缓冲并分类解析。

`0xFF` 被选为同步标记，因为年偏移字段的合法范围是 `0..99`，所以它不会和合法日期混淆；`0x00` 却是 2000 年，不能安全作为标记。可运行 `python host_gateway.py --self-test`，它会确定性验证 ENV/ERR/ACK/TIME 解析，以及在前置 1—6 个 `0x00` 错位后由 `0xFF` 恢复 7 字节边界。

## 上位机运行

安装一次依赖：

```powershell
py -m pip install pyserial
cd D:\STM32CubeMXX\myproject\Lab6_TimeDHT
py .\host_gateway.py COM3
```

将 `COM3` 改成设备管理器中板载 USB 串口桥实际端口；运行网关前关闭串口助手。网关只在后台打开一次设备、断线后每秒尝试重连同一 COM 号，端口名变化则停止后以新端口重启。HTTP 每秒读取 RAM 缓存，不会重新采样或重开串口；历史仅保留最近 180 个有效 ENV，程序重启即清空。

主页面/API 为 `http://电脑IPv4:8765`，可选 JSON-only API 为 `http://电脑IPv4:8766/api/state`。在 Windows 防火墙提示时允许“专用网络”；也可在管理员 PowerShell 建立仅当前实验端口的入站规则。先用 `ipconfig` 找到当前热点/无线网卡的 IPv4（不是 `127.0.0.1`），手机与电脑接入同一热点后访问 `http://该IPv4:8765`。

网页的“校时”按钮以电脑本地日期时间发送 `FF + 7字节`。`POST /api/time` 返回 **HTTP 202 只表示已写入串口、正在等待**；只有稍后收到 `TIME,OK` 才显示成功。若板端拒绝完整非法日期，显示 `TIME,REJECT`，原时钟不改变。也可做单次检查：

```powershell
py .\pc_set_time.py COM3
```

## 状态与端口说明

- `NORMAL`：有 7 秒以内的有效 `ENV`，且未收到后续传感器错误。
- `SENSOR_ERROR`：收到 `ERR`；旧温湿度保留，但不能显示“正常”。
- `STALE`：超过 7 秒没有有效 `ENV`；数值可显示为上次值但状态过期。
- `DISCONNECTED`：串口打开或读取失败；绝不伪造“正常”。
- `9000` 不属于本基础版链路，保留给课程中若使用 ESP/TCP 转发的独立服务，不能当作本项目串口或网页端口。
- `8765` 是本项目手机网页和主 HTTP API；`8766` 是同一台电脑可选的只读 JSON API。两者均由电脑进程监听。
- 本方案不使用 ESP，故没有 ESP IP。若扩展为 ESP 热点，ESP 的 IP 是热点网关地址；本实验手机访问的是电脑“连接该热点的网卡 IPv4:8765”。`127.0.0.1` 只代表当前电脑，手机绝不能用它访问。

## 实板验收记录模板

软件自测（`--self-test`）只能证明协议逻辑，**不能替代真实 DHT11、USB、热点验收**。提交报告按 T1—T10 填写输入、预期、实际、截图/视频证据和通过状态；没有条件实测的项目写“未实测”。建议顺序：本地 LCD/按键 → 串口 ENV → 本机网页 → 手机网页 → TIME 确认 → 测试副本注入 DHT 失败 → 停止有效消息超过 7 秒 → 拔插 USB 恢复。

基础版没有 RTC：复位恢复初值，日期不会在午夜自动跨日，断电不保持；重新复位后需再次校时。网页“电脑接收时间”是网关收到 ENV 的时间，和 LCD 的 TIM6 软件时钟不是同一个时间源。
