# ESP32-S3 固件（待建）

这一层负责「小跑」的大脑：

- 手机 BLE 指令 → `MOVE / HEAD / MODE` → STM32
- STM32 的 `STATUS / EVENT` → 手机
- OLED 表情、蜂鸣器、RGB、触摸
- 情绪系统（心情 / 精力 / 电量）

## 与 STM32 的接口

| ESP32 | STM32 |
|---|---|
| GPIO17（TX） | PA10（USART1 RX） |
| GPIO18（RX） | PA9（USART1 TX） |
| GND | GND |
| 5V | 5V 轨 |

串口参数：`115200 8N1`，帧格式见 `stm32/protocol/protocol.h`，两边共用同一份。

## 详细安排

见 `stm32/docs/08-B侧详细安排.html`。
