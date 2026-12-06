# ESP32-S3 转接板

适配实物：**ESP32-S3-DevKitC-1 v1.1，N8R8，70 × 25.6 mm，两排各 22 针**。

## 为什么单独做一块

主控载板是 90 × 70 mm，已经放了 STM32 蓝板、TB6612、MP1584、
AMS1117 和 13 个外设接口。把 70 mm 长的 ESP32 开发板直接叠在主板上，
会挤压天线净空、挡住双 USB 口，而且没有足够的安装和拔插空间。

因此 ESP32-S3 做成独立的 90 × 45 mm 转接板：

- 两块板之间只用一根 4 芯线连接：`5V / GND / UART`
- ESP32 的 UART 和 USB 两个接口都留在板边，可随时插拔调试
- 天线端朝车头，板前保留净空
- 转接板四角有 M3 安装孔，孔距 `82 × 37 mm`

## 板载接口

| 接口 | 芯数 | 引脚顺序 |
|---|---:|---|
| `J_STM` 接主控板 `J13` | 4 | 5V / GND / ESP32-RX / ESP32-TX |
| `J_OLED` OLED | 4 | 3V3E / GND / GPIO41-SDA / GPIO42-SCL |
| `J_BUZZ` 蜂鸣器 | 3 | 3V3E / GPIO21 / GND |
| `J_TOUCH` 触摸电极 | 2 | GPIO1 / GND |

`J_STM` 与主控板 `J13` 对接时必须交叉 UART：

| 转接板 J_STM | 主控板 J13 | ESP32-S3 |
|---:|---:|---|
| 1 | 1 `V5` | 5V |
| 2 | 2 `GND` | GND |
| 3 | 3 `TX1` | GPIO18 / RX |
| 4 | 4 `RX1` | GPIO17 / TX |

## ESP32 插座脚序

天线朝左、USB 朝右。两排插座的 1 脚都在靠近天线的一端，
`J_ESP1` 是靠上的一排，`J_ESP2` 是靠下的一排。

### J_ESP1（上排）

| 脚 | 名称 | 脚 | 名称 |
|---:|---|---:|---|
| 1 | 3V3 | 12 | GPIO8 |
| 2 | 3V3 | 13 | GPIO3 |
| 3 | EN/RST | 14 | GPIO46 |
| 4 | GPIO4 | 15 | GPIO9 |
| 5 | GPIO5 | 16 | GPIO10 |
| 6 | GPIO6 | 17 | GPIO11 |
| 7 | GPIO7 | 18 | GPIO12 |
| 8 | GPIO15 | 19 | GPIO13 |
| 9 | GPIO16 | 20 | GPIO14 |
| 10 | GPIO17 / TX | 21 | 5V |
| 11 | GPIO18 / RX | 22 | GND |

### J_ESP2（下排）

| 脚 | 名称 | 脚 | 名称 |
|---:|---|---:|---|
| 1 | GND | 12 | GPIO36 |
| 2 | GPIO43 / U0TX | 13 | GPIO35 |
| 3 | GPIO44 / U0RX | 14 | GPIO0 |
| 4 | GPIO1 / TOUCH | 15 | GPIO45 |
| 5 | GPIO2 | 16 | GPIO48 |
| 6 | GPIO42 / SCL | 17 | GPIO47 |
| 7 | GPIO41 / SDA | 18 | GPIO21 / BUZZ |
| 8 | GPIO40 | 19 | GPIO20 / USB D+ |
| 9 | GPIO39 | 20 | GPIO19 / USB D− |
| 10 | GPIO38 / RGB | 21 | GND |
| 11 | GPIO37 | 22 | GND |

## 焊接

1. 先焊 `J_STM`、`J_OLED`、`J_BUZZ`、`J_TOUCH` 四个排针。
2. 再焊两排 `1×22` 排母，保持排距 **22.86 mm**。
3. 排母 1 脚必须靠近天线端，不能把开发板方向装反。
4. 插上 ESP32 后检查双 USB、BOOT 和 RESET 都能正常操作。
5. 天线前方不要放电池、金属件或大面积走线。

## 当前状态

- 元件封装、焊盘和网络名称已建立
- KiCad DRC：**0 条违规**
- 铜箔走线尚未绘制，导入嘉立创 EDA 后需要自动布线或手工布线

