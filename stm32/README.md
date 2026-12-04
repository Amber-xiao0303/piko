# 小跑 A 侧固件（STM32F103C8）

依据《小跑 · STM32 工作摘录》整理的可编译工程。

## 目录

```
小跑/
├── 小跑.uvprojx          Keil 工程
├── User/
│   └── main.c            10 ms 非阻塞调度主循环
├── protocol/
│   ├── protocol.h        STM32 / ESP32 共用协议
│   └── protocol.c        组帧、解析、CRC8
├── app/
│   ├── robot_config.h    全部引脚、阈值、限速、机械参数
│   ├── robot.h           整车共享状态
│   ├── control.c/h       速度环 PID + 目标斜坡 + 电压补偿
│   ├── kinematics.c/h    差速轮运动学
│   ├── safety.c/h        急停 / 防跌落 / 低压 / 被拿起 / 断联
│   └── mode.c/h          待机 / 遥控 / 跟随 / 循迹 / 巡逻
├── bsp/
│   ├── bsp.h             硬件抽象接口
│   └── bsp_spl.c         STM32 标准外设库实现
├── start/                STM32F1 器件文件 + SPL + CMSIS
└── docs/
    ├── 01-引脚与接线.md
    ├── 02-通信协议.md
    ├── 03-调参记录.md
    ├── 04-电机接线.md     ← 电机 / TB6612 / 编码器 / 电源
    ├── 04-电机接线.svg    ← 电机接线图
    ├── 05-整机接线设计.md  ← 逐模块接线、接插件、底板布局、上电检查
    └── 06-整机接线总图.svg ← 整机总图（打印照着焊）
```

## 编译

Keil 打开 `小跑.uvprojx`，F7。当前状态：0 Error / 0 Warning。

配置要点：

- 器件 STM32F103C8，宏 `USE_STDPERIPH_DRIVER, STM32F10X_MD`
- include：`start;start\CMSIS;start\SPL\inc;protocol;app;bsp`
- 使用 SPL 时靠 `start\RTE_Components.h` 里的 `RTE_DEVICE_STDPERIPH_xxx` 打开外设头文件

## 烧录

**用 `flash.bat`（推荐，已实测可用）**

1. Keil 里按 F7 编译
2. 双击工程目录下的 `flash.bat`
3. 看到 `FLASH OK` 就完成了，板子会自动复位

它做的事：`fromelf` 把 `Objects\xiaopao.axf` 转成 `.bin`，再用 `tools\stlink\bin\st-flash.exe`
写到 `0x08000000` 并校验。

> 为什么不用 Keil 的 LOAD 按钮：本机 Keil 5.43 自带的 `ST-LINKIII-KEIL_SWO.dll` (3.3.1.0)
> 与 ST-Link V2 (固件 V2.J46.S7) 通信时报 `ST-LINK USB communication error`，
> 但 `st-info --probe` / `st-flash` 一切正常。所以编译仍用 Keil，烧录用 `flash.bat`。

**检查 ST-Link 和芯片**

```
tools\stlink\bin\st-info.exe --probe
```

应输出 `V2J46S7`、`chipid: 0x410`、`STM32F1xx_MD`、`voltage: ~3300 mV`。

## 主循环时序

| 周期 | 任务 |
|---|---|
| 10 ms | 采样、速度环、安全层、循迹、跟随 |
| 50 ms | 上报 STATUS |
| 60 ms | 触发超声波 |
| 300 ms | 无合法帧 → 停车 |
| 1000 ms | 心跳灯翻转 |

## D1 上电自检

`app/robot_config.h` 里：

```c
#define SELFTEST_ON_BOOT   1   /* 1 = 上电跑自检, 0 = 正常启动 */
```

打开后每次复位依次做：

| 步骤 | 内容 | 时长 |
|---|---|---|
| 1 | PC13 快闪 3 次（表示进了 bsp_init） | ~1 s |
| 2 | 舵机 30° | 0.9 s |
| 3 | 舵机 90° | 0.9 s |
| 4 | 舵机 150° | 0.9 s |
| 5 | 舵机回中 | 0.5 s |
| 6 | 左轮正转 25% | 0.7 s |
| 7 | 左轮反转 25% | 0.7 s |
| 8 | 右轮正转 25% | 0.7 s |
| 9 | 右轮反转 25% | 0.7 s |
| 10 | 双轮正转 / 反转 | 1.4 s |
| 11 | PC13 快闪 5 次（自检结束） | ~1.2 s |

结束后进入正常主循环，心跳灯恢复每秒一次。

**测试时请把车架空**，否则轮子会在地上跑。

## 已知简化

- 串口接收用 RXNE 中断 + 128 字节环形缓冲，未用 DMA。115200 下够用；要上更高波特率再换 DMA。
- 超声波用 DWT 周期计数器计时，`SystemCoreClock` 必须是 72 MHz。
- MPU6050 用阻塞方式读，单次约 1 ms，放在 10 ms 周期里可以接受。
- 循迹终点与桌边都表现为"5 路全黑"，靠持续时间区分（终点 50 ms、桌边 100 ms）。
