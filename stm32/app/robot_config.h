/**
 * robot_config.h - 小跑 A 侧全部可调参数与引脚约定
 *
 * 依据《小跑-STM32工作摘录》整理。
 * 改参数只改这里, 不要把数字散落在各模块里。
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ==================== 引脚表 ====================
 * 功能            引脚               外设 / 配置
 * --------------------------------------------------------------
 * 电机 PWM        PA8 / PA11         TIM1 CH1 / CH4  (20 kHz)
 * 左电机方向      PB12 / PB13        AIN1 / AIN2     推挽输出
 * 右电机方向      PB14 / PB15        BIN1 / BIN2     推挽输出
 * 左编码器 A/B    PA0 / PA1          TIM2 编码器 TI1 and TI2 (上拉)
 * 右编码器 A/B    PA6 / PA7          TIM3 编码器 TI1 and TI2 (上拉)
 * SG90 信号       PB8                TIM4 CH3  (50 Hz, 500-2500us)
 * HC-SR04 Trig    PB5                GPIO 输出
 * HC-SR04 Echo    PB9                EXTI9 双边沿  (唯一耐 5V 的引脚)
 * 下视红外 1-5    PA15/PB3/PB4/PB10/PB11
 * 前方避障        PA12
 * 车尾下视        PA3
 * 光敏 / 热敏     PA4 / PA5          ADC1 IN4 / IN5
 * 电池分压        PB0                ADC1 IN8
 * 电位器          PB1                ADC1 IN9
 * ESP32 串口      PA9 / PA10         USART1 TX / RX  115200 8N1 DMA
 * 车灯            PA2                GPIO 输出
 * 心跳灯          PC13               GPIO 输出
 * MPU6050         PB6 / PB7          I2C1 400 kHz, 地址 0x68
 * 调试口          PA13/PA14/PB2      SWDIO / SWCLK / BOOT1
 * 禁用            PC14 / PC15        板上 32.768 kHz 晶振
 * ================================================ */

/* ==================== 调度周期 (ms) ==================== */
#define T_CTRL_MS              10u
#define T_SONAR_MS             60u
#define T_STATUS_MS            50u
#define T_LINK_TIMEOUT_MS     300u
#define T_FALL_CONFIRM_MS      20u

/* ==================== 上电自检 / 调试模式 ====================
 * 0 = 正常启动，直接进主循环
 * 1 = 上电跑一遍 D1 自检（舵机三点 + 电机正反转），约 12 秒
 * 2 = 舵机持续摆动（30° ↔ 150°，每 1 秒换一次），用于单独调试舵机
 * 3 = 串口持续打印传感器数据（每 500 ms 一行），用于调试超声波/循迹/IMU
 * 4 = 电机持续测试（左正/左反/右正/右反/双正/双反 循环），用于单独调试电机
 * 5 = 编码器测试（车灯指示方向，心跳灯每 1/10 圈翻转），不需要串口
 * 6 = 超声波测试（心跳灯按距离闪，越近越快），不需要串口
 * 7 = 5 路循迹测试（心跳灯闪 N 次 = N 路看到白底），不需要串口
 * 8 = 开关量测试（车灯 = FC-51 障碍，心跳灯 = 车尾看到桌面）
 * 9 = MPU6050 测试（心跳灯每秒闪 = 通信正常，车灯亮 = 倾斜）
 * 10 = 光敏/热敏测试（偏离基准 20% 点亮对应灯）
 * 11 = 电池电压测试（心跳灯闪 N 次 = N 伏，<7.0V 车灯亮）
 * 调试验收完记得改回 0
 */
#define SELFTEST_MODE           11

/* ==================== 速度与限幅 ==================== */
#define V_TABLE_MAX            300     /* 桌面最大速度 mm/s */
#define V_REVERSE_MAX          100     /* 倒车最大速度 mm/s */
#define V_FOLLOW_MAX           200
#define V_TRACK                150
#define V_RAMP_PER_TICK         20     /* 每 10 ms 目标速度最多变化 */
#define PWM_DUTY_MAX            0.75f

/* ==================== 速度环 PID 默认值 ==================== */
#define SPEED_KP_DEFAULT        0.80f
#define SPEED_KI_DEFAULT        0.05f
#define SPEED_KD_DEFAULT        0.00f
#define SPEED_FF_DEFAULT        0.00f
#define SPEED_I_LIMIT           500.0f
#define SPEED_OUT_LIMIT         (PWM_DUTY_MAX * 1000.0f)

/* ==================== 跟随 ==================== */
#define FOLLOW_TARGET_MM       150
#define FOLLOW_DEADBAND_MM      15
#define FOLLOW_LOST_MM         400
#define FOLLOW_JUMP_MM         150
#define FOLLOW_GAIN             1.5f

/* ==================== 循迹 ==================== */
#define TRACK_END_MS            50
#define TRACK_EDGE_MS          100
#define TRACK_KP                60.0f
#define TRACK_KD                20.0f

/* ==================== 安全阈值 ==================== */
#define SONAR_ESTOP_MM          80
#define HEAD_FRONT_DEG          15.0f
#define FALL_BACKOFF_MM         30
#define FALL_BACKOFF_SPEED      80
#define BATT_LOW_MV           7000
#define BATT_STOP_MV          6600
#define BATT_SLEEP_MV         6400
#define PICKUP_G_TILT           0.60f   /* 加速度倾角阈值 (g)，约 37 度 */

/* ==================== 巡逻模式 ==================== */
#define PATROL_SPEED            100     /* 巡逻前进速度 mm/s */
#define PATROL_STOP_MM          200     /* 前方小于这个距离就停车扫描 */
#define PATROL_SCAN_DEG_L       300     /* 向左看 30.0 度 */
#define PATROL_SCAN_DEG_R      1500     /* 向右看 150.0 度 */
#define PATROL_SCAN_MS          800     /* 每个方向等待稳定时间 */
#define PATROL_TURN_DPS         900     /* 原地转身角速度 90.0 deg/s */
#define PATROL_TURN_MS         1000     /* 原地转 90 度用 1 秒 */

/* ==================== 机械参数 (装好后实测) ==================== */
#define WHEEL_BASE_MM          120.0f   /* 两轮间距 B */
#define ENCODER_CPR            2800     /* 7 线 x 减速比 x 4 */
#define WHEEL_DIA_MM            43.0f

/* ==================== 舵机 ==================== */
#define SERVO_MIN_DEG           30
#define SERVO_MAX_DEG          150
#define SERVO_DEFAULT_DEG       90

/* ==================== 电池分压 ==================== */
#define BATT_DIV_R_TOP_OHM   100000.0f  /* 100 k */
#define BATT_DIV_R_BOT_OHM    33000.0f  /* 33 k  */
#define ADC_VREF_MV           3300
#define ADC_FULL_SCALE         4095

#endif /* ROBOT_CONFIG_H */
