/**
 * selftest.h - 上电自检（D1 验收用）
 *
 * 依次验证: 舵机 30/90/150 度, 左右电机正反转, 双轮同转。
 * 由 robot_config.h 里的 SELFTEST_ON_BOOT 开关控制。
 */
#ifndef XIAOPAO_SELFTEST_H
#define XIAOPAO_SELFTEST_H

void selftest_run(void);

/* 舵机持续摆动，永不返回（调试用） */
void selftest_sweep_forever(void);

/* 串口持续打印传感器数据，永不返回（调试用） */
void selftest_sensor_print_forever(void);

/* 电机持续测试：左正/左反/右正/右反/双正/双反 循环，永不返回 */
void selftest_motor_forever(void);

/* 编码器测试：车灯指示左轮方向，心跳灯每 1/10 圈翻转一次 */
void selftest_encoder_forever(void);

/* 超声波测试：心跳灯按距离闪（越近越快），车灯 <100mm 常亮 */
void selftest_sonar_forever(void);

/* 5 路循迹测试：心跳灯闪 N 次 = N 路看到白底，车灯 = 五路全白 */
void selftest_track_forever(void);

/* 开关量测试：车灯 = FC-51 有障碍，心跳灯 = 车尾看到桌面 */
void selftest_digital_forever(void);

/* MPU6050 测试：心跳灯每秒闪 = 通信正常，车灯亮 = 板子被倾斜 */
void selftest_imu_forever(void);

/* 光敏/热敏测试：偏离开机基准 20% 就点亮对应灯 */
void selftest_adc_forever(void);

/* 电池电压测试：心跳灯闪 N 次 = N 伏，低于 7.0V 车灯亮 */
void selftest_battery_forever(void);

#endif /* XIAOPAO_SELFTEST_H */
