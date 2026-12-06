/**
 * bsp.h - 硬件抽象层
 *
 * 应用层只调用这里，不直接碰寄存器。
 * 换芯片时只需要重写 bsp_spl.c。
 */
#ifndef XIAOPAO_BSP_H
#define XIAOPAO_BSP_H

#include <stdint.h>

typedef struct {
    uint8_t ir_bits;      /* bit0..4: 1 = 看到桌面 */
    uint8_t obstacle;     /* 1 = 前方有障碍 */
    uint8_t rear_table;   /* 1 = 车尾看到桌面 */
} bsp_io_t;

void     bsp_init(void);
uint32_t bsp_millis(void);

/* 电机: -1.0 .. +1.0 */
void     bsp_motor_set(float left, float right);
void     bsp_motor_stop(void);
void     bsp_motor_brake(void);

/* 编码器增量, which: 0=左 1=右 */
int32_t  bsp_encoder_delta(uint8_t which);

/* 舵机, deg_x10: 300..1500 表示 30.0..150.0 度 */
void     bsp_servo_set_x10(uint16_t deg_x10);

/* 超声波 */
void     bsp_sonar_trigger(void);
uint16_t bsp_sonar_read_mm(void);

/* 开关量: 下视 5 路 + 避障 + 车尾 */
bsp_io_t bsp_read_io(void);

/* 模拟量 */
uint16_t bsp_adc_light(void);
uint16_t bsp_adc_temp(void);
uint16_t bsp_adc_batt_mv(void);

/* MPU6050, 返回 0 成功 */
int      bsp_imu_read(float *ax, float *ay, float *az,
                      float *gx, float *gy, float *gz);

/* 串口 */
int      bsp_uart_read(uint8_t *b);
void     bsp_uart_write(const uint8_t *buf, uint16_t len);

/* 灯 */
void     bsp_led(uint8_t on);
void     bsp_heartbeat_toggle(void);
void     bsp_heartbeat_set(uint8_t on);

/* 时钟是否正常（HSE 起振后 SystemCoreClock 应为 72 MHz） */
int      bsp_clock_ok(void);

/* 时钟异常时的报警循环（快闪 10 次后每 2 秒长闪），永不返回 */
void     bsp_clock_alarm(void);

#endif /* XIAOPAO_BSP_H */
