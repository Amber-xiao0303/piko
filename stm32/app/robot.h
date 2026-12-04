/**
 * robot.h - 整车共享状态
 *
 * 所有模块（安全层、模式、main）都围绕这个结构工作，
 * 这样各模块之间不需要互相包含，也不会互相调用硬件。
 */
#ifndef XIAOPAO_ROBOT_H
#define XIAOPAO_ROBOT_H

#include <stdint.h>

typedef struct {
    /* ---------- 传感器 ---------- */
    float    dist_mm;       /* 超声波距离, 0 表示无效 */
    uint8_t  ir_bits;       /* bit0..4: 1 = 该路看到桌面 */
    uint8_t  obstacle;      /* 1 = 前方有障碍 */
    uint8_t  rear_table;    /* 1 = 车尾看到桌面 */
    uint16_t light;         /* ADC 原始值 0..4095 */
    uint16_t temp;          /* ADC 原始值 0..4095 */
    uint16_t batt_mv;       /* 电池电压 mV */
    float    ax, ay, az;    /* 加速度 g */
    float    gx, gy, gz;    /* 角速度 deg/s */
    float    v_left;        /* 实测轮速 mm/s */
    float    v_right;

    /* ---------- 控制指令 ---------- */
    int16_t  cmd_v;         /* mm/s */
    int16_t  cmd_w;         /* 0.1 deg/s */
    uint16_t head_deg;      /* 0.1 deg, 900 = 90.0 */
    uint8_t  mode;          /* MODE_xxx */

    /* ---------- 输出 ---------- */
    float    out_left;      /* -1.0 .. +1.0 */
    float    out_right;
    uint8_t  flags;         /* FLAG_xxx */

    /* ---------- 其他 ---------- */
    uint32_t last_rx_ms;
} robot_t;

#endif /* XIAOPAO_ROBOT_H */
