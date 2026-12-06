/**
 * mode.h - 运动模式
 *
 * 0 待机 · 1 遥控 · 2 跟随 · 3 循迹 · 4 巡逻
 * 循迹与跟随在 STM32 本地闭环, ESP32 只发心跳。
 */
#ifndef XIAOPAO_MODE_H
#define XIAOPAO_MODE_H

#include "robot.h"
#include "control.h"

typedef struct {
    uint8_t      mode;
    speed_loop_t loop_l;
    speed_loop_t loop_r;

    /* 循迹 */
    float   prev_err;
    uint16_t all_black_ms;
    uint16_t edge_ms;
    uint8_t  end_detected;

    /* 跟随 */
    float   last_dist;
    uint8_t follow_lost;

    /* 巡逻 */
    uint8_t  patrol_state;
    uint16_t patrol_ms;
    uint16_t patrol_dl;
    uint16_t patrol_dr;
    int8_t   patrol_dir;
} mode_t;

void mode_init(mode_t *m);

/* 每 10 ms 调一次: 由模式决定目标速度, 跑速度环, 写 r->out_* */
void mode_update(mode_t *m, robot_t *r, float dt_s);

/* 断联/急停时调用 */
void mode_force_stop(mode_t *m, robot_t *r);

#endif /* XIAOPAO_MODE_H */
