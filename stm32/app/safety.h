/**
 * safety.h - 安全层
 *
 * 任何模式下都生效: 急停、防跌落、限速、断联、低压、被拿起。
 */
#ifndef XIAOPAO_SAFETY_H
#define XIAOPAO_SAFETY_H

#include "robot.h"

typedef struct {
    uint8_t estop_latched;    /* 急停锁, 直到收到 v<=0 的 MOVE */
    uint8_t pickup_latched;   /* 被拿起锁, 直到收到新的 MODE    */
    uint8_t fall_cnt;         /* 连续跌落计数                   */
    uint8_t backoff_active;   /* 正在后退避险                   */
    float   backoff_mm_left;
    uint8_t low_batt;
    uint8_t cutoff;           /* 立即停电机                     */

    /* 待上报的事件（main 发完 EVENT 帧后清 0） */
    uint8_t pending_event;
    uint8_t pending_arg;

    /* 上一次的电池档位, 用于只在变化时上报一次 */
    uint8_t batt_level;
} safety_t;

void safety_init(safety_t *s);

/* 每 10 ms 调一次, 读取 r 里的传感器, 写 r->flags, 并限幅 r->out_* */
void safety_update(safety_t *s, robot_t *r, float dt_s);

/* 收到 MOVE 时调用: v<=0 才解除急停锁 */
void safety_on_move(safety_t *s, int16_t v);

/* 收到新的 MODE 时调用: 解除被拿起锁 */
void safety_on_mode(safety_t *s);

/* 允许输出吗 */
int safety_motion_allowed(const safety_t *s);

#endif /* XIAOPAO_SAFETY_H */
