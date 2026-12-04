/**
 * control.h - 速度环 PID 与目标斜坡
 * 纯逻辑, 不依赖 HAL
 */
#ifndef XIAOPAO_CONTROL_H
#define XIAOPAO_CONTROL_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float ff;

    float i_term;
    float prev_meas;
    int   primed;

    float i_min;
    float i_max;
    float out_min;
    float out_max;
} pid_t;

typedef struct {
    pid_t  pid;
    float  target;      /* 目标速度 mm/s */
    float  applied;     /* 斜坡后的目标 */
    int    last_dir;
} speed_loop_t;

void  pid_init(pid_t *p, float kp, float ki, float kd);
void  pid_set_gains(pid_t *p, float kp, float ki, float kd);
void  pid_reset(pid_t *p);
float pid_update(pid_t *p, float target, float meas, float dt);

void  speed_loop_init(speed_loop_t *s);
void  speed_loop_set_target(speed_loop_t *s, float mm_s);

/* 每 10 ms 调一次, 返回 PWM 占空比 -1.0 ~ +1.0 */
float speed_loop_update(speed_loop_t *s, float meas_mm_s, float dt,
                        float batt_v, float ramp_per_s);

#endif /* XIAOPAO_CONTROL_H */
