/**
 * control.c - 速度环 PID 与目标斜坡
 *
 * 调参顺序（依据工作摘录）:
 *   1. 先加前馈, 让车基本能跑起来
 *   2. 再加 P, 加到开始振荡后取一半
 *   3. 最后加少量 I, 积分与输出都要限幅
 */
#include "control.h"
#include "robot_config.h"

#define MOTOR_NOMINAL_V   12.0f

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void pid_init(pid_t *p, float kp, float ki, float kd)
{
    if (p == 0) {
        return;
    }
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->ff = 0.0f;
    p->i_min  = -SPEED_I_LIMIT;
    p->i_max  =  SPEED_I_LIMIT;
    p->out_min = -SPEED_OUT_LIMIT;
    p->out_max =  SPEED_OUT_LIMIT;
    pid_reset(p);
}

void pid_set_gains(pid_t *p, float kp, float ki, float kd)
{
    if (p == 0) {
        return;
    }
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
}

void pid_reset(pid_t *p)
{
    if (p == 0) {
        return;
    }
    p->i_term    = 0.0f;
    p->prev_meas = 0.0f;
    p->primed    = 0;
}

float pid_update(pid_t *p, float target, float meas, float dt)
{
    float err;
    float d_term = 0.0f;
    float out;

    if (p == 0 || dt <= 0.0f) {
        return 0.0f;
    }

    err = target - meas;

    /* 积分项: 先累加, 再限幅 */
    p->i_term += p->ki * err * dt;
    p->i_term = clampf(p->i_term, p->i_min, p->i_max);

    /* 微分作用在测量值上, 避免目标突变时冲击 */
    if (p->primed) {
        d_term = -p->kd * (meas - p->prev_meas) / dt;
    }
    p->prev_meas = meas;
    p->primed    = 1;

    out = p->kp * err + p->i_term + d_term;
    out = clampf(out, p->out_min, p->out_max);

    return out;
}

void speed_loop_init(speed_loop_t *s)
{
    if (s == 0) {
        return;
    }
    pid_init(&s->pid, SPEED_KP_DEFAULT, SPEED_KI_DEFAULT, SPEED_KD_DEFAULT);
    s->target   = 0.0f;
    s->applied  = 0.0f;
    s->last_dir = 0;
}

void speed_loop_set_target(speed_loop_t *s, float mm_s)
{
    if (s == 0) {
        return;
    }
    s->target = clampf(mm_s, -(float)V_TABLE_MAX, (float)V_TABLE_MAX);
}

float speed_loop_update(speed_loop_t *s, float meas_mm_s, float dt,
                        float batt_v, float ramp_per_s)
{
    float step;
    float ff_duty;
    float fb_duty;
    float duty;

    if (s == 0 || dt <= 0.0f) {
        return 0.0f;
    }

    /* ---- 1) 目标速度斜坡: 每 10 ms 最多变化 ramp ---- */
    step = ramp_per_s * dt;
    if (step < 0.0f) {
        step = -step;
    }
    if (s->target > s->applied + step) {
        s->applied += step;
    } else if (s->target < s->applied - step) {
        s->applied -= step;
    } else {
        s->applied = s->target;
    }

    /* ---- 2) 前馈: 目标速度换算成占空比, 并按电池电压补偿 ---- */
    if (batt_v < 6.0f) {
        batt_v = 6.0f;
    }
    ff_duty = (s->applied / (float)V_TABLE_MAX)
            * (MOTOR_NOMINAL_V / batt_v)
            * PWM_DUTY_MAX;

    /* ---- 3) 反馈: P + I + D ---- */
    fb_duty = pid_update(&s->pid, s->applied, meas_mm_s, dt);

    duty = ff_duty + fb_duty;
    duty = clampf(duty, -PWM_DUTY_MAX, PWM_DUTY_MAX);

    if (duty > 0.001f) {
        s->last_dir = 1;
    } else if (duty < -0.001f) {
        s->last_dir = -1;
    } else {
        s->last_dir = 0;
    }

    return duty;
}
