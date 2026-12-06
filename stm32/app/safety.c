/**
 * safety.c - 安全层实现
 *
 * 任何模式下都生效，并且会在状态变化时挂一个待发事件，由 main 发 EVENT 帧。
 */
#include "safety.h"

#include "protocol.h"
#include "robot_config.h"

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

static int head_is_front(uint16_t head_deg)
{
    float d = ((float)head_deg * 0.1f) - 90.0f;

    if (d < 0.0f) {
        d = -d;
    }
    return (d <= HEAD_FRONT_DEG) ? 1 : 0;
}

/* 挂一个待发事件, 已经有排队的事件就不覆盖 */
static void raise_event(safety_t *s, uint8_t ev, uint8_t arg)
{
    if (s->pending_event == 0u) {
        s->pending_event = ev;
        s->pending_arg   = arg;
    }
}

void safety_init(safety_t *s)
{
    if (s == 0) {
        return;
    }
    s->estop_latched   = 0;
    s->pickup_latched  = 0;
    s->fall_cnt        = 0;
    s->backoff_active  = 0;
    s->backoff_mm_left = 0.0f;
    s->low_batt        = 0;
    s->cutoff          = 0;
    s->pending_event   = 0;
    s->pending_arg     = 0;
    s->batt_level      = 0;
}

void safety_on_move(safety_t *s, int16_t v)
{
    if (s == 0) {
        return;
    }
    /* 收到 v<=0 的 MOVE 才解除急停锁 */
    if (v <= 0) {
        s->estop_latched = 0;
    }
}

void safety_on_mode(safety_t *s)
{
    if (s == 0) {
        return;
    }
    /* 收到新的 MODE 才解除"被拿起"锁 */
    s->pickup_latched = 0;
}

int safety_motion_allowed(const safety_t *s)
{
    if (s == 0) {
        return 0;
    }
    if (s->cutoff || s->estop_latched || s->pickup_latched) {
        return 0;
    }
    return 1;
}

void safety_update(safety_t *s, robot_t *r, float dt_s)
{
    uint8_t i;
    int     no_table = 0;
    int     forward;
    int     backward;
    float   max_speed;
    uint8_t level;

    if (s == 0 || r == 0) {
        return;
    }

    r->flags  = 0;
    s->cutoff = 0;
    forward   = (r->cmd_v > 0) ? 1 : 0;
    backward  = (r->cmd_v < 0) ? 1 : 0;

    /* ---------- 被拿起: 加速度倾角 ---------- */
    if ((r->ax > PICKUP_G_TILT) || (r->ax < -PICKUP_G_TILT) ||
        (r->ay > PICKUP_G_TILT) || (r->ay < -PICKUP_G_TILT)) {
        if (!s->pickup_latched) {
            raise_event(s, EVENT_PICKED_UP, 0u);
        }
        s->pickup_latched = 1;
    }
    if (s->pickup_latched) {
        r->flags |= FLAG_PICKED_UP;
        s->cutoff = 1;
    }

    /* ---------- 防跌落: 任一路连续 2 次看不到桌面 ---------- */
    for (i = 0u; i < 5u; i++) {
        if ((r->ir_bits & (uint8_t)(1u << i)) == 0u) {
            no_table = 1;
        }
    }

    if (no_table) {
        if (s->fall_cnt < 255u) {
            s->fall_cnt++;
        }
    } else {
        s->fall_cnt = 0;
    }

    if (s->fall_cnt >= (T_FALL_CONFIRM_MS / T_CTRL_MS)) {
        r->flags |= FLAG_FALL;
        s->cutoff = 1;

        if (!s->backoff_active) {
            s->backoff_active  = 1;
            s->backoff_mm_left = (float)FALL_BACKOFF_MM;
            raise_event(s, EVENT_FALL, 0u);
        }
    }

    /* 倒车避险 */
    if (s->backoff_active) {
        float step = (float)FALL_BACKOFF_SPEED * dt_s;

        if (step > s->backoff_mm_left) {
            step = s->backoff_mm_left;
        }
        s->backoff_mm_left -= step;
        if (s->backoff_mm_left <= 0.0f) {
            s->backoff_active = 0;
        } else {
            s->cutoff    = 0;
            r->out_left  = -(float)FALL_BACKOFF_SPEED / (float)V_TABLE_MAX;
            r->out_right = r->out_left;
        }
    }

    /* ---------- 障碍: 前进时触发急停 ---------- */
    if (r->obstacle && forward) {
        r->flags |= FLAG_OBSTACLE | FLAG_ESTOP;
        if (!s->estop_latched) {
            raise_event(s, EVENT_ESTOP, 1u);   /* arg=1 前方障碍 */
        }
        s->estop_latched = 1;
    }

    /* ---------- 超声波: 头朝前且很近 ---------- */
    if (head_is_front(r->head_deg)) {
        r->flags |= FLAG_HEAD_FRONT;
        if ((r->dist_mm > 0.0f) && (r->dist_mm < (float)SONAR_ESTOP_MM) && forward) {
            r->flags |= FLAG_ESTOP;
            if (!s->estop_latched) {
                raise_event(s, EVENT_ESTOP, 2u);   /* arg=2 超声波 */
            }
            s->estop_latched = 1;
        }
    }

    if (s->estop_latched) {
        r->flags |= FLAG_ESTOP;
        s->cutoff = 1;
    }

    /* ---------- 倒车时车尾看不到桌面 -> 停车 ---------- */
    if (backward && (r->rear_table == 0u)) {
        r->flags |= FLAG_FALL;
        s->cutoff = 1;
    }

    /* ---------- 低压 ---------- */
    if (r->batt_mv == 0u) {
        level = 0u;                    /* 没接分压, 不判断 */
    } else if (r->batt_mv < BATT_SLEEP_MV) {
        level = 3u;                    /* 休眠 */
    } else if (r->batt_mv < BATT_STOP_MV) {
        level = 2u;                    /* 停电机 */
    } else if (r->batt_mv < BATT_LOW_MV) {
        level = 1u;                    /* 饿了, 限速 */
    } else {
        level = 0u;
    }

    if (level != s->batt_level) {
        s->batt_level = level;
        if (level != 0u) {
            raise_event(s, EVENT_LOW_BATT, (uint8_t)(level - 1u));
        }
    }

    if (level >= 1u) {
        s->low_batt = 1;
        r->flags |= FLAG_LOW_BATT;
    } else {
        s->low_batt = 0;
    }

    if (level >= 2u) {
        s->cutoff = 1;
    }
    if (level >= 3u) {
        s->cutoff = 1;
        r->mode = MODE_IDLE;
    }

    /* ---------- 限速 ---------- */
    max_speed = (float)V_TABLE_MAX;
    if (r->cmd_v < 0) {
        max_speed = (float)V_REVERSE_MAX;
    }
    if (r->mode == MODE_FOLLOW) {
        max_speed = (float)V_FOLLOW_MAX;
    }
    if (r->mode == MODE_TRACK) {
        max_speed = (float)V_TRACK;
    }
    if (s->low_batt) {
        /* 饿了: 桌面限速降到 150 */
        if (max_speed > 150.0f) {
            max_speed = 150.0f;
        }
    }

    if ((float)r->cmd_v > max_speed) {
        r->cmd_v = (int16_t)max_speed;
    }
    if ((float)r->cmd_v < -max_speed) {
        r->cmd_v = (int16_t)(-max_speed);
    }

    /* ---------- 输出限幅 / 切断 ---------- */
    if (s->cutoff) {
        r->out_left  = 0.0f;
        r->out_right = 0.0f;
    } else {
        r->out_left  = clampf(r->out_left,  -PWM_DUTY_MAX, PWM_DUTY_MAX);
        r->out_right = clampf(r->out_right, -PWM_DUTY_MAX, PWM_DUTY_MAX);
    }
}
