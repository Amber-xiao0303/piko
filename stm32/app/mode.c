/**
 * mode.c - 五种运动模式
 */
#include "mode.h"

#include "kinematics.h"
#include "protocol.h"
#include "robot_config.h"

/* 5 路循迹的权重: 左 -> 右 */
static const float k_track_w[5] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };

/* 前置声明: drive() 在后面定义 */
static void drive(mode_t *m, robot_t *r, float v, float w_x10, float dt_s);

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

/* 循迹权重和: 返回 -2..+2, 0 表示居中; *on_count 返回压线数量 */
static float track_error(uint8_t ir_bits, uint8_t *on_count)
{
    float   sum = 0.0f;
    uint8_t cnt = 0u;
    uint8_t i;

    for (i = 0u; i < 5u; i++) {
        /* bit=0 表示压线(黑) */
        if ((ir_bits & (uint8_t)(1u << i)) == 0u) {
            sum += k_track_w[i];
            cnt++;
        }
    }

    if (on_count != 0) {
        *on_count = cnt;
    }

    if (cnt == 0u) {
        return 0.0f;
    }
    return sum;   /* 直接用权重和, 已经归一化到 -2..2 */
}

void mode_init(mode_t *m)
{
    if (m == 0) {
        return;
    }
    m->mode          = MODE_IDLE;
    m->prev_err      = 0.0f;
    m->all_black_ms  = 0u;
    m->edge_ms       = 0u;
    m->end_detected  = 0u;
    m->last_dist     = 0.0f;
    m->follow_lost   = 0u;
    m->patrol_state  = 0u;
    m->patrol_ms     = 0u;
    m->patrol_dl     = 0u;
    m->patrol_dr     = 0u;
    m->patrol_dir    = 1;
    speed_loop_init(&m->loop_l);
    speed_loop_init(&m->loop_r);
}

/* ---------- 巡逻状态机 ---------- */
#define PAT_FWD     0u
#define PAT_STOP    1u
#define PAT_HEAD_L  2u
#define PAT_HEAD_R  3u
#define PAT_TURN    4u

static void do_patrol(mode_t *m, robot_t *r, float dt_s)
{
    uint16_t step_ms = (uint16_t)((dt_s * 1000.0f) + 0.5f);

    if (step_ms == 0u) {
        step_ms = 1u;
    }
    m->patrol_ms = (uint16_t)(m->patrol_ms + step_ms);

    switch (m->patrol_state) {
    case PAT_FWD:
        /* 低速前进, 前方太近就停下扫描 */
        if ((r->dist_mm > 0.0f) && (r->dist_mm < (float)PATROL_STOP_MM)) {
            m->patrol_state = PAT_STOP;
            m->patrol_ms = 0u;
            drive(m, r, 0.0f, 0.0f, dt_s);
        } else {
            drive(m, r, (float)PATROL_SPEED, 0.0f, dt_s);
        }
        break;

    case PAT_STOP:
        drive(m, r, 0.0f, 0.0f, dt_s);
        if (m->patrol_ms >= 500u) {
            m->patrol_state = PAT_HEAD_L;
            m->patrol_ms = 0u;
        }
        break;

    case PAT_HEAD_L:
        /* 头转左 30 度, 等舵机与超声波稳定 */
        drive(m, r, 0.0f, 0.0f, dt_s);
        r->head_deg = PATROL_SCAN_DEG_L;
        if (m->patrol_ms >= PATROL_SCAN_MS) {
            m->patrol_dl = (uint16_t)r->dist_mm;
            m->patrol_state = PAT_HEAD_R;
            m->patrol_ms = 0u;
        }
        break;

    case PAT_HEAD_R:
        drive(m, r, 0.0f, 0.0f, dt_s);
        r->head_deg = PATROL_SCAN_DEG_R;
        if (m->patrol_ms >= PATROL_SCAN_MS) {
            m->patrol_dr = (uint16_t)r->dist_mm;
            r->head_deg  = 900u;
            /* w>0 是左转, 左边更远就往左转 */
            m->patrol_dir = (m->patrol_dl >= m->patrol_dr) ? (int8_t)1 : (int8_t)-1;
            m->patrol_state = PAT_TURN;
            m->patrol_ms = 0u;
        }
        break;

    case PAT_TURN:
        /* 原地转 90 度 */
        drive(m, r, 0.0f, (float)m->patrol_dir * (float)PATROL_TURN_DPS, dt_s);
        if (m->patrol_ms >= PATROL_TURN_MS) {
            m->patrol_state = PAT_FWD;
            m->patrol_ms = 0u;
        }
        break;

    default:
        m->patrol_state = PAT_FWD;
        m->patrol_ms = 0u;
        break;
    }
}

void mode_force_stop(mode_t *m, robot_t *r)
{
    if (m == 0 || r == 0) {
        return;
    }
    speed_loop_set_target(&m->loop_l, 0.0f);
    speed_loop_set_target(&m->loop_r, 0.0f);
    m->loop_l.applied = 0.0f;
    m->loop_r.applied = 0.0f;
    pid_reset(&m->loop_l.pid);
    pid_reset(&m->loop_r.pid);
    r->out_left  = 0.0f;
    r->out_right = 0.0f;
}

/* 统一的"给 v/w, 跑速度环"入口 */
static void drive(mode_t *m, robot_t *r, float v, float w_x10, float dt_s)
{
    float vl, vr;
    float batt_v;
    float ramp_per_s;

    kin_split((int16_t)v, (int16_t)w_x10, WHEEL_BASE_MM, &vl, &vr);

    speed_loop_set_target(&m->loop_l, vl);
    speed_loop_set_target(&m->loop_r, vr);

    batt_v     = (float)r->batt_mv / 1000.0f;
    ramp_per_s = (dt_s > 0.0f) ? ((float)V_RAMP_PER_TICK / dt_s) : 2000.0f;

    r->out_left  = speed_loop_update(&m->loop_l, r->v_left,  dt_s, batt_v, ramp_per_s);
    r->out_right = speed_loop_update(&m->loop_r, r->v_right, dt_s, batt_v, ramp_per_s);
}

static void do_remote(mode_t *m, robot_t *r, float dt_s)
{
    drive(m, r, (float)r->cmd_v, (float)r->cmd_w, dt_s);
}

static void do_follow(mode_t *m, robot_t *r, float dt_s)
{
    float d    = r->dist_mm;
    float v;
    float jump;

    if (d <= 0.0f) {
        m->follow_lost = 1u;
    }

    jump = d - m->last_dist;
    if (jump < 0.0f) {
        jump = -jump;
    }

    if ((d > (float)FOLLOW_LOST_MM) || (jump > (float)FOLLOW_JUMP_MM)) {
        m->follow_lost = 1u;
    } else if (d > 0.0f) {
        m->follow_lost = 0u;
    }
    m->last_dist = d;

    if (m->follow_lost) {
        r->flags |= FLAG_LOST_TARGET;
        drive(m, r, 0.0f, 0.0f, dt_s);
        return;
    }

    if ((d > (float)(FOLLOW_TARGET_MM - FOLLOW_DEADBAND_MM)) &&
        (d < (float)(FOLLOW_TARGET_MM + FOLLOW_DEADBAND_MM))) {
        v = 0.0f;
    } else {
        v = FOLLOW_GAIN * (d - (float)FOLLOW_TARGET_MM);
        v = clampf(v, -(float)V_FOLLOW_MAX, (float)V_FOLLOW_MAX);
    }

    drive(m, r, v, 0.0f, dt_s);
}

static void do_track(mode_t *m, robot_t *r, float dt_s, float base_v)
{
    uint8_t cnt;
    float   err;
    float   derr;
    float   w;
    int     all_black;

    err  = track_error(r->ir_bits, &cnt);
    derr = err - m->prev_err;
    m->prev_err = err;

    all_black = ((r->ir_bits & 0x1Fu) == 0u) ? 1 : 0;

    if (all_black) {
        m->all_black_ms = (uint16_t)(m->all_black_ms + T_CTRL_MS);
        m->edge_ms      = (uint16_t)(m->edge_ms + T_CTRL_MS);
    } else {
        m->all_black_ms = 0u;
        m->edge_ms      = 0u;
    }

    /* 终点: 全黑持续 50 ms */
    if (m->all_black_ms >= TRACK_END_MS) {
        m->end_detected = 1u;
    }

    /* 桌边: 全黑持续 100 ms */
    if (m->edge_ms >= TRACK_EDGE_MS) {
        r->flags |= FLAG_FALL | FLAG_LOST_LINE;
        drive(m, r, 0.0f, 0.0f, dt_s);
        return;
    }

    if (cnt == 0u) {
        r->flags |= FLAG_LOST_LINE;
    }

    if (m->end_detected) {
        drive(m, r, 0.0f, 0.0f, dt_s);
        return;
    }

    /* w = -(Kp*e + Kd*Δe), 单位 0.1 deg/s */
    w = -(TRACK_KP * err + TRACK_KD * derr);
    w = clampf(w, -900.0f, 900.0f);

    drive(m, r, base_v, w, dt_s);
}

void mode_update(mode_t *m, robot_t *r, float dt_s)
{
    if (m == 0 || r == 0) {
        return;
    }

    m->mode = r->mode;

    switch (r->mode) {
    case MODE_REMOTE:
        do_remote(m, r, dt_s);
        break;

    case MODE_FOLLOW:
        do_follow(m, r, dt_s);
        break;

    case MODE_TRACK:
        do_track(m, r, dt_s, (float)V_TRACK);
        break;

    case MODE_PATROL:
        do_patrol(m, r, dt_s);
        break;

    case MODE_IDLE:
    default:
        mode_force_stop(m, r);
        break;
    }
}
