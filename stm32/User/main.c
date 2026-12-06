/**
 * main.c - 小跑 A 侧主调度
 *
 * 所有周期任务都在主循环里非阻塞调度（工作摘录里的写法）:
 *   10 ms  控制: 传感器 / 速度环 / 安全层 / 循迹 / 跟随
 *   60 ms  超声波触发
 *   50 ms  上报 STATUS
 *   300 ms 心跳超时 -> 停车
 */

#include "bsp.h"
#include "protocol.h"
#include "robot_config.h"
#include "robot.h"
#include "mode.h"
#include "safety.h"
#include "kinematics.h"
#include "selftest.h"

#include <string.h>

static robot_t        s_robot;
static mode_t         s_mode;
static safety_t       s_safety;
static proto_parser_t s_parser;
static uint8_t        s_seq;
static uint8_t        s_tx[PROTO_MAX_FRAME];
static uint32_t       s_last_beat;
static uint16_t       s_last_head = 0xFFFFu;

static void send_frame(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint16_t n = proto_encode(cmd, data, len, s_tx, sizeof(s_tx));
    if (n > 0u) {
        bsp_uart_write(s_tx, n);
    }
}

static void handle_frame(const proto_frame_t *f)
{
    switch (f->cmd) {
    case CMD_MOVE:
        if (f->len == 4u) {
            s_robot.cmd_v = proto_get_s16(&f->data[0]);
            s_robot.cmd_w = proto_get_s16(&f->data[2]);
            safety_on_move(&s_safety, s_robot.cmd_v);
        }
        break;

    case CMD_HEAD:
        if (f->len == 2u) {
            s_robot.head_deg = proto_get_u16(&f->data[0]);
            if (s_robot.head_deg < 300u)  { s_robot.head_deg = 300u; }
            if (s_robot.head_deg > 1500u) { s_robot.head_deg = 1500u; }
        }
        break;

    case CMD_MODE:
        if (f->len == 1u) {
            if (f->data[0] <= MODE_PATROL) {
                s_robot.mode = f->data[0];
                s_mode.prev_err     = 0.0f;
                s_mode.all_black_ms = 0u;
                s_mode.edge_ms      = 0u;
                s_mode.end_detected = 0u;
                s_mode.follow_lost  = 0u;
                s_mode.patrol_state = 0u;
                s_mode.patrol_ms    = 0u;
                s_mode.patrol_dl    = 0u;
                s_mode.patrol_dr    = 0u;
                s_mode.patrol_dir   = 1;
                safety_on_mode(&s_safety);
            }
        }
        break;

    case CMD_PID:
        if (f->len == 13u) {
            float kp = proto_get_f32(&f->data[1]);
            float ki = proto_get_f32(&f->data[5]);
            float kd = proto_get_f32(&f->data[9]);
            uint8_t sel = f->data[0];

            if (sel == PID_SEL_BOTH || sel == PID_SEL_LEFT) {
                pid_set_gains(&s_mode.loop_l.pid, kp, ki, kd);
            }
            if (sel == PID_SEL_BOTH || sel == PID_SEL_RIGHT) {
                pid_set_gains(&s_mode.loop_r.pid, kp, ki, kd);
            }
        }
        break;

    case CMD_HEARTBEAT:
    default:
        break;
    }
}

static void control_10ms(float dt_s)
{
    bsp_io_t io;
    int32_t  cnt_l;
    int32_t  cnt_r;

    /* ---- 采样 ---- */
    io = bsp_read_io();
    s_robot.ir_bits    = io.ir_bits;
    s_robot.obstacle   = io.obstacle;
    s_robot.rear_table = io.rear_table;

    s_robot.light    = bsp_adc_light();
    s_robot.temp     = bsp_adc_temp();
    s_robot.batt_mv  = bsp_adc_batt_mv();

    s_robot.dist_mm  = (float)bsp_sonar_read_mm();

    (void)bsp_imu_read(&s_robot.ax, &s_robot.ay, &s_robot.az,
                       &s_robot.gx, &s_robot.gy, &s_robot.gz);

    cnt_l = bsp_encoder_delta(0u);
    cnt_r = bsp_encoder_delta(1u);
    s_robot.v_left  = kin_counts_to_mm_s(cnt_l, dt_s, ENCODER_CPR, WHEEL_DIA_MM);
    s_robot.v_right = kin_counts_to_mm_s(cnt_r, dt_s, ENCODER_CPR, WHEEL_DIA_MM);

    /* ---- 模式 -> 目标速度 -> 速度环 ---- */
    mode_update(&s_mode, &s_robot, dt_s);

    /* ---- 安全层: 可能清零输出 ---- */
    safety_update(&s_safety, &s_robot, dt_s);

    /* ---- 头部角度同步（模式里可能改了 head_deg，比如巡逻扫描） ---- */
    if (s_robot.head_deg != s_last_head) {
        s_last_head = s_robot.head_deg;
        bsp_servo_set_x10(s_robot.head_deg);
    }

    /* ---- 安全事件立即上报 ---- */
    if (s_safety.pending_event != 0u) {
        uint8_t ev[2];
        ev[0] = s_safety.pending_event;
        ev[1] = s_safety.pending_arg;
        send_frame(CMD_EVENT, ev, 2u);
        s_safety.pending_event = 0u;
        s_safety.pending_arg   = 0u;
    }

    /* ---- 执行 ---- */
    if (s_safety.cutoff) {
        bsp_motor_stop();
    } else {
        bsp_motor_set(s_robot.out_left, s_robot.out_right);
    }

    /* ---- 心跳灯: 每秒翻转 ---- */
    if ((bsp_millis() - s_last_beat) >= 1000u) {
        s_last_beat = bsp_millis();
        bsp_heartbeat_toggle();
    }
}

static void send_status(void)
{
    status_t st;
    uint8_t  payload[STATUS_PAYLOAD_LEN];

    st.mode      = s_robot.mode;
    st.flags     = s_robot.flags;
    st.dist_mm   = (uint16_t)s_robot.dist_mm;
    st.ir_bits   = s_robot.ir_bits;
    st.light_adc = s_robot.light;
    st.temp_adc  = s_robot.temp;
    st.batt_mv   = s_robot.batt_mv;
    st.v_left    = (int16_t)s_robot.v_left;
    st.v_right   = (int16_t)s_robot.v_right;
    st.seq       = s_seq++;

    status_serialize(&st, payload);
    send_frame(CMD_STATUS, payload, STATUS_PAYLOAD_LEN);
}

int main(void)
{
    uint32_t t_ctrl;
    uint32_t t_sonar;
    uint32_t t_status;
    uint32_t now;
    uint8_t  b;
    proto_frame_t f;
    const float dt_s = (float)T_CTRL_MS / 1000.0f;

    bsp_init();

#if SELFTEST_MODE == 1
    selftest_run();
#elif SELFTEST_MODE == 2
    selftest_sweep_forever();
#elif SELFTEST_MODE == 3
    selftest_sensor_print_forever();
#elif SELFTEST_MODE == 4
    selftest_motor_forever();
#elif SELFTEST_MODE == 5
    selftest_encoder_forever();
#elif SELFTEST_MODE == 6
    selftest_sonar_forever();
#elif SELFTEST_MODE == 7
    selftest_track_forever();
#elif SELFTEST_MODE == 8
    selftest_digital_forever();
#elif SELFTEST_MODE == 9
    selftest_imu_forever();
#elif SELFTEST_MODE == 10
    selftest_adc_forever();
#elif SELFTEST_MODE == 11
    selftest_battery_forever();
#endif

    proto_parser_init(&s_parser);
    mode_init(&s_mode);
    safety_init(&s_safety);

    memset(&s_robot, 0, sizeof(s_robot));
    s_robot.mode     = MODE_IDLE;
    s_robot.head_deg = 900u;

    t_ctrl   = bsp_millis();
    t_sonar  = t_ctrl;
    t_status = t_ctrl;
    s_last_beat = t_ctrl;
    s_robot.last_rx_ms = t_ctrl;
    s_seq = 0u;

    while (1) {
        now = bsp_millis();

        /* 逐字节解析串口 */
        while (bsp_uart_read(&b)) {
            if (proto_parser_feed(&s_parser, b, &f)) {
                s_robot.last_rx_ms = now;
                handle_frame(&f);
            }
        }

        /* 10 ms 控制循环 */
        if ((uint32_t)(now - t_ctrl) >= T_CTRL_MS) {
            t_ctrl = now;
            control_10ms(dt_s);
        }

        /* 60 ms 超声波 */
        if ((uint32_t)(now - t_sonar) >= T_SONAR_MS) {
            t_sonar = now;
            bsp_sonar_trigger();
        }

        /* 50 ms 上报 STATUS */
        if ((uint32_t)(now - t_status) >= T_STATUS_MS) {
            t_status = now;
            send_status();
        }

        /* 300 ms 心跳超时 */
        if ((uint32_t)(now - s_robot.last_rx_ms) >= T_LINK_TIMEOUT_MS) {
            mode_force_stop(&s_mode, &s_robot);
            bsp_motor_stop();
        }
    }
}

