/**
 * selftest.c - 上电自检
 *
 * 顺序:
 *   舵机 30° -> 90° -> 150° -> 90°
 *   左轮 正转 / 反转
 *   右轮 正转 / 反转
 *   双轮 正转 / 反转
 *   结束: PC13 快闪 5 次
 *
 * 全程约 12 秒。电机占空比只有 25%，测试时请把车架空。
 */
#include "selftest.h"

#include "bsp.h"
#include "robot_config.h"

#include <stdio.h>

#define TEST_DUTY   0.25f

static void wait_ms(uint32_t ms)
{
    uint32_t t0 = bsp_millis();

    while ((uint32_t)(bsp_millis() - t0) < ms) {
        ;
    }
}

static void motors(float l, float r, uint32_t ms)
{
    bsp_motor_set(l, r);
    wait_ms(ms);
    bsp_motor_stop();
    wait_ms(200);
}

static void servos(uint16_t deg_x10, uint32_t ms)
{
    bsp_servo_set_x10(deg_x10);
    wait_ms(ms);
}

void selftest_run(void)
{
    uint8_t i;

    /* ---- 舵机三个角度 ---- */
    servos(300u,  900u);    /* 30 度  */
    servos(900u,  900u);    /* 90 度  */
    servos(1500u, 900u);    /* 150 度 */
    servos(900u,  500u);    /* 回中   */

    /* ---- 电机 ---- */
    motors( TEST_DUTY, 0.0f,        700u);   /* 左轮正转 */
    motors(-TEST_DUTY, 0.0f,        700u);   /* 左轮反转 */
    motors(0.0f,        TEST_DUTY,  700u);   /* 右轮正转 */
    motors(0.0f,       -TEST_DUTY,  700u);   /* 右轮反转 */
    motors( TEST_DUTY,  TEST_DUTY,  700u);   /* 双轮正转 */
    motors(-TEST_DUTY, -TEST_DUTY,  700u);   /* 双轮反转 */

    bsp_motor_stop();

    /* ---- 完成提示: 快闪 5 次 ---- */
    for (i = 0; i < 5u; i++) {
        bsp_heartbeat_toggle();
        wait_ms(120u);
        bsp_heartbeat_toggle();
        wait_ms(120u);
    }
}

/**
 * 舵机持续摆动：30° 停 1 秒 → 150° 停 1 秒 → 回 30° ...
 * 用于单独调试舵机，随时都能看到动作，不用抢开机那 4 秒。
 * 心跳灯同时继续闪，方便确认程序没死。
 */
void selftest_sweep_forever(void)
{
    for (;;) {
        bsp_servo_set_x10(300u);      /* 30 度 */
        wait_ms(1000u);
        bsp_heartbeat_toggle();

        bsp_servo_set_x10(1500u);     /* 150 度 */
        wait_ms(1000u);
        bsp_heartbeat_toggle();
    }
}

/**
 * 传感器调试：每 500 ms 通过 USART1 打印一行
 *
 * 接法：USB-TTL 的 RX ← PA9，GND ← GND，115200 8N1
 * 单位：A 是 x100 g，G 是 x10 deg/s
 */
void selftest_sensor_print_forever(void)
{
    static const char hdr[] =
        "\r\nXIAOPAO SENSOR DEBUG  (ax/ay/az x100 g, gx/gy/gz x10 dps)\r\n";
    char     buf[200];
    bsp_io_t io;
    float    ax = 0.0f, ay = 0.0f, az = 0.0f;
    float    gx = 0.0f, gy = 0.0f, gz = 0.0f;
    uint16_t dist;
    int      n;

    bsp_uart_write((const uint8_t *)hdr, (uint16_t)(sizeof(hdr) - 1u));

    for (;;) {
        io = bsp_read_io();

        bsp_sonar_trigger();
        wait_ms(70u);
        dist = bsp_sonar_read_mm();

        (void)bsp_imu_read(&ax, &ay, &az, &gx, &gy, &gz);

        n = sprintf(buf,
            "t=%lu sonar=%u ir=0x%02X obst=%u rear=%u light=%u temp=%u batt=%u "
            "ax=%d ay=%d az=%d gx=%d gy=%d gz=%d\r\n",
            (unsigned long)bsp_millis(),
            (unsigned)dist,
            (unsigned)io.ir_bits,
            (unsigned)io.obstacle,
            (unsigned)io.rear_table,
            (unsigned)bsp_adc_light(),
            (unsigned)bsp_adc_temp(),
            (unsigned)bsp_adc_batt_mv(),
            (int)(ax * 100.0f), (int)(ay * 100.0f), (int)(az * 100.0f),
            (int)(gx * 10.0f),  (int)(gy * 10.0f),  (int)(gz * 10.0f));

        if ((n > 0) && (n < (int)sizeof(buf))) {
            bsp_uart_write((const uint8_t *)buf, (uint16_t)n);
        }

        bsp_heartbeat_toggle();
        wait_ms(430u);
    }
}

/**
 * 电机持续测试（永不返回）
 *
 * 顺序: 左正 -> 左反 -> 右正 -> 右反 -> 双正 -> 双反 -> 停 1.5 秒
 * 每步 1 秒，占空比 25%（TEST_DUTY）
 */
void selftest_motor_forever(void)
{
    for (;;) {
        motors( TEST_DUTY,  0.0f,        1000u);   /* 左正 */
        motors(-TEST_DUTY,  0.0f,        1000u);   /* 左反 */
        motors( 0.0f,       TEST_DUTY,   1000u);   /* 右正 */
        motors( 0.0f,      -TEST_DUTY,   1000u);   /* 右反 */
        motors( TEST_DUTY,  TEST_DUTY,   1000u);   /* 双正 */
        motors(-TEST_DUTY, -TEST_DUTY,   1000u);   /* 双反 */

        bsp_heartbeat_toggle();
        wait_ms(1500u);
        bsp_heartbeat_toggle();
    }
}

/**
 * 编码器测试（永不返回）
 *
 * 指示方式（不需要串口）:
 *   车灯 LED (PA2): 左轮正转亮 / 反转灭
 *   心跳灯 (PC13): 每累计 280 个计数翻转一次（= 1/10 圈，一圈 2800）
 *
 * 手转左轮：
 *   往前转 -> 车灯亮，心跳灯快速闪
 *   往后转 -> 车灯灭，心跳灯快速闪
 *   完全不闪 -> 编码器没接对或没供电
 */
void selftest_encoder_forever(void)
{
    int32_t  dl;
    int32_t  blink_acc = 0;
    uint32_t t0;

    bsp_led(0);

    for (;;) {
        t0 = bsp_millis();
        while ((uint32_t)(bsp_millis() - t0) < 10u) {
            ;
        }

        /* 只读左编码器 (TIM2, PA0/PA1) */
        dl = bsp_encoder_delta(0u);

        /* 方向指示 */
        if (dl > 0) {
            bsp_led(1);
        } else if (dl < 0) {
            bsp_led(0);
        }

        /* 每 280 计数翻转一次心跳灯 */
        blink_acc += dl;
        if (blink_acc >= 280) {
            blink_acc -= 280;
            bsp_heartbeat_toggle();
        } else if (blink_acc <= -280) {
            blink_acc += 280;
            bsp_heartbeat_toggle();
        }
    }
}

/**
 * 超声波测试（永不返回）- 像倒车雷达
 *
 * 心跳灯闪烁间隔 = 距离 / 50 * 100 ms，限幅 100..2000 ms：
 *   1000 mm -> 每 2 秒闪一次
 *    500 mm -> 每 1 秒闪一次
 *    100 mm -> 每 0.2 秒闪一次（急促）
 *
 * 无回波（读到 0）: 心跳灯常灭
 * 距离 < 100 mm  : 车灯常亮
 */
void selftest_sonar_forever(void)
{
    uint16_t dist;
    uint32_t period;
    uint32_t last;
    uint8_t  state = 0u;

    bsp_led(0);
    bsp_heartbeat_set(0);
    last = bsp_millis();

    for (;;) {
        bsp_sonar_trigger();
        wait_ms(60u);
        dist = bsp_sonar_read_mm();

        if (dist == 0u) {
            /* 无回波 */
            bsp_heartbeat_set(0);
            bsp_led(0);
        } else {
            bsp_led((dist < 100u) ? 1u : 0u);

            period = ((uint32_t)dist / 50u) * 100u;
            if (period < 100u) {
                period = 100u;
            }
            if (period > 2000u) {
                period = 2000u;
            }

            if ((uint32_t)(bsp_millis() - last) >= period) {
                last = bsp_millis();
                state = (uint8_t)(state ^ 1u);
                bsp_heartbeat_set(state);
            }
        }
    }
}

/**
 * 5 路循迹测试（永不返回）
 *
 * 心跳灯每轮闪 N 次，N = 5 路里"看到白底"的路数（0..5）
 * 车灯常亮 = 五路全部看到白底
 *
 * 用法：模块放在白纸上应闪 5 次；某一路压到黑线上就少闪一次
 */
void selftest_track_forever(void)
{
    bsp_io_t io;
    uint8_t  bits;
    uint8_t  n;
    uint8_t  i;

    for (;;) {
        io   = bsp_read_io();
        bits = (uint8_t)(io.ir_bits & 0x1Fu);

        /* 统计 1 的个数 */
        n = 0u;
        for (i = 0u; i < 5u; i++) {
            if (bits & (uint8_t)(1u << i)) {
                n++;
            }
        }

        bsp_led((n == 5u) ? 1u : 0u);

        /* 先灭 600 ms 作为分隔 */
        bsp_heartbeat_set(0);
        wait_ms(600u);

        /* 闪 N 次 */
        for (i = 0u; i < n; i++) {
            bsp_heartbeat_set(1);
            wait_ms(150u);
            bsp_heartbeat_set(0);
            wait_ms(250u);
        }

        /* 间隔 */
        wait_ms(800u);
    }
}

/**
 * 开关量传感器测试（永不返回）
 *
 * 车灯 (PA2)    = FC-51 检测到前方有障碍（有遮挡 -> 亮）
 * 心跳灯 (PC13) = 车尾下视看到桌面（对着桌面 -> 亮，悬空 -> 灭）
 */
void selftest_digital_forever(void)
{
    bsp_io_t io;

    for (;;) {
        io = bsp_read_io();
        bsp_led(io.obstacle);              /* 前方障碍 */
        bsp_heartbeat_set(io.rear_table);  /* 车尾看到桌面 */
        wait_ms(20u);
    }
}

/**
 * MPU6050 测试（永不返回）
 *
 * 心跳灯 (PC13): 每秒翻转一次 = I2C 通信正常（能读到数据）
 *                不闪 = 通信失败（没接、地址错、没上拉）
 *
 * 车灯 (PA2):    板子倾斜超过阈值 -> 亮（模拟"被拿起"）
 *                平放 -> 灭
 */
void selftest_imu_forever(void)
{
    float    ax, ay, az, gx, gy, gz;
    uint32_t last_beat = 0u;
    int      ok;
    int      tilted;

    bsp_heartbeat_set(0);
    bsp_led(0);

    for (;;) {
        ok = (bsp_imu_read(&ax, &ay, &az, &gx, &gy, &gz) == 0) ? 1 : 0;

        if (ok) {
            /* 通信正常: 心跳灯每秒翻转 */
            if ((uint32_t)(bsp_millis() - last_beat) >= 1000u) {
                last_beat = bsp_millis();
                bsp_heartbeat_toggle();
            }

            tilted = ((ax > 0.35f) || (ax < -0.35f) ||
                      (ay > 0.35f) || (ay < -0.35f)) ? 1 : 0;
            bsp_led((uint8_t)tilted);
        } else {
            /* 通信失败: 两个灯都灭 */
            bsp_heartbeat_set(0);
            bsp_led(0);
        }

        wait_ms(20u);
    }
}

/**
 * 光敏 / 热敏测试（永不返回）
 *
 * 上电先采 20 次算基准，之后：
 *   车灯 (PA2)    = 光敏读数偏离基准 20% 以上（遮住探头就会亮）
 *   心跳灯 (PC13) = 热敏读数偏离基准 20% 以上（手捂/哈气就会亮）
 *
 * 不看方向，只判断"变了没有"，因为不同模块的极性可能相反。
 */
void selftest_adc_forever(void)
{
    uint32_t base_l = 0u;
    uint32_t base_t = 0u;
    uint32_t sum_l, sum_t;
    uint32_t dev_l, dev_t;
    uint16_t l, t;
    uint8_t  i;

    bsp_led(0);
    bsp_heartbeat_set(0);

    /* ---- 采基准 ---- */
    sum_l = 0u;
    sum_t = 0u;
    for (i = 0u; i < 20u; i++) {
        wait_ms(20u);
        sum_l += bsp_adc_light();
        sum_t += bsp_adc_temp();
    }
    base_l = sum_l / 20u;
    base_t = sum_t / 20u;

    /* 基准太小说明模块没接, 给个下限避免除零 */
    if (base_l < 50u)  { base_l = 50u; }
    if (base_t < 50u)  { base_t = 50u; }

    for (;;) {
        l = bsp_adc_light();
        t = bsp_adc_temp();

        /* 计算偏离百分比 */
        dev_l = ((l > base_l) ? (l - base_l) : (base_l - l)) * 100u / base_l;
        dev_t = ((t > base_t) ? (t - base_t) : (base_t - t)) * 100u / base_t;

        bsp_led((dev_l > 20u) ? 1u : 0u);
        bsp_heartbeat_set((dev_t > 20u) ? 1u : 0u);

        wait_ms(50u);
    }
}

/**
 * 电池电压测试（永不返回）
 *
 * 心跳灯每轮闪 N 次，N = 电池电压整数部分（8.4V -> 闪 8 次）
 * 车灯常亮 = 电压低于 7.0V（饿了）
 *
 * 对比方法：万用表量电池，8.36V 时应该闪 8 次
 */
void selftest_battery_forever(void)
{
    uint16_t mv;
    uint8_t  n;
    uint8_t  i;

    for (;;) {
        mv = bsp_adc_batt_mv();

        bsp_led((mv < 7000u) ? 1u : 0u);

        n = (uint8_t)(mv / 1000u);
        if (n > 12u) {
            n = 12u;
        }

        /* 先灭 800 ms 作为分隔 */
        bsp_heartbeat_set(0);
        wait_ms(800u);

        for (i = 0u; i < n; i++) {
            bsp_heartbeat_set(1);
            wait_ms(150u);
            bsp_heartbeat_set(0);
            wait_ms(200u);
        }

        wait_ms(800u);
    }
}
