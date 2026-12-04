/**
 * kinematics.c
 *
 *   v左 = v - w(rad/s) * B/2
 *   v右 = v + w(rad/s) * B/2
 *
 * 协议里 w 用的是 0.1 deg/s, 这里统一换算。
 */
#include "kinematics.h"

#define PI_F 3.14159265f

void kin_split(int16_t v, int16_t w_x10, float track_mm,
               float *v_left, float *v_right)
{
    float w_rad;
    float half_b;

    if (v_left == 0 || v_right == 0) {
        return;
    }

    /* 0.1 deg/s -> rad/s */
    w_rad  = ((float)w_x10 * 0.1f) * (PI_F / 180.0f);
    half_b = track_mm * 0.5f;

    *v_left  = (float)v - w_rad * half_b;
    *v_right = (float)v + w_rad * half_b;
}

void kin_unite(float v_left, float v_right, float track_mm,
               int16_t *v, int16_t *w_x10)
{
    float w_rad;

    if (v == 0 || w_x10 == 0) {
        return;
    }

    *v = (int16_t)((v_left + v_right) * 0.5f);

    if (track_mm <= 0.0f) {
        *w_x10 = 0;
        return;
    }

    w_rad  = (v_right - v_left) / track_mm;
    *w_x10 = (int16_t)(w_rad * (180.0f / PI_F) * 10.0f);
}

float kin_counts_to_mm_s(int32_t counts, float dt_s,
                         int32_t counts_per_rev, float wheel_dia_mm)
{
    float revs;
    float circumference;

    if (dt_s <= 0.0f || counts_per_rev <= 0) {
        return 0.0f;
    }

    revs = (float)counts / (float)counts_per_rev;
    circumference = PI_F * wheel_dia_mm;

    return (revs * circumference) / dt_s;
}
