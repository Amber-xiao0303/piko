/**
 * kinematics.h - 差速轮运动学换算
 */
#ifndef XIAOPAO_KINEMATICS_H
#define XIAOPAO_KINEMATICS_H

#include <stdint.h>

/* v(mm/s), w(0.1 deg/s) -> 左右轮线速度(mm/s) */
void kin_split(int16_t v, int16_t w_x10, float track_mm,
               float *v_left, float *v_right);

/* 左右轮线速度 -> v(mm/s), w(0.1 deg/s) */
void kin_unite(float v_left, float v_right, float track_mm,
               int16_t *v, int16_t *w_x10);

/* 编码器计数增量 -> 轮速 mm/s */
float kin_counts_to_mm_s(int32_t counts, float dt_s,
                         int32_t counts_per_rev, float wheel_dia_mm);

#endif /* XIAOPAO_KINEMATICS_H */
