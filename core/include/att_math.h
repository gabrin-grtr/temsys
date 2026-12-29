/**
 * @file att_math.h
 * @brief Quaternion, Euler ZYX, and rotation matrix conversions.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    temsys_real_t q0; /**< Scalar w */
    temsys_real_t q1; /**< Vector x */
    temsys_real_t q2; /**< Vector y */
    temsys_real_t q3; /**< Vector z */
} att_quat_t;

typedef struct {
    temsys_real_t roll;  /**< Roll around body X [rad or deg] */
    temsys_real_t pitch; /**< Pitch around body Y [rad or deg] */
    temsys_real_t yaw;   /**< Yaw around body Z [rad or deg] */
} att_euler_t;

static inline bool att_math_quat_normalize(att_quat_t *q)
{
    if (q == NULL) {
        return false;
    }
    if (!TEMSYS_ISFINITE(q->q0) || !TEMSYS_ISFINITE(q->q1) ||
        !TEMSYS_ISFINITE(q->q2) || !TEMSYS_ISFINITE(q->q3)) {
        return false;
    }
    const temsys_real_t a0 = TEMSYS_FABS(q->q0);
    const temsys_real_t a1 = TEMSYS_FABS(q->q1);
    const temsys_real_t a2 = TEMSYS_FABS(q->q2);
    const temsys_real_t a3 = TEMSYS_FABS(q->q3);
    const temsys_real_t max_c = TEMSYS_FMAX(TEMSYS_FMAX(a0, a1), TEMSYS_FMAX(a2, a3));
    if (max_c <= (temsys_real_t)0.0) {
        return false;
    }
    const temsys_real_t s0 = q->q0 / max_c;
    const temsys_real_t s1 = q->q1 / max_c;
    const temsys_real_t s2 = q->q2 / max_c;
    const temsys_real_t s3 = q->q3 / max_c;
    const temsys_real_t norm = TEMSYS_SQRT((s0 * s0) + (s1 * s1) + (s2 * s2) + (s3 * s3));
    if (!TEMSYS_ISFINITE(norm) || norm <= (temsys_real_t)0.0) {
        return false;
    }
    const temsys_real_t inv_norm = (temsys_real_t)1.0 / norm;
    q->q0 = s0 * inv_norm;
    q->q1 = s1 * inv_norm;
    q->q2 = s2 * inv_norm;
    q->q3 = s3 * inv_norm;
    return true;
}

static inline void att_math_quat_to_euler_rad(const att_quat_t *q, att_euler_t *euler)
{
    if (q == NULL || euler == NULL) {
        return;
    }
    temsys_real_t sinp = (temsys_real_t)2.0 * ((q->q0 * q->q2) - (q->q3 * q->q1));
#if TEMSYS_USE_DOUBLE
    const temsys_real_t gimbal_limit = (temsys_real_t)1.0 - (temsys_real_t)1e-12;
#else
    const temsys_real_t gimbal_limit = (temsys_real_t)1.0 - (temsys_real_t)1e-6;
#endif
    if (sinp >= gimbal_limit) {
        euler->roll = (temsys_real_t)0.0;
        euler->pitch = TEMSYS_PI * (temsys_real_t)0.5;
        euler->yaw = (temsys_real_t)2.0 * TEMSYS_ATAN2(q->q3 - q->q1, q->q0 + q->q2);
        return;
    }
    if (sinp <= -gimbal_limit) {
        euler->roll = (temsys_real_t)0.0;
        euler->pitch = -TEMSYS_PI * (temsys_real_t)0.5;
        euler->yaw = (temsys_real_t)2.0 * TEMSYS_ATAN2(q->q3 + q->q1, q->q0 - q->q2);
        return;
    }

    const temsys_real_t sinr_cosp = (temsys_real_t)2.0 * ((q->q0 * q->q1) + (q->q2 * q->q3));
    const temsys_real_t cosr_cosp = (temsys_real_t)1.0 - ((temsys_real_t)2.0 * ((q->q1 * q->q1) + (q->q2 * q->q2)));
    euler->roll = TEMSYS_ATAN2(sinr_cosp, cosr_cosp);
    euler->pitch = TEMSYS_ASIN(sinp);

    const temsys_real_t siny_cosp = (temsys_real_t)2.0 * ((q->q0 * q->q3) + (q->q1 * q->q2));
    const temsys_real_t cosy_cosp = (temsys_real_t)1.0 - ((temsys_real_t)2.0 * ((q->q2 * q->q2) + (q->q3 * q->q3)));
    euler->yaw = TEMSYS_ATAN2(siny_cosp, cosy_cosp);
}

static inline void att_math_quat_to_euler_deg(const att_quat_t *q, att_euler_t *euler)
{
    if (q == NULL || euler == NULL) {
        return;
    }
    att_math_quat_to_euler_rad(q, euler);
    const temsys_real_t rad_to_deg = (temsys_real_t)180.0 / TEMSYS_PI;
    euler->roll *= rad_to_deg;
    euler->pitch *= rad_to_deg;
    euler->yaw *= rad_to_deg;
}

static inline void att_math_euler_rad_to_quat(const att_euler_t *euler, att_quat_t *q)
{
    if (euler == NULL || q == NULL) {
        return;
    }
    const temsys_real_t cr = TEMSYS_COS(euler->roll * (temsys_real_t)0.5);
    const temsys_real_t sr = TEMSYS_SIN(euler->roll * (temsys_real_t)0.5);
    const temsys_real_t cp = TEMSYS_COS(euler->pitch * (temsys_real_t)0.5);
    const temsys_real_t sp = TEMSYS_SIN(euler->pitch * (temsys_real_t)0.5);
    const temsys_real_t cy = TEMSYS_COS(euler->yaw * (temsys_real_t)0.5);
    const temsys_real_t sy = TEMSYS_SIN(euler->yaw * (temsys_real_t)0.5);

    q->q0 = (cr * cp * cy) + (sr * sp * sy);
    q->q1 = (sr * cp * cy) - (cr * sp * sy);
    q->q2 = (cr * sp * cy) + (sr * cp * sy);
    q->q3 = (cr * cp * sy) - (sr * sp * cy);
}

/**
 * @brief Convert unit quaternion to row-major 3x3 body-to-world rotation matrix.
 */
static inline void att_math_quat_to_rotmat(const att_quat_t *q, temsys_real_t out_r[9])
{
    if (q == NULL || out_r == NULL) {
        return;
    }
    const temsys_real_t q0q0 = q->q0 * q->q0;
    const temsys_real_t q1q1 = q->q1 * q->q1;
    const temsys_real_t q2q2 = q->q2 * q->q2;
    const temsys_real_t q3q3 = q->q3 * q->q3;
    const temsys_real_t q0q1 = q->q0 * q->q1;
    const temsys_real_t q0q2 = q->q0 * q->q2;
    const temsys_real_t q0q3 = q->q0 * q->q3;
    const temsys_real_t q1q2 = q->q1 * q->q2;
    const temsys_real_t q1q3 = q->q1 * q->q3;
    const temsys_real_t q2q3 = q->q2 * q->q3;

    out_r[0] = q0q0 + q1q1 - q2q2 - q3q3;
    out_r[1] = (temsys_real_t)2.0 * (q1q2 - q0q3);
    out_r[2] = (temsys_real_t)2.0 * (q1q3 + q0q2);

    out_r[3] = (temsys_real_t)2.0 * (q1q2 + q0q3);
    out_r[4] = q0q0 - q1q1 + q2q2 - q3q3;
    out_r[5] = (temsys_real_t)2.0 * (q2q3 - q0q1);

    out_r[6] = (temsys_real_t)2.0 * (q1q3 - q0q2);
    out_r[7] = (temsys_real_t)2.0 * (q2q3 + q0q1);
    out_r[8] = q0q0 - q1q1 - q2q2 + q3q3;
}

#ifdef __cplusplus
}
#endif
