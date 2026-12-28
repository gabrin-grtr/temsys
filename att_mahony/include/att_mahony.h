/**
 * @file att_mahony.h
 * @brief Mahony AHRS orientation estimator (6-DOF IMU and 9-DOF MARG)
 *        with explicit PI gyro-bias correction.
 */

#pragma once

#include "temsys_types.h"
#include "att_math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATT_MAHONY_STORAGE_BYTES 128u
#define ATT_MAHONY_DEFAULT_KP    ((temsys_real_t)1.0)
#define ATT_MAHONY_DEFAULT_KI    ((temsys_real_t)0.0)

#define ATT_MAHONY_CONFIG_DEFAULT(dt_s) \
    {                                   \
        .sample_period_s = (dt_s)       \
    }

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[ATT_MAHONY_STORAGE_BYTES];
} att_mahony_storage_t;

typedef struct {
    temsys_real_t sample_period_s; /**< Sampling period [s] (> 0) */
    temsys_real_t kp;              /**< Proportional gain (>= 0; 0 defaults to 1.0) */
    temsys_real_t ki;              /**< Integral gyro-bias gain (>= 0; 0 disables integral) */
} att_mahony_config_t;

typedef struct att_mahony_t *att_mahony_handle_t;

temsys_status_t att_mahony_init(att_mahony_storage_t *storage,
                                const att_mahony_config_t *config,
                                att_mahony_handle_t *ret_ahrs);
temsys_status_t att_mahony_deinit(att_mahony_handle_t ahrs);
temsys_status_t att_mahony_reset(att_mahony_handle_t ahrs);
temsys_status_t att_mahony_get_fault_flags(att_mahony_handle_t ahrs, temsys_fault_flags_t *out_flags);
temsys_status_t att_mahony_clear_fault_flags(att_mahony_handle_t ahrs);

temsys_status_t att_mahony_update_6dof(att_mahony_handle_t ahrs,
                                       temsys_real_t gx, temsys_real_t gy, temsys_real_t gz,
                                       temsys_real_t ax, temsys_real_t ay, temsys_real_t az);

temsys_status_t att_mahony_update_9dof(att_mahony_handle_t ahrs,
                                       temsys_real_t gx, temsys_real_t gy, temsys_real_t gz,
                                       temsys_real_t ax, temsys_real_t ay, temsys_real_t az,
                                       temsys_real_t mx, temsys_real_t my, temsys_real_t mz);

temsys_status_t att_mahony_get_quaternion(att_mahony_handle_t ahrs, att_quat_t *q);
temsys_status_t att_mahony_get_euler_rad(att_mahony_handle_t ahrs, att_euler_t *euler);
temsys_status_t att_mahony_get_euler_deg(att_mahony_handle_t ahrs, att_euler_t *euler);

#ifdef __cplusplus
}
#endif
