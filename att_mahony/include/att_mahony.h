/**
 * @file att_mahony.h
 * @brief Mahony AHRS orientation estimator with PI gyroscope bias correction.
 */

#pragma once

#include "temsys_types.h"
#include "att_math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATT_MAHONY_DEFAULT_KP    ((temsys_real_t)1.0)
#define ATT_MAHONY_DEFAULT_KI    ((temsys_real_t)0.0)

#define ATT_MAHONY_CONFIG_DEFAULT(dt_s) \
    {                                   \
        .sample_period_s = (dt_s)       \
    }

typedef struct {
    temsys_real_t sample_period_s; /**< Sampling period [s], greater than 0 */
    temsys_real_t kp;              /**< Proportional gain, non-negative. Zero selects 1.0 */
    temsys_real_t ki;              /**< Integral bias gain, non-negative. Zero disables */
} att_mahony_config_t;

/** @cond INTERNAL */
struct att_mahony_t {
    att_quat_t q;
    temsys_real_t dt;
    temsys_real_t two_kp;
    temsys_real_t two_ki;
    temsys_real_t integral_fb_x;
    temsys_real_t integral_fb_y;
    temsys_real_t integral_fb_z;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct att_mahony_t att_mahony_storage_t;
typedef struct att_mahony_t *att_mahony_handle_t;
#define ATT_MAHONY_STORAGE_BYTES sizeof(att_mahony_storage_t)

temsys_status_t att_mahony_init(att_mahony_storage_t *storage,
                                const att_mahony_config_t *config,
                                att_mahony_handle_t *ret_ahrs);
temsys_status_t att_mahony_deinit(att_mahony_handle_t ahrs);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t att_mahony_create(const att_mahony_config_t *config, att_mahony_handle_t *ret_ahrs);
temsys_status_t att_mahony_destroy(att_mahony_handle_t ahrs);
#endif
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
