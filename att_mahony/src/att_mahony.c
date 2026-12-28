/**
 * @file att_mahony.c
 * @brief Mahony AHRS orientation estimator implementation.
 */

#include "att_mahony.h"
#include "att_mahony_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t att_mahony_setup(struct att_mahony_t *dev, const att_mahony_config_t *config)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->kp) || config->kp < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->ki) || config->ki < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dt = config->sample_period_s;
    const temsys_real_t kp = (config->kp > (temsys_real_t)0.0) ? config->kp : ATT_MAHONY_DEFAULT_KP;
    dev->two_kp = (temsys_real_t)2.0 * kp;
    dev->two_ki = (temsys_real_t)2.0 * config->ki;
    dev->q.q0 = (temsys_real_t)1.0;
    dev->q.q1 = (temsys_real_t)0.0;
    dev->q.q2 = (temsys_real_t)0.0;
    dev->q.q3 = (temsys_real_t)0.0;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_init(att_mahony_storage_t *storage,
                                const att_mahony_config_t *config,
                                att_mahony_handle_t *ret_ahrs)
{
    if (storage == NULL || config == NULL || ret_ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct att_mahony_t *dev = (struct att_mahony_t *)(void *)storage->bytes;
    dev->owns_struct = false;

    const temsys_status_t status = att_mahony_setup(dev, config);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_ahrs = dev;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_deinit(att_mahony_handle_t ahrs)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ahrs->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t att_mahony_create(const att_mahony_config_t *config, att_mahony_handle_t *ret_ahrs)
{
    if (config == NULL || ret_ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct att_mahony_t *dev = (struct att_mahony_t *)calloc(1u, sizeof(struct att_mahony_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    dev->owns_struct = true;
    const temsys_status_t status = att_mahony_setup(dev, config);
    if (status != TEMSYS_OK) {
        free(dev);
        return status;
    }

    *ret_ahrs = dev;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_destroy(att_mahony_handle_t ahrs)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ahrs->is_initialized = false;
    free(ahrs);
    return TEMSYS_OK;
}
#endif

temsys_status_t att_mahony_reset(att_mahony_handle_t ahrs)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ahrs->q.q0 = (temsys_real_t)1.0;
    ahrs->q.q1 = (temsys_real_t)0.0;
    ahrs->q.q2 = (temsys_real_t)0.0;
    ahrs->q.q3 = (temsys_real_t)0.0;
    ahrs->integral_fb_x = (temsys_real_t)0.0;
    ahrs->integral_fb_y = (temsys_real_t)0.0;
    ahrs->integral_fb_z = (temsys_real_t)0.0;
    ahrs->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_get_fault_flags(att_mahony_handle_t ahrs, temsys_fault_flags_t *out_flags)
{
    if (ahrs == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = ahrs->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_clear_fault_flags(att_mahony_handle_t ahrs)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ahrs->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

static void att_mahony_integrate(struct att_mahony_t *ahrs,
                                 temsys_real_t gx, temsys_real_t gy, temsys_real_t gz,
                                 temsys_real_t half_ex, temsys_real_t half_ey, temsys_real_t half_ez)
{
    if (ahrs->two_ki > (temsys_real_t)0.0) {
        ahrs->integral_fb_x += ahrs->two_ki * half_ex * ahrs->dt;
        ahrs->integral_fb_y += ahrs->two_ki * half_ey * ahrs->dt;
        ahrs->integral_fb_z += ahrs->two_ki * half_ez * ahrs->dt;
        gx += ahrs->integral_fb_x;
        gy += ahrs->integral_fb_y;
        gz += ahrs->integral_fb_z;
    }

    gx += ahrs->two_kp * half_ex;
    gy += ahrs->two_kp * half_ey;
    gz += ahrs->two_kp * half_ez;

    const temsys_real_t half_dt = (temsys_real_t)0.5 * ahrs->dt;
    gx *= half_dt;
    gy *= half_dt;
    gz *= half_dt;

    const temsys_real_t q0 = ahrs->q.q0;
    const temsys_real_t q1 = ahrs->q.q1;
    const temsys_real_t q2 = ahrs->q.q2;
    const temsys_real_t q3 = ahrs->q.q3;

    ahrs->q.q0 += (-q1 * gx) - (q2 * gy) - (q3 * gz);
    ahrs->q.q1 += (q0 * gx) + (q2 * gz) - (q3 * gy);
    ahrs->q.q2 += (q0 * gy) - (q1 * gz) + (q3 * gx);
    ahrs->q.q3 += (q0 * gz) + (q1 * gy) - (q2 * gx);

    if (!att_math_quat_normalize(&ahrs->q)) {
        ahrs->q.q0 = (temsys_real_t)1.0;
        ahrs->q.q1 = (temsys_real_t)0.0;
        ahrs->q.q2 = (temsys_real_t)0.0;
        ahrs->q.q3 = (temsys_real_t)0.0;
    }
}

temsys_status_t att_mahony_update_6dof(att_mahony_handle_t ahrs,
                                       temsys_real_t gx, temsys_real_t gy, temsys_real_t gz,
                                       temsys_real_t ax, temsys_real_t ay, temsys_real_t az)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(gx) || !TEMSYS_ISFINITE(gy) || !TEMSYS_ISFINITE(gz) ||
        !TEMSYS_ISFINITE(ax) || !TEMSYS_ISFINITE(ay) || !TEMSYS_ISFINITE(az)) {
        ahrs->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("att_mahony", ahrs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    temsys_real_t half_ex = (temsys_real_t)0.0;
    temsys_real_t half_ey = (temsys_real_t)0.0;
    temsys_real_t half_ez = (temsys_real_t)0.0;

    const temsys_real_t a_norm_sq = (ax * ax) + (ay * ay) + (az * az);
    if (a_norm_sq > (temsys_real_t)1e-12) {
        const temsys_real_t inv_a = (temsys_real_t)1.0 / TEMSYS_SQRT(a_norm_sq);
        ax *= inv_a;
        ay *= inv_a;
        az *= inv_a;

        const temsys_real_t q0 = ahrs->q.q0;
        const temsys_real_t q1 = ahrs->q.q1;
        const temsys_real_t q2 = ahrs->q.q2;
        const temsys_real_t q3 = ahrs->q.q3;

        /* Estimated direction of gravity. */
        const temsys_real_t half_vx = (q1 * q3) - (q0 * q2);
        const temsys_real_t half_vy = (q0 * q1) + (q2 * q3);
        const temsys_real_t half_vz = (q0 * q0) - (temsys_real_t)0.5 + (q3 * q3);

        half_ex = (ay * half_vz) - (az * half_vy);
        half_ey = (az * half_vx) - (ax * half_vz);
        half_ez = (ax * half_vy) - (ay * half_vx);
    }

    att_mahony_integrate(ahrs, gx, gy, gz, half_ex, half_ey, half_ez);
    return TEMSYS_OK;
}

temsys_status_t att_mahony_update_9dof(att_mahony_handle_t ahrs,
                                       temsys_real_t gx, temsys_real_t gy, temsys_real_t gz,
                                       temsys_real_t ax, temsys_real_t ay, temsys_real_t az,
                                       temsys_real_t mx, temsys_real_t my, temsys_real_t mz)
{
    if (ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(gx) || !TEMSYS_ISFINITE(gy) || !TEMSYS_ISFINITE(gz) ||
        !TEMSYS_ISFINITE(ax) || !TEMSYS_ISFINITE(ay) || !TEMSYS_ISFINITE(az) ||
        !TEMSYS_ISFINITE(mx) || !TEMSYS_ISFINITE(my) || !TEMSYS_ISFINITE(mz)) {
        ahrs->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("att_mahony", ahrs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t m_norm_sq = (mx * mx) + (my * my) + (mz * mz);
    if (m_norm_sq <= (temsys_real_t)1e-12) {
        return att_mahony_update_6dof(ahrs, gx, gy, gz, ax, ay, az);
    }

    const temsys_real_t a_norm_sq = (ax * ax) + (ay * ay) + (az * az);
    temsys_real_t half_ex = (temsys_real_t)0.0;
    temsys_real_t half_ey = (temsys_real_t)0.0;
    temsys_real_t half_ez = (temsys_real_t)0.0;

    if (a_norm_sq > (temsys_real_t)1e-12) {
        const temsys_real_t inv_a = (temsys_real_t)1.0 / TEMSYS_SQRT(a_norm_sq);
        const temsys_real_t inv_m = (temsys_real_t)1.0 / TEMSYS_SQRT(m_norm_sq);
        ax *= inv_a; ay *= inv_a; az *= inv_a;
        mx *= inv_m; my *= inv_m; mz *= inv_m;

        const temsys_real_t q0 = ahrs->q.q0;
        const temsys_real_t q1 = ahrs->q.q1;
        const temsys_real_t q2 = ahrs->q.q2;
        const temsys_real_t q3 = ahrs->q.q3;

        const temsys_real_t q0q0 = q0 * q0;
        const temsys_real_t q0q1 = q0 * q1;
        const temsys_real_t q0q2 = q0 * q2;
        const temsys_real_t q0q3 = q0 * q3;
        const temsys_real_t q1q1 = q1 * q1;
        const temsys_real_t q1q2 = q1 * q2;
        const temsys_real_t q1q3 = q1 * q3;
        const temsys_real_t q2q2 = q2 * q2;
        const temsys_real_t q2q3 = q2 * q3;
        const temsys_real_t q3q3 = q3 * q3;

        /* Reference direction of Earth's magnetic field. */
        const temsys_real_t hx = (temsys_real_t)2.0 * ((mx * ((temsys_real_t)0.5 - q2q2 - q3q3)) +
                                                        (my * (q1q2 - q0q3)) + (mz * (q1q3 + q0q2)));
        const temsys_real_t hy = (temsys_real_t)2.0 * ((mx * (q1q2 + q0q3)) +
                                                        (my * ((temsys_real_t)0.5 - q1q1 - q3q3)) +
                                                        (mz * (q2q3 - q0q1)));
        const temsys_real_t bx = TEMSYS_SQRT((hx * hx) + (hy * hy));
        const temsys_real_t bz = (temsys_real_t)2.0 * ((mx * (q1q3 - q0q2)) + (my * (q2q3 + q0q1)) +
                                                        (mz * ((temsys_real_t)0.5 - q1q1 - q2q2)));

        const temsys_real_t half_vx = q1q3 - q0q2;
        const temsys_real_t half_vy = q0q1 + q2q3;
        const temsys_real_t half_vz = q0q0 - (temsys_real_t)0.5 + q3q3;

        const temsys_real_t half_wx = (bx * ((temsys_real_t)0.5 - q2q2 - q3q3)) + (bz * (q1q3 - q0q2));
        const temsys_real_t half_wy = (bx * (q1q2 - q0q3)) + (bz * (q0q1 + q2q3));
        const temsys_real_t half_wz = (bx * (q0q2 + q1q3)) + (bz * ((temsys_real_t)0.5 - q1q1 - q2q2));

        half_ex = ((ay * half_vz) - (az * half_vy)) + ((my * half_wz) - (mz * half_wy));
        half_ey = ((az * half_vx) - (ax * half_vz)) + ((mz * half_wx) - (mx * half_wz));
        half_ez = ((ax * half_vy) - (ay * half_vx)) + ((mx * half_wy) - (my * half_wx));
    }

    att_mahony_integrate(ahrs, gx, gy, gz, half_ex, half_ey, half_ez);
    return TEMSYS_OK;
}

temsys_status_t att_mahony_get_quaternion(att_mahony_handle_t ahrs, att_quat_t *q)
{
    if (ahrs == NULL || q == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *q = ahrs->q;
    return TEMSYS_OK;
}

temsys_status_t att_mahony_get_euler_rad(att_mahony_handle_t ahrs, att_euler_t *euler)
{
    if (ahrs == NULL || euler == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    att_math_quat_to_euler_rad(&ahrs->q, euler);
    return TEMSYS_OK;
}

temsys_status_t att_mahony_get_euler_deg(att_mahony_handle_t ahrs, att_euler_t *euler)
{
    if (ahrs == NULL || euler == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ahrs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    att_math_quat_to_euler_deg(&ahrs->q, euler);
    return TEMSYS_OK;
}
