/**
 * @file att_madgwick.c
 * @brief Madgwick AHRS orientation estimator implementation.
 */

#include "att_madgwick.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t att_madgwick_setup_instance(struct att_madgwick_t *ahrs,
                                                   const att_madgwick_config_t *config)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!TEMSYS_ISFINITE(config->beta) || config->beta < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    ahrs->sample_period_s = config->sample_period_s;
    ahrs->beta = (config->beta == (temsys_real_t)0.0) ? ATT_MADGWICK_DEFAULT_BETA : config->beta;

    if (config->remap.x_axis.sign == 0 &&
        config->remap.y_axis.sign == 0 &&
        config->remap.z_axis.sign == 0) {
        ahrs->remap.x_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_X, 1 };
        ahrs->remap.y_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Y, 1 };
        ahrs->remap.z_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Z, 1 };
    } else {
        const int ax = (int)config->remap.x_axis.source_axis;
        const int ay = (int)config->remap.y_axis.source_axis;
        const int az = (int)config->remap.z_axis.source_axis;
        const int sx = (int)config->remap.x_axis.sign;
        const int sy = (int)config->remap.y_axis.sign;
        const int sz = (int)config->remap.z_axis.sign;

        if (ax < 0 || ax > 2 || ay < 0 || ay > 2 || az < 0 || az > 2 ||
            ax == ay || ay == az || ax == az ||
            (sx != 1 && sx != -1) || (sy != 1 && sy != -1) || (sz != 1 && sz != -1)) {
            return TEMSYS_ERR_INVALID_ARG;
        }

        int m[3][3] = { { 0 } };
        m[0][ax] = sx;
        m[1][ay] = sy;
        m[2][az] = sz;
        const int det = (m[0][0] * ((m[1][1] * m[2][2]) - (m[1][2] * m[2][1]))) -
                        (m[0][1] * ((m[1][0] * m[2][2]) - (m[1][2] * m[2][0]))) +
                        (m[0][2] * ((m[1][0] * m[2][1]) - (m[1][1] * m[2][0])));
        if (det != 1) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        ahrs->remap = config->remap;
    }

    ahrs->q.q0 = (temsys_real_t)1.0;
    ahrs->q.q1 = (temsys_real_t)0.0;
    ahrs->q.q2 = (temsys_real_t)0.0;
    ahrs->q.q3 = (temsys_real_t)0.0;
    ahrs->fault_flags = TEMSYS_FAULT_NONE;
    ahrs->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t att_madgwick_init(att_madgwick_storage_t *storage,
                                  const att_madgwick_config_t *config,
                                  att_madgwick_handle_t *ret_ahrs)
{
    if (storage == NULL || config == NULL || ret_ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct att_madgwick_t *ahrs = storage;
    ahrs->owns_struct = false;

    const temsys_status_t status = att_madgwick_setup_instance(ahrs, config);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_ahrs = ahrs;
    return TEMSYS_OK;
}

temsys_status_t att_madgwick_deinit(att_madgwick_handle_t ahrs)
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
temsys_status_t att_madgwick_create(const att_madgwick_config_t *config, att_madgwick_handle_t *ret_ahrs)
{
    if (config == NULL || ret_ahrs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct att_madgwick_t *ahrs = (struct att_madgwick_t *)calloc(1u, sizeof(struct att_madgwick_t));
    if (ahrs == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    ahrs->owns_struct = true;
    const temsys_status_t status = att_madgwick_setup_instance(ahrs, config);
    if (status != TEMSYS_OK) {
        free(ahrs);
        return status;
    }

    *ret_ahrs = ahrs;
    return TEMSYS_OK;
}

temsys_status_t att_madgwick_destroy(att_madgwick_handle_t ahrs)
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

temsys_status_t att_madgwick_reset(att_madgwick_handle_t ahrs)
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
    ahrs->fault_flags = TEMSYS_FAULT_NONE;

    return TEMSYS_OK;
}

temsys_status_t att_madgwick_get_fault_flags(att_madgwick_handle_t ahrs, temsys_fault_flags_t *out_flags)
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

temsys_status_t att_madgwick_clear_fault_flags(att_madgwick_handle_t ahrs)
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

temsys_status_t att_madgwick_remap_vector(const att_madgwick_axis_remap_t *remap,
                                          const temsys_real_t in_vec[3],
                                          temsys_real_t out_vec[3])
{
    if (remap == NULL || in_vec == NULL || out_vec == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const att_madgwick_axis_rule_t rules[3] = {
        remap->x_axis,
        remap->y_axis,
        remap->z_axis
    };

    for (int i = 0; i < 3; ++i) {
        const int src = (int)rules[i].source_axis;
        if (src < 0 || src > 2) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        const temsys_real_t s = (rules[i].sign < 0) ? (temsys_real_t)-1.0 : (temsys_real_t)1.0;
        out_vec[i] = s * in_vec[src];
    }

    return TEMSYS_OK;
}

temsys_status_t att_madgwick_update_6dof(att_madgwick_handle_t ahrs,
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
        temsys_port_notify_fault("att_madgwick", ahrs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t raw_gyro[3] = { gx, gy, gz };
    const temsys_real_t raw_accel[3] = { ax, ay, az };
    temsys_real_t body_gyro[3];
    temsys_real_t body_accel[3];

    att_madgwick_remap_vector(&ahrs->remap, raw_gyro, body_gyro);
    att_madgwick_remap_vector(&ahrs->remap, raw_accel, body_accel);

    gx = body_gyro[0];
    gy = body_gyro[1];
    gz = body_gyro[2];
    ax = body_accel[0];
    ay = body_accel[1];
    az = body_accel[2];

    temsys_real_t q0 = ahrs->q.q0;
    temsys_real_t q1 = ahrs->q.q1;
    temsys_real_t q2 = ahrs->q.q2;
    temsys_real_t q3 = ahrs->q.q3;

    temsys_real_t qDot0 = (temsys_real_t)0.5 * ((-q1 * gx) - (q2 * gy) - (q3 * gz));
    temsys_real_t qDot1 = (temsys_real_t)0.5 * (( q0 * gx) + (q2 * gz) - (q3 * gy));
    temsys_real_t qDot2 = (temsys_real_t)0.5 * (( q0 * gy) - (q1 * gz) + (q3 * gx));
    temsys_real_t qDot3 = (temsys_real_t)0.5 * (( q0 * gz) + (q1 * gy) - (q2 * gx));

    /* Skip accelerometer gradient when norm is near zero to avoid division by zero in free-fall. */
    const temsys_real_t accel_norm_sq = (ax * ax) + (ay * ay) + (az * az);
    if (accel_norm_sq > (temsys_real_t)1e-6) {
        const temsys_real_t recip_accel_norm = (temsys_real_t)1.0 / TEMSYS_SQRT(accel_norm_sq);
        ax *= recip_accel_norm;
        ay *= recip_accel_norm;
        az *= recip_accel_norm;

        const temsys_real_t _2q0 = (temsys_real_t)2.0 * q0;
        const temsys_real_t _2q1 = (temsys_real_t)2.0 * q1;
        const temsys_real_t _2q2 = (temsys_real_t)2.0 * q2;
        const temsys_real_t _2q3 = (temsys_real_t)2.0 * q3;
        const temsys_real_t _4q0 = (temsys_real_t)4.0 * q0;
        const temsys_real_t _4q1 = (temsys_real_t)4.0 * q1;
        const temsys_real_t _4q2 = (temsys_real_t)4.0 * q2;
        const temsys_real_t _8q1 = (temsys_real_t)8.0 * q1;
        const temsys_real_t _8q2 = (temsys_real_t)8.0 * q2;
        const temsys_real_t q0q0 = q0 * q0;
        const temsys_real_t q1q1 = q1 * q1;
        const temsys_real_t q2q2 = q2 * q2;
        const temsys_real_t q3q3 = q3 * q3;

        temsys_real_t s0 = (_4q0 * q2q2) + (_2q2 * ax) + (_4q0 * q1q1) - (_2q1 * ay);
        temsys_real_t s1 = (_4q1 * q3q3) - (_2q3 * ax) + ((temsys_real_t)4.0 * q0q0 * q1) - (_2q0 * ay) - _4q1 + (_8q1 * q1q1) + (_8q1 * q2q2) + (_4q1 * az);
        temsys_real_t s2 = ((temsys_real_t)4.0 * q0q0 * q2) + (_2q0 * ax) + (_4q2 * q3q3) - (_2q3 * ay) - _4q2 + (_8q2 * q1q1) + (_8q2 * q2q2) + (_4q2 * az);
        temsys_real_t s3 = ((temsys_real_t)4.0 * q1q1 * q3) - (_2q1 * ax) + ((temsys_real_t)4.0 * q2q2 * q3) - (_2q2 * ay);

        const temsys_real_t s_norm_sq = (s0 * s0) + (s1 * s1) + (s2 * s2) + (s3 * s3);
        if (s_norm_sq > (temsys_real_t)1e-8) {
            const temsys_real_t recip_s_norm = (temsys_real_t)1.0 / TEMSYS_SQRT(s_norm_sq);
            s0 *= recip_s_norm;
            s1 *= recip_s_norm;
            s2 *= recip_s_norm;
            s3 *= recip_s_norm;

            qDot0 -= ahrs->beta * s0;
            qDot1 -= ahrs->beta * s1;
            qDot2 -= ahrs->beta * s2;
            qDot3 -= ahrs->beta * s3;
        }
    }

    const temsys_real_t dt = ahrs->sample_period_s;
    ahrs->q.q0 = q0 + (qDot0 * dt);
    ahrs->q.q1 = q1 + (qDot1 * dt);
    ahrs->q.q2 = q2 + (qDot2 * dt);
    ahrs->q.q3 = q3 + (qDot3 * dt);

    if (!att_math_quat_normalize(&ahrs->q)) {
        ahrs->q.q0 = q0;
        ahrs->q.q1 = q1;
        ahrs->q.q2 = q2;
        ahrs->q.q3 = q3;
    }

    return TEMSYS_OK;
}

temsys_status_t att_madgwick_update_9dof(att_madgwick_handle_t ahrs,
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
        temsys_port_notify_fault("att_madgwick", ahrs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t raw_gyro[3] = { gx, gy, gz };
    const temsys_real_t raw_accel[3] = { ax, ay, az };
    const temsys_real_t raw_mag[3] = { mx, my, mz };
    temsys_real_t body_gyro[3];
    temsys_real_t body_accel[3];
    temsys_real_t body_mag[3];

    att_madgwick_remap_vector(&ahrs->remap, raw_gyro, body_gyro);
    att_madgwick_remap_vector(&ahrs->remap, raw_accel, body_accel);
    att_madgwick_remap_vector(&ahrs->remap, raw_mag, body_mag);

    gx = body_gyro[0]; gy = body_gyro[1]; gz = body_gyro[2];
    ax = body_accel[0]; ay = body_accel[1]; az = body_accel[2];
    mx = body_mag[0]; my = body_mag[1]; mz = body_mag[2];

    const temsys_real_t mag_norm_sq = (mx * mx) + (my * my) + (mz * mz);
    if (mag_norm_sq < (temsys_real_t)1e-6) {
        return att_madgwick_update_6dof(ahrs, gx, gy, gz, ax, ay, az);
    }

    temsys_real_t q0 = ahrs->q.q0;
    temsys_real_t q1 = ahrs->q.q1;
    temsys_real_t q2 = ahrs->q.q2;
    temsys_real_t q3 = ahrs->q.q3;

    temsys_real_t qDot0 = (temsys_real_t)0.5 * ((-q1 * gx) - (q2 * gy) - (q3 * gz));
    temsys_real_t qDot1 = (temsys_real_t)0.5 * (( q0 * gx) + (q2 * gz) - (q3 * gy));
    temsys_real_t qDot2 = (temsys_real_t)0.5 * (( q0 * gy) - (q1 * gz) + (q3 * gx));
    temsys_real_t qDot3 = (temsys_real_t)0.5 * (( q0 * gz) + (q1 * gy) - (q2 * gx));

    const temsys_real_t accel_norm_sq = (ax * ax) + (ay * ay) + (az * az);
    if (accel_norm_sq > (temsys_real_t)1e-6) {
        const temsys_real_t recip_accel_norm = (temsys_real_t)1.0 / TEMSYS_SQRT(accel_norm_sq);
        ax *= recip_accel_norm;
        ay *= recip_accel_norm;
        az *= recip_accel_norm;

        const temsys_real_t recip_mag_norm = (temsys_real_t)1.0 / TEMSYS_SQRT(mag_norm_sq);
        mx *= recip_mag_norm;
        my *= recip_mag_norm;
        mz *= recip_mag_norm;

        const temsys_real_t _2q0mx = (temsys_real_t)2.0 * q0 * mx;
        const temsys_real_t _2q0my = (temsys_real_t)2.0 * q0 * my;
        const temsys_real_t _2q0mz = (temsys_real_t)2.0 * q0 * mz;
        const temsys_real_t _2q1mx = (temsys_real_t)2.0 * q1 * mx;
        const temsys_real_t _2q0 = (temsys_real_t)2.0 * q0;
        const temsys_real_t _2q1 = (temsys_real_t)2.0 * q1;
        const temsys_real_t _2q2 = (temsys_real_t)2.0 * q2;
        const temsys_real_t _2q3 = (temsys_real_t)2.0 * q3;
        const temsys_real_t _2q0q2 = (temsys_real_t)2.0 * q0 * q2;
        const temsys_real_t _2q2q3 = (temsys_real_t)2.0 * q2 * q3;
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

        const temsys_real_t hx = (mx * q0q0) - (_2q0my * q3) + (_2q0mz * q2) + (mx * q1q1) + (_2q1 * my * q2) + (_2q1 * mz * q3) - (mx * q2q2) - (mx * q3q3);
        const temsys_real_t hy = (_2q0mx * q3) + (my * q0q0) - (_2q0mz * q1) + (_2q1mx * q2) - (my * q1q1) + (my * q2q2) + (_2q2 * mz * q3) - (my * q3q3);
        const temsys_real_t _2bx = TEMSYS_SQRT((hx * hx) + (hy * hy));
        const temsys_real_t _2bz = (-_2q0mx * q2) + (_2q0my * q1) + (mz * q0q0) + (_2q1mx * q3) - (mz * q1q1) + (_2q2 * my * q3) - (mz * q2q2) + (mz * q3q3);
        const temsys_real_t _4bx = (temsys_real_t)2.0 * _2bx;
        const temsys_real_t _4bz = (temsys_real_t)2.0 * _2bz;

        const temsys_real_t half = (temsys_real_t)0.5;
        const temsys_real_t two = (temsys_real_t)2.0;
        const temsys_real_t four = (temsys_real_t)4.0;

        temsys_real_t s0 = (-_2q2 * ((two * q1q3) - _2q0q2 - ax))
                         + (_2q1 * ((two * q0q1) + _2q2q3 - ay))
                         - (_2bz * q2 * ((_2bx * (half - q2q2 - q3q3)) + (_2bz * (q1q3 - q0q2)) - mx))
                         + (((-_2bx * q3) + (_2bz * q1)) * ((_2bx * (q1q2 - q0q3)) + (_2bz * (q0q1 + q2q3)) - my))
                         + (_2bx * q2 * ((_2bx * (q0q2 + q1q3)) + (_2bz * (half - q1q1 - q2q2)) - mz));
        temsys_real_t s1 = (_2q3 * ((two * q1q3) - _2q0q2 - ax))
                         + (_2q0 * ((two * q0q1) + _2q2q3 - ay))
                         - (four * q1 * ((temsys_real_t)1.0 - (two * q1q1) - (two * q2q2) - az))
                         + (_2bz * q3 * ((_2bx * (half - q2q2 - q3q3)) + (_2bz * (q1q3 - q0q2)) - mx))
                         + (((_2bx * q2) + (_2bz * q0)) * ((_2bx * (q1q2 - q0q3)) + (_2bz * (q0q1 + q2q3)) - my))
                         + (((_2bx * q3) - (_4bz * q1)) * ((_2bx * (q0q2 + q1q3)) + (_2bz * (half - q1q1 - q2q2)) - mz));
        temsys_real_t s2 = (-_2q0 * ((two * q1q3) - _2q0q2 - ax))
                         + (_2q3 * ((two * q0q1) + _2q2q3 - ay))
                         - (four * q2 * ((temsys_real_t)1.0 - (two * q1q1) - (two * q2q2) - az))
                         + (((-_4bx * q2) - (_2bz * q0)) * ((_2bx * (half - q2q2 - q3q3)) + (_2bz * (q1q3 - q0q2)) - mx))
                         + (((_2bx * q1) + (_2bz * q3)) * ((_2bx * (q1q2 - q0q3)) + (_2bz * (q0q1 + q2q3)) - my))
                         + (((_2bx * q0) - (_4bz * q2)) * ((_2bx * (q0q2 + q1q3)) + (_2bz * (half - q1q1 - q2q2)) - mz));
        temsys_real_t s3 = (_2q1 * ((two * q1q3) - _2q0q2 - ax))
                         + (_2q2 * ((two * q0q1) + _2q2q3 - ay))
                         + (((-_4bx * q3) + (_2bz * q1)) * ((_2bx * (half - q2q2 - q3q3)) + (_2bz * (q1q3 - q0q2)) - mx))
                         + (((-_2bx * q0) + (_2bz * q2)) * ((_2bx * (q1q2 - q0q3)) + (_2bz * (q0q1 + q2q3)) - my))
                         + (_2bx * q1 * ((_2bx * (q0q2 + q1q3)) + (_2bz * (half - q1q1 - q2q2)) - mz));

        const temsys_real_t s_norm_sq = (s0 * s0) + (s1 * s1) + (s2 * s2) + (s3 * s3);
        if (s_norm_sq > (temsys_real_t)1e-8) {
            const temsys_real_t recip_s_norm = (temsys_real_t)1.0 / TEMSYS_SQRT(s_norm_sq);
            s0 *= recip_s_norm;
            s1 *= recip_s_norm;
            s2 *= recip_s_norm;
            s3 *= recip_s_norm;

            qDot0 -= ahrs->beta * s0;
            qDot1 -= ahrs->beta * s1;
            qDot2 -= ahrs->beta * s2;
            qDot3 -= ahrs->beta * s3;
        }
    }

    const temsys_real_t dt = ahrs->sample_period_s;
    ahrs->q.q0 = q0 + (qDot0 * dt);
    ahrs->q.q1 = q1 + (qDot1 * dt);
    ahrs->q.q2 = q2 + (qDot2 * dt);
    ahrs->q.q3 = q3 + (qDot3 * dt);

    if (!att_math_quat_normalize(&ahrs->q)) {
        ahrs->q.q0 = q0;
        ahrs->q.q1 = q1;
        ahrs->q.q2 = q2;
        ahrs->q.q3 = q3;
    }

    return TEMSYS_OK;
}

temsys_status_t att_madgwick_get_quaternion(att_madgwick_handle_t ahrs, att_quat_t *q)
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

temsys_status_t att_madgwick_get_euler_rad(att_madgwick_handle_t ahrs, att_euler_t *euler)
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

temsys_status_t att_madgwick_get_euler_deg(att_madgwick_handle_t ahrs, att_euler_t *euler)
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
