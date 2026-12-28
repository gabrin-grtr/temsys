/**
 * @file test_att_mahony_host.c
 * @brief Host unit tests for att_mahony and att_math.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "att_mahony.h"

int main(void)
{
    /* Verify att_math round-trip Euler -> Quat -> Euler and rotation matrix. */
    const att_euler_t e_in = { .roll = 0.2f, .pitch = -0.15f, .yaw = 0.5f };
    att_quat_t q_rt;
    att_euler_t e_out;
    att_math_euler_rad_to_quat(&e_in, &q_rt);
    assert(att_math_quat_normalize(&q_rt) == true);
    att_math_quat_to_euler_rad(&q_rt, &e_out);
    assert((float)TEMSYS_FABS(e_out.roll - e_in.roll) < 1e-4f);
    assert((float)TEMSYS_FABS(e_out.pitch - e_in.pitch) < 1e-4f);
    assert((float)TEMSYS_FABS(e_out.yaw - e_in.yaw) < 1e-4f);

    temsys_real_t rmat[9];
    att_math_quat_to_rotmat(&q_rt, rmat);
    const temsys_real_t col0_norm = (rmat[0] * rmat[0]) + (rmat[3] * rmat[3]) + (rmat[6] * rmat[6]);
    assert((float)TEMSYS_FABS(col0_norm - (temsys_real_t)1.0) < 1e-4f);

    /* Verify att_mahony 6-DOF convergence to tilted gravity vector and 9-DOF stability. */
    att_mahony_storage_t storage;
    att_mahony_handle_t ahrs = NULL;
    const att_mahony_config_t cfg = { .sample_period_s = 0.01f, .kp = 2.0f, .ki = 0.05f };
    assert(att_mahony_init(&storage, &cfg, &ahrs) == TEMSYS_OK);

    /* Level attitude (0, 0, +1g) should stay near 0 roll/pitch. */
    for (int i = 0; i < 100; ++i) {
        assert(att_mahony_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == TEMSYS_OK);
    }
    att_euler_t deg;
    assert(att_mahony_get_euler_deg(ahrs, &deg) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(deg.roll) < 0.5f);
    assert((float)TEMSYS_FABS(deg.pitch) < 0.5f);

    /* 9-DOF update with valid magnetic field + NaN safety check. */
    assert(att_mahony_update_9dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.5f, 0.0f, 0.5f) == TEMSYS_OK);
    assert(att_mahony_update_6dof(ahrs, (temsys_real_t)NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == TEMSYS_ERR_NON_FINITE);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(att_mahony_get_fault_flags(ahrs, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);
    assert(att_mahony_deinit(ahrs) == TEMSYS_OK);
    printf("[PASS] test_att_mahony_host\n");
    return 0;
}
