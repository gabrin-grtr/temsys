/**
 * @file att_mahony_priv.h
 * @brief Private state for att_mahony.
 */

#pragma once

#include "att_mahony.h"

struct att_mahony_t {
    temsys_real_t dt;
    temsys_real_t two_kp;
    temsys_real_t two_ki;
    att_quat_t q;
    temsys_real_t integral_fb_x;
    temsys_real_t integral_fb_y;
    temsys_real_t integral_fb_z;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(att_mahony_storage_t) >= sizeof(struct att_mahony_t), att_mahony_storage_size);
