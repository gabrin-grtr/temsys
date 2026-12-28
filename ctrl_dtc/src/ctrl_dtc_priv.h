/**
 * @file ctrl_dtc_priv.h
 * @brief Private state for ctrl_dtc.
 */

#pragma once

#include "ctrl_dtc.h"

struct ctrl_dtc_t {
    ctrl_dtc_model_t model;
    temsys_real_t dt;
    temsys_real_t kp;
    /* First-order exact ZOH coeffs. */
    temsys_real_t fo_a;
    temsys_real_t fo_b;
    /* Second-order parameters. */
    temsys_real_t wn_sq;
    temsys_real_t two_zeta_wn;
    /* Mismatch filter coeff: d_filt = alpha * d_filt + (1 - alpha) * d. */
    temsys_real_t mismatch_alpha;
    /* Internal states. */
    temsys_real_t ym;
    temsys_real_t dym;
    temsys_real_t mismatch_filt;
    size_t delay_steps;
    size_t buf_len;
    size_t head;
    temsys_real_t *delay_buf;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_dtc_storage_t) >= sizeof(struct ctrl_dtc_t), ctrl_dtc_storage_size);
