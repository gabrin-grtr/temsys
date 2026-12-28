/**
 * @file sim_rls.h
 * @brief Lightweight Recursive Least Squares (RLS) estimator (1 to 2 parameters)
 *        for laboratory plant identification inside sim/.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_RLS_MAX_PARAMS 2u

typedef struct {
    size_t num_params;
    temsys_real_t lambda;
    temsys_real_t theta[SIM_RLS_MAX_PARAMS];
    temsys_real_t p[SIM_RLS_MAX_PARAMS][SIM_RLS_MAX_PARAMS];
    bool initialized;
} sim_rls_t;

temsys_status_t sim_rls_init(sim_rls_t *rls,
                             size_t num_params,
                             temsys_real_t forgetting_factor,
                             temsys_real_t initial_cov);

temsys_status_t sim_rls_update(sim_rls_t *rls,
                               const temsys_real_t *phi,
                               temsys_real_t y);

temsys_status_t sim_rls_get_params(const sim_rls_t *rls, temsys_real_t *out_theta);

#ifdef __cplusplus
}
#endif
