/**
 * @file sim_rls.c
 * @brief Recursive least squares estimator implementation.
 */

#include "sim_rls.h"
#include <string.h>

temsys_status_t sim_rls_init(sim_rls_t *rls,
                             size_t num_params,
                             temsys_real_t forgetting_factor,
                             temsys_real_t initial_cov)
{
    if (rls == NULL || num_params == 0u || num_params > SIM_RLS_MAX_PARAMS ||
        !TEMSYS_ISFINITE(forgetting_factor) || forgetting_factor <= (temsys_real_t)0.0 ||
        forgetting_factor > (temsys_real_t)1.0 ||
        !TEMSYS_ISFINITE(initial_cov) || initial_cov <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(rls, 0, sizeof(*rls));
    rls->num_params = num_params;
    rls->lambda = forgetting_factor;
    for (size_t i = 0u; i < num_params; ++i) {
        rls->p[i][i] = initial_cov;
    }
    rls->initialized = true;
    return TEMSYS_OK;
}

temsys_status_t sim_rls_update(sim_rls_t *rls,
                               const temsys_real_t *phi,
                               temsys_real_t y)
{
    if (rls == NULL || phi == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!rls->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    if (!TEMSYS_ISFINITE(y)) {
        return TEMSYS_ERR_NON_FINITE;
    }

    const size_t n = rls->num_params;
    temsys_real_t phi_sq = (temsys_real_t)0.0;
    for (size_t i = 0u; i < n; ++i) {
        if (!TEMSYS_ISFINITE(phi[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
        phi_sq += phi[i] * phi[i];
    }

    /* Freeze covariance under zero excitation to prevent 1/lambda windup. */
    if (phi_sq <= (temsys_real_t)1e-12) {
        return TEMSYS_OK;
    }

    temsys_real_t p_phi[SIM_RLS_MAX_PARAMS] = { 0 };
    temsys_real_t y_hat = (temsys_real_t)0.0;
    temsys_real_t denom = rls->lambda;

    for (size_t i = 0u; i < n; ++i) {
        y_hat += phi[i] * rls->theta[i];
        temsys_real_t acc = (temsys_real_t)0.0;
        for (size_t j = 0u; j < n; ++j) {
            acc += rls->p[i][j] * phi[j];
        }
        p_phi[i] = acc;
        denom += phi[i] * acc;
    }

    if (denom <= (temsys_real_t)1e-12) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t err = y - y_hat;
    const temsys_real_t inv_denom = (temsys_real_t)1.0 / denom;
    const temsys_real_t inv_lambda = (temsys_real_t)1.0 / rls->lambda;
    temsys_real_t k[SIM_RLS_MAX_PARAMS] = { 0 };

    for (size_t i = 0u; i < n; ++i) {
        k[i] = p_phi[i] * inv_denom;
        rls->theta[i] += k[i] * err;
    }

    temsys_real_t next_p[SIM_RLS_MAX_PARAMS][SIM_RLS_MAX_PARAMS] = { { 0 } };
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            next_p[i][j] = (rls->p[i][j] - (k[i] * p_phi[j])) * inv_lambda;
        }
    }
    const temsys_real_t max_cov = (temsys_real_t)1e6;
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = i; j < n; ++j) {
            temsys_real_t sym = (temsys_real_t)0.5 * (next_p[i][j] + next_p[j][i]);
            if (i == j) {
                sym = TEMSYS_CLAMP(sym, (temsys_real_t)0.0, max_cov);
            } else {
                sym = TEMSYS_CLAMP(sym, -max_cov, max_cov);
            }
            rls->p[i][j] = sym;
            rls->p[j][i] = sym;
        }
    }

    return TEMSYS_OK;
}

temsys_status_t sim_rls_get_params(const sim_rls_t *rls, temsys_real_t *out_theta)
{
    if (rls == NULL || out_theta == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!rls->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < rls->num_params; ++i) {
        out_theta[i] = rls->theta[i];
    }
    return TEMSYS_OK;
}
