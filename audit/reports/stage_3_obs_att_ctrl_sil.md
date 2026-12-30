# Stage 3 Verification Report: Observers, Attitude, Control, and SIL (v0.7.0)

## Scope and Key Findings

Stage 3 verifies `obs_kalman` (including `obs_kalman_update_delayed` out-of-order replay, ring-buffer wraparound, and boundary-timestamp updates), `obs_ekf` (4D nonlinear range–bearing tracking, 6D zero-process-noise conditioning, callback containment, scaled Givens QR, and staged atomic Potter updates), `att_madgwick`, `att_mahony`, all seven `ctrl_*` modules, closed-loop RK4 Software-in-the-Loop (SIL) plants, and `sim_*` modules (`sim_signal`, `sim_plant`, `sim_sensor`, `sim_metrics`, `sim_rls`, and `sim_runner`).

* **Commit:** `e3af1a7d1a9a6452e9ae56413a7ff541bccf6d0a` (`v0.7.0`)
* **Volume Executed:** 4,049 cases and 19,904 assertions (`float32` static with `--wrap=malloc`) and 4,051 cases and 19,910 assertions (`float64` dynamic with ASan and UBSan)
* **Reproduction Target:** `audit_stage3` built from `audit/CMakeLists.txt`

### Summary of Results

All **19,904 / 19,904** assertions (`float32` static with `--wrap=malloc`) and **19,910 / 19,910** assertions (`float64` dynamic with ASan and UBSan) passed with zero failures. Zero active findings remain in Stage 3.

| Suite | `f32` Cases | `f32` Pass / Fail | `f64` Cases | `f64` Pass / Fail | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `obs_kalman` (incl. delayed replay) | 20 | 9,683 / 0 | 21 | 9,686 / 0 | `AUD-028` and `AUD-032` resolved; zero failures |
| `obs_ekf` (4D/6D/faults/overflow) | 8 | 960 / 0 | 9 | 963 / 0 | `AUD-029` and `AUD-033` resolved; zero failures |
| `att_madgwick_mahony` | 4,003 | 8,017 / 0 | 4,003 | 8,017 / 0 | `AUD-024` resolved; `mh_bias_reject_roll` passes (`0.194° <= 0.25°` at `N = 8,000` / `40.0 s`) |
| `ctrl_suite` (all 7 modules) | 9 | 620 / 0 | 9 | 620 / 0 | `AUD-023` resolved; zero failures |
| `sil_and_autotune` | 4 | 16 / 0 | 4 | 16 / 0 | `AUD-025` resolved; `sil_inverted_pendulum_stabilized` passes (`<= 1.0e-3 rad` at `N = 3,000` / `15.0 s`) |
| `sim_modules` | 5 | 608 / 0 | 5 | 608 / 0 | `AUD-026` resolved; zero failures |

---

## Verified Resolutions in Stage 3

### Resolved Since `ff75ed9`

* **`AUD-033` (`S1`):** `obs_ekf_potter_stage_commit` (`obs_ekf/src/obs_ekf.c:414-455`) stages `x_next[i] = ekf->x[i] + (k_nu * sv[i])`, `sij`, and `row_sq` into `ekf->work` and validates finiteness before committing any update to `ekf->x` or `ekf->s`. Both the `float32` (`initial_std = 1e18f`, `H = [1e-18f, 0, 0, 0]`, `z = 1e30f`) and `float64` (`1e150`, `1e-150`, `1e250`) overflow reproducers now return `TEMSYS_ERR_NON_FINITE`, set `TEMSYS_FAULT_NON_FINITE_INPUT`, and preserve prior state and covariance bit-for-bit.

### Resolved Previously in v0.7.0

* **`AUD-028` (`S1`):** `obs_kalman_hist_insert_and_replay` preserves consecutive out-of-order delayed updates, interleaved in-order updates, full-ring wraparound boundary updates, and same-timestamp delayed pairs.
* **`AUD-029` (`S1`):** `obs_ekf_predict` scaled Givens QR rejects overflowing Jacobians (`F`) and process noise (`Q`) while preserving prior state and covariance.
* **`AUD-032` (`S4`):** `obs_kalman_update_delayed` with `delay_s = NaN` returns `TEMSYS_ERR_NON_FINITE` and sets `TEMSYS_FAULT_NON_FINITE_INPUT`.
* **`AUD-023`–`AUD-026` (`S1`/`S2`):** `ctrl_ramp` zero overshoot, `att_madgwick` left-handed remap rejection, `ctrl_autotune` FOPDT accuracy (`<= 0.85%`), and `sim_rls` 5,000-step zero-excitation covariance stability.

---

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware.
