# Stage 4 Verification Report: Real-Time Latency, Quality, Coverage, and Mutation (v0.7.0)

## Scope and Key Findings

Stage 4 evaluates deterministic execution latency (20,000 timed batches per kernel across 13 kernel modes), subnormal floating-point penalty, bit-exact reproducibility across `-O0`, `-O2`, and `-O3`, auto-vectorization diagnostics, McCabe cyclomatic complexity across all 373 C functions, `gcov` line and branch coverage, and isolated semantic mutation testing across 18 targeted mutants.

* **Commit:** `e3af1a7d1a9a6452e9ae56413a7ff541bccf6d0a` (`v0.7.0`)
* **Runners:** `audit/static/run_stage4.py` and `audit/mutation/run_mutation.py`

### Summary of Results

* **Optimization Reproducibility:** **13 / 13** kernel modes produced bit-identical output checksums across `-O0`, `-O2`, and `-O3`.
* **Subnormal Penalty:** `flt_ema` (`22.91 ns / 21.83 ns = 1.05x`) and `flt_biquad_2s` (`22.92 ns / 28.38 ns = 0.81x`) exhibit no measurable subnormal slowdown.
* **Auto-Vectorization (`-O3 -fopt-info-vec`):** 100 vectorized loops and basic blocks across `sig_*`, `flt_*`, `att_*`, and `ctrl_*`.
* **Cyclomatic Complexity:** Peak McCabe CC is **`26`** (`flt_abg_setup_instance` and `sim_sensor_init`), with **`27 / 373`** functions exceeding `15` (down from `28 / 372`; `obs_ekf_potter_update` fell below `16` after extracting `obs_ekf_potter_stage_commit`).
* **Structural Coverage (`gcov`):** **`62.17%`** line coverage (`4,785` total lines) and **`70.03%`** branch coverage (`3,584` total branches), including `83.28%` lines / `93.81%` branches in `obs_ekf.c` and `83.87%` lines / `91.53%` branches in `obs_kalman.c`.
* **Semantic Mutation Testing:** **`15 / 18`** (`83.33%`) applicable mutants killed (18 / 18 matched, including `M12_ctrl_pid_antiwindup_off`, `M16_obs_ekf_potter_sign`, `M17_obs_kalman_delayed_replay`, and `M18_obs_ekf_givens_sign`).

---

## Real-Time Kernel Latency (`float32 -O2`)

| Kernel | Mode | `p50` (ns) | `p95` (ns) | `p99` (ns) | `p99.9` (ns) | `max` (ns) | Checksum (`-O0`/`-O2`/`-O3`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `flt_ema` | normal | 21.83 | 29.47 | 37.11 | 511.81 | 2,300.39 | `000000003f86ebf0` (exact) |
| `flt_ema` | subnormal | 22.91 | 30.55 | 30.56 | 461.61 | 1,124.00 | `00000000001ffff9` (exact) |
| `flt_biquad_2s` | normal | 28.38 | 30.56 | 36.02 | 207.33 | 990.88 | `000000003f8781c0` (exact) |
| `flt_biquad_2s` | subnormal | 22.92 | 30.56 | 37.09 | 196.42 | 397.22 | `00000000001ffffb` (exact) |
| `flt_notch` | normal | 22.91 | 30.55 | 30.56 | 188.78 | 416.86 | `000000003f87bf40` (exact) |
| `flt_median_w9` | normal | 44.75 | 52.39 | 60.02 | 231.36 | 361.22 | `0000000041000000` (exact) |
| `obs_kalman_ca` | normal | 74.22 | 82.94 | 97.12 | 308.83 | 732.23 | `000000004097f288` (exact) |
| `obs_ekf_4d` | normal | 260.81 | 300.09 | 424.50 | 584.92 | 767.17 | `000000004102d9fa` (exact) |
| `att_madgwick_9dof` | normal | 89.48 | 102.58 | 111.31 | 352.48 | 647.12 | `00000000046f332d` (exact) |
| `att_mahony_9dof` | normal | 66.56 | 74.20 | 80.75 | 267.36 | 421.23 | `0000000004653820` (exact) |
| `ctrl_pid` | normal | 29.47 | 30.56 | 37.11 | 195.33 | 320.84 | `0000000041200000` (exact) |
| `ctrl_imc` | normal | 28.38 | 30.56 | 37.09 | 196.42 | 347.03 | `00000000466a090f` (exact) |
| `sig_rfft_256` | normal | 5,727.00 | 6,285.00 | 7,194.00 | 24,304.00 | 29,054.00 | `000000003f7f1ee5` (exact) |

---

## Semantic Mutation Testing Summary

| Mutant ID | File | Suite | Result | Extra Fails |
| :--- | :--- | :--- | :---: | :---: |
| `M01_att_math_quat_sign` | `core/include/att_math.h` | `audit_stage1` | Killed | 55,002 |
| `M02_sig_utils_welford_delta` | `sig_utils/src/sig_utils.c` | `audit_stage2` | Survived | 0 |
| `M03_sig_spectral_fft_sign` | `sig_spectral/src/sig_spectral.c` | `audit_stage2` | Killed | 787 |
| `M04_flt_ema_alpha_complement` | `flt_ema/src/flt_ema.c` | `audit_stage2` | Killed | 4,776 |
| `M05_flt_lpf_cutoff_denom` | `flt_lpf/src/flt_lpf.c` | `audit_stage2` | Killed | 1,137 |
| `M06_flt_biquad_a1_sign` | `flt_biquad/src/flt_biquad.c` | `audit_stage2` | Killed | 499 |
| `M07_flt_notch_q_scale` | `flt_notch/src/flt_notch.c` | `audit_stage2` | Survived | 0 |
| `M08_flt_diff_gain_sign` | `flt_diff/src/flt_diff.c` | `audit_stage2` | Killed | 1,600 |
| `M09_obs_kalman_joseph_drop_krk` | `obs_kalman/src/obs_kalman.c` | `audit_stage3` | Killed | 23 |
| `M10_obs_kalman_gate_disable` | `obs_kalman/src/obs_kalman.c` | `audit_stage3` | Killed | 1 |
| `M11_att_mahony_ki_sign` | `att_mahony/src/att_mahony.c` | `audit_stage3` | Survived | 0 |
| `M12_ctrl_pid_antiwindup_off` | `ctrl_pid/src/ctrl_pid.c` | `audit_stage3` | Killed | 1 |
| `M13_ctrl_imc_k2_sign` | `ctrl_imc/src/ctrl_imc.c` | `audit_stage3` | Killed | 201 |
| `M14_ctrl_leadlag_a1_sign` | `ctrl_leadlag/src/ctrl_leadlag.c` | `audit_stage3` | Killed | 199 |
| `M15_sim_rls_err_sign` | `sim/src/sim_rls.c` | `audit_stage3` | Killed | 2 |
| `M16_obs_ekf_potter_sign` | `obs_ekf/src/obs_ekf.c` | `audit_stage3` | Killed | 20 |
| `M17_obs_kalman_delayed_replay` | `obs_kalman/src/obs_kalman.c` | `audit_stage3` | Killed | 7 |
| `M18_obs_ekf_givens_sign` | `obs_ekf/src/obs_ekf.c` | `audit_stage3` | Killed | 20 |

---

## Active Findings (Stage 4)

### `AUD-027` (`S3` — Medium, Open) — Functions Exceeding McCabe Cyclomatic Complexity 15

* **Location:** 27 of 373 C functions across `flt_abg`, `sim/*`, `sig_*`, `att_madgwick`, `ctrl_*`, and `obs_kalman`
* **Criterion Violated:** `D9` maintainability and structural complexity threshold (`CC <= 15`)
* **Observed Evidence:** Peak cyclomatic complexity is `26` (`flt_abg_setup_instance` and `sim_sensor_init`), followed by `sig_utils_vote` (`25`), `att_madgwick_setup_instance` (`25`), `ctrl_autotune_validate_scalars` (`24`), `sim_bridge_run_control` (`23`), `ctrl_autotune_step` (`22`), `sim_plant_step` (`21`), `obs_kalman_update_step` (`21`), `sim_signal_validate` (`21`), `ctrl_pid_check_safety` (`20`), and `runner_args_valid` (`20`). All `obs_ekf` functions are now at `CC <= 15`.

---

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware. Optional hardware-counter and dynamic-binary profilers (`perf`, `valgrind`, `llvm-cov`, and `libtsan`) were not installed on the verification host.
