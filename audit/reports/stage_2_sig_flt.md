# Stage 2 Verification Report: Signal Processing and Discrete Filters (v0.7.0)

## Scope and Key Findings

Stage 2 verifies all 10 signal-processing and discrete-filter modules (`sig_utils`, `sig_spectral`, `flt_ema`, `flt_lpf`, `flt_abg`, `flt_median`, `flt_biquad`, `flt_notch`, `flt_complementary`, and `flt_diff`) against `long double` reference oracles, IEEE 754 boundary matrices, 1,000,000-step soak runs, and 20,000-iteration randomized corner fuzzing.

* **Commit:** `e3af1a7d1a9a6452e9ae56413a7ff541bccf6d0a` (`v0.7.0`)
* **Volume Executed:** 42,858 test cases and 38,744 assertions per precision profile (`float32` static with linker heap trap and `float64` dynamic with ASan and UBSan)
* **Reproduction Target:** `audit_stage2` built from `audit/CMakeLists.txt`

### Summary of Results

All **38,744 / 38,744** assertions passed in both `float32` static mode and `float64` dynamic ASan/UBSan mode. Zero new findings were recorded. All eight Stage 2 findings from v0.6.0 (`AUD-015` through `AUD-022`) are resolved.

| Module | Cases | Checks | `f32` Pass / Fail | `f32` Worst Rel Err | `f64` Pass / Fail | `f64` Worst Rel Err |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `sig_utils` | 20,254 | 21,165 | 21,165 / 0 | `1.833e-04` | 21,165 / 0 | `1.898e-08` |
| `sig_spectral` | 48 | 965 | 965 / 0 | `1.556e-04` | 965 / 0 | `3.893e-13` |
| `flt_ema` | 6 | 6,060 | 6,060 / 0 | `5.922e-05` | 6,060 / 0 | `2.090e-13` |
| `flt_lpf` | 8 | 2,808 | 2,808 / 0 | `4.460e-05` | 2,808 / 0 | `1.447e-13` |
| `flt_abg` | 506 | 517 | 517 / 0 | `9.594e-05` | 517 / 0 | `3.769e-14` |
| `flt_median` | 1,009 | 1,958 | 1,958 / 0 | `0.000e+00` | 1,958 / 0 | `0.000e+00` |
| `flt_biquad` | 502 | 1,002 | 1,002 / 0 | `1.743e-05` | 1,002 / 0 | `3.715e-14` |
| `flt_notch` | 19 | 55 | 55 / 0 | `2.152e-05` | 55 / 0 | `1.028e-05` |
| `flt_complementary` | 501 | 1,001 | 1,001 / 0 | `1.455e-05` | 1,001 / 0 | `4.975e-14` |
| `flt_diff` | 4 | 3,208 | 3,208 / 0 | `3.633e-04` | 3,208 / 0 | `3.630e-04` |
| Soak (10⁶) and Fuzz (20k) | 20,001 | 2 | 2 / 0 | `0.000e+00` | 2 / 0 | `0.000e+00` |

### Verified Resolutions From v0.6.0

* **`AUD-015` (`S0`):** `flt_abg` statistical mode now produces Jury-stable gains and remains bounded across the entire `maneuverability` sweep (`1e-3..1e4`) on 500-step constant inputs.
* **`AUD-016` (`S1`):** `sig_spectral_goertzel_get_magnitude` returns exact DC amplitude (`1.0` on constant `1.0`).
* **`AUD-017` (`S1`):** `sig_utils_deadzone` propagates `NaN` instead of returning `0.0`.
* **`AUD-018`–`AUD-022` (`S2`/`S3`):** `sig_spectral_rfft_peak_freq` handles `NaN` in bin 1; `sig_utils_unwrap_step` stays within drift bounds over 20,000 steps; `sig_utils_stats_update` avoids RMS overflow on `1e25f`/`1e200`; `flt_biquad_init` rejects unstable poles (`a2 = 1.5`); and `flt_lpf_init` rejects cutoff frequencies above Nyquist.

---

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware.
