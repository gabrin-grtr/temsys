# Stage 1 Verification Report: Core Primitives and Harness Calibration (v0.7.0)

## Scope and Key Findings

Stage 1 verifies `core` primitives (`temsys_types.h`, `temsys_port.h`, and `att_math.h`), inline signal primitives in `sig_utils.h`, and harness calibration across representative modules in both `float32` static mode with linker heap trapping and `float64` dynamic mode with ASan and UBSan.

* **Commit:** `e3af1a7d1a9a6452e9ae56413a7ff541bccf6d0a` (`v0.7.0`)
* **Cases Executed:** 5,023 test cases, 130,032 assertions per precision profile
* **Reproduction Target:** `audit_stage1` built from `audit/CMakeLists.txt`

### Summary of Results

All **130,032 / 130,032** assertions passed in both `float32` static mode (`worst_abs = 3.338e-06`, `worst_rel = 3.072e-04`) and `float64` dynamic mode (`worst_abs = 8.417e-15`, `worst_rel = 1.338e-12`). Zero new findings were recorded. All five Stage 1 findings from v0.6.0 (`AUD-010`, `AUD-011`, `AUD-012`, `AUD-013`, and `AUD-014`) are resolved.

| Precision Profile | Cases | Assertions | Passed | Failed | Worst Abs Error | Worst Rel Error |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `float32` static (`--wrap=malloc`) | 5,023 | 130,032 | 130,032 | 0 | `3.338e-06` | `3.072e-04` |
| `float64` dynamic (ASan and UBSan) | 5,023 | 130,032 | 130,032 | 0 | `8.417e-15` | `1.338e-12` |

### Verified Resolutions From v0.6.0

* **`AUD-010` (`S0`):** `sig_utils_wrap_pi` now terminates in bounded $O(1)$ time on `+Inf`, `-Inf`, `+1e9f`, and `-1e9f` in both precisions.
* **`AUD-011` (`S1`):** `att_math_quat_to_euler_rad` preserves orientation at gimbal lock (`pitch = ±pi/2`) within Tier A tolerances in both precisions.
* **`AUD-012` (`S2`):** `att_math_quat_normalize` normalizes valid quaternions scaled to `1e-7` and `1e20` without underflow rejection or intermediate overflow.
* **`AUD-013` (`S2`):** `sig_utils_envelope` remains finite on `1e25f` (`float32`) and `1e200` (`float64`).
* **`AUD-014` (`S3`):** `TEMSYS_CLAMP` routes through inline `temsys_clamp()` with single argument evaluation.

---

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware.
