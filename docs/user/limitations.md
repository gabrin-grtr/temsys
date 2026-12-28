# Limitations

## Scope Exclusions

* Distributed network consensus algorithms.
* Mission-specific state machines and application scheduling.
* Inverse kinematics, SLAM, and complete GNSS/INS navigation stacks.
* Transport protocols and serialization formats.
* Automatic filter coefficient design inside C modules.

## Technical Constraints

* `flt_biquad` expects externally computed coefficients normalized so `a0 == 1`.
* `ctrl_imc` models delay-free rational plants; combine with `ctrl_dtc` for dead-time compensation.
* `obs_kalman` supports fixed linear models of order 1, 2, and 3 only.
* `sig_spectral` real FFT requires a power-of-two length of at least 4.
* `sim/` and `temsys_studio` target host environments and are excluded from ESP-IDF component builds.
* Modules are not internally thread-safe; synchronize access when sharing a handle across tasks or interrupts.
