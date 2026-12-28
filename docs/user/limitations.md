# Limitations

* `flt_biquad` expects externally computed coefficients normalized so `a0 == 1`.
* `ctrl_imc` models delay-free rational plants; combine with `ctrl_dtc` for dead-time compensation.
* `obs_kalman` supports linear models of order 1, 2, and 3.
* `sig_spectral` real FFT requires a power-of-two length of at least 4.
* `sim/` and `temsys_studio` target host environments only.
* Module handles are not synchronized internally; protect shared handles across tasks or interrupts.
