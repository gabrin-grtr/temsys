# Numerical Methods

| Module | Method | Key Detail |
| :--- | :--- | :--- |
| `flt_lpf` | Backward Euler | Guarantees smoothing factor in `(0, 1]` without `exp()` |
| `flt_ema` | Direct recurrence | Window mode maps `alpha = 2 / (N + 1)` |
| `flt_abg` | Constant-gain kinematic predictor | Statistical mode solves the Kalata cubic via Newton-Raphson |
| `flt_biquad` | Direct Form II Transposed | Selects a first-order update when `b2 == 0` and `a2 == 0` for all sections |
| `flt_notch` | Standard biquad notch | Parameterized by angular frequency and quality factor `Q` |
| `flt_diff` | Backward Euler | Reduces to raw finite difference when `filter_tau_s == 0` |
| `obs_kalman` | Joseph-form covariance update | Symmetrizes covariance after each step; optional rewind-and-repropagate history for delayed measurements |
| `obs_ekf` | Square-root EKF (scaled Givens QR and Potter update) | Propagates Cholesky factor `S` where `P = S * S^T` for numerical stability under single precision |
| `att_madgwick` | Gradient descent quaternion update | Skips accelerometer gradient when norm squared is near zero |
| `att_mahony` | PI error feedback on gyroscope | Normalizes quaternion via `att_math_quat_normalize()` |
| `ctrl_pid` | Parallel discrete PID | Derivative acts on measurement to avoid setpoint derivative kick |
| `ctrl_imc` | Tustin discretization | First-order and second-order incremental forms using saturated previous output |
| `ctrl_dtc` | Exact ZOH (FO) and RK4 (SO) | Circular buffer stores undelayed model outputs |
| `ctrl_leadlag` | Tustin discretization | Single pole and zero transformed with `s = (2/dt) * (1 - z^-1)/(1 + z^-1)` |
| `ctrl_autotune` | Describing function and two-point FOPDT | Relay hysteresis averaging and 28.3%/63.2% step crossing interpolation |
| `sim_plant` | ZOH (FO), RK4 (SO), Euler (integrator) | Discrete IIR uses explicit numerator and feedback buffers |
| `sim_rls` | Exponentially weighted RLS | Symmetrizes covariance matrix each step |
