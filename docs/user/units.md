# Units and Conventions

Temsys separates fixed physical units (time, frequency, angle, percentage, and decibels) from signal-dependent symbols chosen by the caller for each process or actuator variable.

## Fixed Units

| Unit | Meaning | Typical Field |
| :--- | :--- | :--- |
| `s` | Time in seconds | Sample period, time constant, dwell time |
| `Hz` | Frequency in hertz | Sample rate, cutoff or notch frequency |
| `rad/s` | Angular frequency in radians per second | Natural frequency |
| `rad` | Angle in radians | Phase offset |
| `%` | Percentage | Overshoot metric |
| `dB` | Decibels | SNR gain metric |

## Signal-Dependent Symbols

| Symbol | Meaning | Example Physical Units |
| :--- | :--- | :--- |
| `meas` | Measured or controlled process variable | `°C`, `m`, `rad/s` |
| `ctrl` | Control or actuator output | `V`, `%`, `N·m` |
| `sig` | Signal where input and output share one unit | Sensor stream, setpoint profile |
| `state` | State vector component in a general observer | `m`, `m/s`, `rad`, `°C` |

## Counts and Dimensionless Quantities

| Notation | Meaning | Typical Field |
| :--- | :--- | :--- |
| `channels` | Parallel signal channel count | `dim` |
| `states` | State vector dimension | `dim` in `obs_ekf` |
| `samples` | Discrete sample count or window length | Ring buffer length, delay steps |
| `stages` | Cascaded filter section count | Biquad section count |
| `cycles` | Complete oscillation cycle count | Relay autotune cycles |
| `dimensionless` | Unitless gain, ratio, or normalized parameter | `alpha`, `beta`, `Q`, `gate_sigma`, biquad coefficients |

## Compound Units

Compound expressions omit internal spaces. Multiplication uses the middot (`·`), and powers use Unicode superscripts (`²`, `³`, and `⁵`).

| Unit | Meaning | Typical Field |
| :--- | :--- | :--- |
| `meas/ctrl` | Process change per unit actuator input | `plant_gain` in `ctrl_imc`, `ctrl_dtc` |
| `ctrl/meas` | Actuator output per unit error | `kp` in `ctrl_pid` |
| `ctrl/(meas·s)` | Integral gain | `ki` in `ctrl_pid` |
| `ctrl·s/meas` | Derivative gain | `kd` in `ctrl_pid` |
| `ctrl/s` | Actuator slew-rate limit | `max_rate_per_s` in `ctrl_pid`, `ctrl_imc` |
| `sig/s` | Signal rate limit | `max_rise_rate_per_s`, `max_fall_rate_per_s` |
| `sig/s²` | Signal acceleration limit | `max_accel_per_s2` |
| `meas²` | Signal variance | `measurement_noise` in `flt_abg`, position entry of `initial_cov` in `obs_kalman` |
| `meas²/s` | Random-walk process noise intensity | `process_noise` in `obs_kalman` (1D) |
| `meas²/s²` | Maneuverability scale | `maneuverability` in `flt_abg` |
| `meas²/s³` | Constant-velocity process noise intensity | `process_noise` in `obs_kalman` (CV) |
| `meas²/s⁵` | Constant-acceleration process noise intensity | `process_noise` in `obs_kalman` (CA) |
| `state/√s` | Process noise standard deviation intensity | `process_noise_std` in `obs_ekf` |

## Dimensional Consistency

Choose one physical unit for each `meas`, `ctrl`, or `sig` signal in a loop and express every related gain, limit, threshold, hysteresis band, and variance in those same units.

For example, in a thermal loop where `meas` is `°C` and `ctrl` is `%` duty cycle:

* `hysteresis` in `ctrl_onoff` is expressed in `°C` (`meas`).
* `kp` in `ctrl_pid` is expressed in `%/°C` (`ctrl/meas`).
* `plant_gain` in `ctrl_imc` is expressed in `°C/%` (`meas/ctrl`).
