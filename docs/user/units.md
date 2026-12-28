# Units and Conventions

Temsys modules operate on physical quantities without hardcoding specific SI prefixes for process or actuator signals. All documentation and public headers use the closed set of unit tokens below.

## Standard Unit Tokens

| Token | Meaning | Examples |
| :--- | :--- | :--- |
| `meas` | Measured or controlled process variable | `°C`, `m`, `rad/s` |
| `ctrl` | Control or actuator output | `V`, `%`, `N·m` |
| `sig` | Generic signal where input and output share one unit | Sensor stream, setpoint profile |
| `s` | Time in seconds | Sample period, time constant, dwell time |
| `Hz` | Frequency in hertz (`1/s`) | Sample rate, cutoff or notch frequency |
| `rad/s` | Angular frequency in radians per second | Natural frequency |
| `rad` | Angle in radians | Phase offset |
| `channels` | Parallel signal channel count | `dim` |
| `samples` | Discrete sample count or window length | Ring buffer length, delay steps |
| `stages` | Cascaded filter section count | Biquad section count |
| `dimensionless` | Unitless gain, ratio, or normalized parameter | `alpha`, `beta`, `Q`, `gate_sigma` |
| `enum` | Mode selector | Model or initialization mode |
| `struct` | Nested configuration or mapping rule | Axis remapping |
| `array` | Normalized coefficient table | Biquad sections |

## Compound Notation

Compound units omit internal spaces. They use middot (`·`) for multiplication and Unicode superscripts (`²`, `³`, and `⁵`) for powers.

| Unit | Meaning | Typical Field |
| :--- | :--- | :--- |
| `meas/ctrl` | Process change per unit actuator input | `plant_gain` in `ctrl_imc`, `ctrl_dtc` |
| `ctrl/meas` | Actuator output per unit error | `kp` in `ctrl_pid` |
| `ctrl/(meas·s)` | Integral gain | `ki` in `ctrl_pid` |
| `ctrl·s/meas` | Derivative gain | `kd` in `ctrl_pid` |
| `ctrl/s` | Actuator slew-rate limit | `max_rate_per_s` in `ctrl_pid`, `ctrl_imc` |
| `sig/s` | Signal rate limit | `max_rise_rate_per_s`, `max_fall_rate_per_s` |
| `sig/s²` | Signal acceleration limit | `max_accel_per_s2` |
| `meas²` | Signal variance | `measurement_noise` in `flt_abg`, `initial_cov` in `obs_kalman` |
| `meas²/s` | Random-walk process noise intensity | `process_noise` in `obs_kalman` (1D) |
| `meas²/s²` | Maneuverability scale | `maneuverability` in `flt_abg` |
| `meas²/s³` | Constant-velocity process noise intensity | `process_noise` in `obs_kalman` (CV) |
| `meas²/s⁵` | Constant-acceleration process noise intensity | `process_noise` in `obs_kalman` (CA) |

## Dimensional Consistency

Choose one physical unit for each `meas`, `ctrl`, or `sig` signal in a loop and express every related gain, limit, threshold, hysteresis band, and variance in those same units.

For example, in a thermal loop where `meas` is `°C` and `ctrl` is `%` duty cycle:

* `hysteresis` in `ctrl_onoff` is expressed in `°C` (`meas`).
* `kp` in `ctrl_pid` is expressed in `%/°C` (`ctrl/meas`).
* `plant_gain` in `ctrl_imc` is expressed in `°C/%` (`meas/ctrl`).

## Format Rules

* Markdown parameter tables display unit tokens in plain text.
* Public C headers enclose the same unit tokens in square brackets, for example `[meas]`, `[ctrl/meas]`, or `[sig/s²]`.
