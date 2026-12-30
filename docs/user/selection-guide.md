# Selection Guide

Choose the smallest module that satisfies your signal, estimation, or control requirement.

## Filtering

| Requirement | Module |
| :--- | :--- |
| Smooth high-frequency noise using a cutoff frequency in Hz | `flt_lpf` |
| Smooth readings using an equivalent window length in samples | `flt_ema` |
| Remove isolated outlier spikes while preserving sharp steps | `flt_median` |
| Attenuate one known resonance or mains frequency | `flt_notch` |
| Run higher-order low-pass, high-pass, band-pass, or shelf sections | `flt_biquad` |
| Combine one slow stable source with one fast drifting source | `flt_complementary` |
| Estimate a band-limited derivative of a noisy signal | `flt_diff` |

## State and Attitude Estimation

| Requirement | Module |
| :--- | :--- |
| Track position, velocity, and acceleration with constant gains | `flt_abg` |
| Fuse asynchronous or delayed linear sensors with outlier gating | `obs_kalman` |
| Estimate nonlinear states up to 6 dimensions with square-root covariance | `obs_ekf` |
| Estimate 3D orientation using gradient descent | `att_madgwick` |
| Estimate 3D orientation using PI gyroscope bias correction | `att_mahony` |

## Signal Utilities and Spectral Analysis

| Requirement | Module |
| :--- | :--- |
| Clamp, deadzone, wrap angles, unwrap phase, or compute I/Q frequency | `sig_utils` |
| Compute incremental mean, variance, RMS, minimum, and maximum | `sig_utils` |
| Vote across redundant sensor channels or detect mean shifts | `sig_utils` |
| Measure energy at one target frequency | `sig_spectral` (Goertzel) |
| Compute a power-of-two real magnitude spectrum | `sig_spectral` (RFFT) |

## Control

| Requirement | Module |
| :--- | :--- |
| General feedback loop with feedforward and optional external derivative | `ctrl_pid` |
| Model-based regulation of first-order or second-order plants | `ctrl_imc` |
| Compensate dominant transport delay alongside any controller | `ctrl_dtc` |
| Relay or valve regulation with hysteresis and minimum dwell times | `ctrl_onoff` |
| Limit setpoint slew rate or acceleration before a controller | `ctrl_ramp` |
| Shape phase margin with a single zero and pole | `ctrl_leadlag` |
| Identify FOPDT dynamics or relay ultimate parameters online | `ctrl_autotune` |
