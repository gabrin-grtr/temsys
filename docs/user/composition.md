# Composition Patterns

Complex control and signal pipelines are assembled by connecting independent modules through explicit data flow.

## Delayed Closed-Loop Control

Pair `ctrl_ramp`, `ctrl_pid` or `ctrl_imc`, and `ctrl_dtc` to regulate plants with dominant transport delay:

```mermaid
flowchart LR
    R[Target] --> Ramp[ctrl_ramp]
    Ramp --> Ctrl[ctrl_pid or ctrl_imc]
    Ctrl --> U[Actuator]
    U --> Plant[Physical Plant]
    U --> DTC[ctrl_dtc]
    Plant --> Y[Measured Output]
    Y --> DTC
    DTC --> Ctrl
```

Step order per sample:

1. Advance `ctrl_ramp` to obtain the shaped setpoint.
2. Call `ctrl_dtc_compensate()` with the latest measurement to produce compensated feedback.
3. Run the controller to compute the saturated actuator command.
4. Call `ctrl_dtc_update_control()` with the actual applied command.

## Outlier-Resistant State Estimation

Cascade `flt_median` ahead of `obs_kalman` when measurements contain both impulsive spikes and Gaussian noise:

```mermaid
flowchart LR
    Raw[Raw Sensor] --> Med[flt_median]
    Med --> KF[obs_kalman]
    KF --> State[Position and Velocity]
```

## Resonance Monitoring

Feed sampled vibrations into `sig_spectral` (Goertzel or real FFT) to locate a dominant frequency, then pass that value to `flt_notch_set_frequency()` to attenuate the tone.
