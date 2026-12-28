# Operating Modes

`ctrl_pid` and `ctrl_imc` support switching between automatic closed-loop regulation and manual pass-through without sudden actuator jumps.

## Modes

* `*_MODE_AUTO`: computes control outputs from setpoints and measurements.
* `*_MODE_MANUAL`: leaves internal state unchanged and outputs the tracked actuator value.

## Transition Sequence

```mermaid
sequenceDiagram
    participant App as Application
    participant Ctrl as Controller
    App->>Ctrl: set_mode(MANUAL)
    loop While in manual control
        App->>Ctrl: track_output(u_manual, r, y)
    end
    App->>Ctrl: set_mode(AUTO)
    App->>Ctrl: process(r, y, &u)
    Ctrl-->>App: u matches u_manual on resume
```

## Preload Behavior

* In `ctrl_pid`, `ctrl_pid_track_output()` sets `integral_accum` to `u_manual - kp * (r - y)` clamped to integral limits, and updates previous output and measurement history.
* In `ctrl_imc`, `ctrl_imc_track_output()` sets `prev_output` to the clamped manual output, updates `prev_error` and `prev_error2`, and clears `prev_du`.
