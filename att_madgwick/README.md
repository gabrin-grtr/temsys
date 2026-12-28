# `att_madgwick`

## Summary

Madgwick AHRS orientation estimator for 6-DOF IMU and 9-DOF MARG sensors.

## Mathematical Model

$$
\dot{\mathbf{q}} = \frac{1}{2} \mathbf{q} \otimes \begin{bmatrix} 0 \\ \omega_x \\ \omega_y \\ \omega_z \end{bmatrix} - \beta \frac{\nabla f}{\|\nabla f\|}
$$

## Storage

* Instance: `att_madgwick_storage_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `sample_period_s` | s | `> 0` | required |
| `beta` | dimensionless | `>= 0` | `0` selects `0.1` |
| `remap` | — | axis rules struct: `source_axis` in `0..2`, `sign` in `+1, -1` | identity |

## Constraints

* Skips accelerometer correction when the squared acceleration norm is at most `1e-6`.
* Falls back to 6-DOF when magnetometer norm squared is below `1e-6`.

## Core Functions

* Lifecycle: `att_madgwick_init`, `att_madgwick_deinit`, `att_madgwick_create`, `att_madgwick_destroy`, `att_madgwick_reset`
* Estimation: `att_madgwick_update_6dof`, `att_madgwick_update_9dof`, `att_madgwick_remap_vector`
* Outputs: `att_madgwick_get_quaternion`, `att_madgwick_get_euler_rad`, `att_madgwick_get_euler_deg`
* Faults: `att_madgwick_get_fault_flags`, `att_madgwick_clear_fault_flags`

## Minimal Example

```c
#include "att_madgwick.h"

static att_madgwick_storage_t storage;
att_madgwick_config_t cfg = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);
att_madgwick_handle_t ahrs = NULL;
if (att_madgwick_init(&storage, &cfg, &ahrs) == TEMSYS_OK) {
    att_euler_t euler = {0};
    att_madgwick_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
    att_madgwick_get_euler_deg(ahrs, &euler);
    att_madgwick_deinit(ahrs);
}
```
