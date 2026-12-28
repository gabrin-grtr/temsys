# `att_mahony`

## Summary

Mahony AHRS orientation estimator for 6-DOF IMU and 9-DOF MARG sensors with PI gyroscope bias correction.

## Storage

* Instance: `att_mahony_storage_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `sample_period_s` | s | `> 0` | required |
| `kp` | dimensionless | `>= 0` | `0` selects `1.0` |
| `ki` | dimensionless | `>= 0` | `0` disables integral |

## Constraints

* Falls back to 6-DOF when magnetometer norm squared is at most `1e-12`.

## Core Functions

* Lifecycle: `att_mahony_init`, `att_mahony_deinit`, `att_mahony_reset`
* Estimation: `att_mahony_update_6dof`, `att_mahony_update_9dof`
* Outputs: `att_mahony_get_quaternion`, `att_mahony_get_euler_rad`, `att_mahony_get_euler_deg`
* Faults: `att_mahony_get_fault_flags`, `att_mahony_clear_fault_flags`

## Minimal Example

```c
#include "att_mahony.h"

static att_mahony_storage_t storage;
att_mahony_config_t cfg = ATT_MAHONY_CONFIG_DEFAULT(0.01f);
att_mahony_handle_t ahrs = NULL;
if (att_mahony_init(&storage, &cfg, &ahrs) == TEMSYS_OK) {
    att_euler_t euler = {0};
    att_mahony_update_6dof(ahrs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
    att_mahony_get_euler_deg(ahrs, &euler);
    att_mahony_deinit(ahrs);
}
```
