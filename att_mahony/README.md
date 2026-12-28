# `att_mahony`

Mahony AHRS orientation estimator for 6-DOF IMU and 9-DOF MARG measurements with proportional-integral gyroscope bias correction.

## Specifications

* **Storage:** `att_mahony_storage_t`
* **Shared math:** uses `att_quat_t`, `att_euler_t`, and conversion helpers from `core/include/att_math.h`
* **Precision:** follows `temsys_real_t`
* **Fallback:** `att_mahony_update_9dof()` falls back to 6-DOF when the magnetometer norm is near zero

## Core API

* `att_mahony_init`, `att_mahony_deinit`, `att_mahony_reset`: lifecycle management
* `att_mahony_update_6dof`: advance one 6-DOF step
* `att_mahony_update_9dof`: advance one 9-DOF step
* `att_mahony_get_quaternion`, `att_mahony_get_euler_rad`, `att_mahony_get_euler_deg`: orientation getters
* `att_mahony_get_fault_flags` and `att_mahony_clear_fault_flags`: sticky fault bitmask access
