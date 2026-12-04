# drone_localization — Assignment 2, drone localisation

An eight-state EKF that fuses noisy GPS, drifting visual odometry (VO) and a
biased yaw-rate gyro. The flight node in [`localization_flight`](../localization_flight)
flies the §4 mission on its output.

**Assignment 2 documentation (design, results, all commands):
[`ros2_ws/A2_LOCALIZATION_DOCUMENTATION.md`](../../A2_LOCALIZATION_DOCUMENTATION.md).**

## Output

| Topic | Type | Frame | Content |
|---|---|---|---|
| **`/localization/estimate`** | `nav_msgs/Odometry` | **`map`** (ENU), child `base_link` | position, yaw quaternion, covariance from P, body-frame twist; IMU rate |
| `/localization/estimate_state` | `std_msgs/Float64MultiArray` | ENU | `[t, px, py, pz, vx, vy, vz, yaw, b, σ of those 8]` |

Inputs: `/localization/gps`, `/localization/vo` and `/localization/imu` only,
with sensor-data QoS. No ground truth, no MAVROS localisation.

## Quick start

From `ros2_ws`, with Gazebo, SITL, MAVROS and the sensor simulator running
(commands in [the documentation, Appendix A](../../A2_LOCALIZATION_DOCUMENTATION.md#appendix-a-build-and-run)):

```bash
colcon build --packages-select drone_localization localization_flight
source install/setup.bash
colcon test --packages-select drone_localization localization_flight && colcon test-result --verbose

ros2 launch localization_flight mission.launch.py evaluator:=true   # estimator + mission (+ truth evaluator)
ros2 launch drone_localization localization.launch.py              # estimator alone (not together with the above)
ros2 launch drone_localization sensor_check.launch.py              # §1 live sensor check
```

Teacher's tests:

```bash
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool "{data: false}"   # then {data: true}
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool "{data: false}"    # then {data: true}
ros2 service call /localization/inject_gps_outlier std_srvs/srv/Trigger "{}"
```

Offline (no Gazebo): `evaluate_replay.py --sim 42`, `gating_report.py`,
`characterize_sensors.py BAG`, `ekf_replay EVENTS.csv`; see Appendix A.

## Filter summary

State $`\mathbf x = [p_x, p_y, p_z, v_x, v_y, v_z, \psi, b]^\top`$, ENU, true
yaw rate $`\omega_z - b`$. Derivations and the reasons for every choice are in
[the documentation, section 3](../../A2_LOCALIZATION_DOCUMENTATION.md#3-estimator-design-2).

```math
\text{predict (every IMU sample):}\quad
\mathbf p \mathrel{+}= \mathbf v\Delta t,\quad
\psi \leftarrow \operatorname{wrap}\big(\psi + (\omega_z - b)\Delta t\big),\quad
P \leftarrow FPF^\top + Q
```

```math
\text{update:}\quad
S = HPH^\top + R,\quad
\varepsilon = \mathbf r^\top S^{-1}\mathbf r \le \chi^2_m(0.999),\quad
K = PH^\top S^{-1},\quad
P \leftarrow (I-KH)P(I-KH)^\top + KRK^\top
```

| Measurement | Model | Constrains |
|---|---|---|
| GPS position | $`h = \mathbf p`$ | position |
| VO body velocity (`twist.linear`, base_link) | $`h = R_z(\psi)^\top\mathbf v`$, nonlinear, Jacobian includes ∂h/∂ψ | velocity, yaw while moving |
| VO yaw change over 2 s | $`(\int\omega_z - \Delta\psi_{vo})/W = b`$ | gyro bias in flight |
| Zero-rate / zero-velocity at rest | $`b`$ = gyro mean, $`\mathbf v = 0`$ | bias and velocity on the ground |

## Noise, initial covariance and gates

All in [`config/estimator.yaml`](config/estimator.yaml); the full table is in
[Appendix B](../../A2_LOCALIZATION_DOCUMENTATION.md#appendix-b-parameters).

| | Parameter | Value |
|---|---|---|
| **Q** | `accel_xy`, `accel_z` | 0.1 m²/s³ (white acceleration, per axis) |
| | `gyro_noise` at `gyro_rate` | 0.004 rad/s at 100 Hz |
| | `bias_walk` | 2e-5 rad/s/√s |
| **R** | GPS | the message covariance (σ 0.6, 0.6, 0.9 m) |
| | VO body velocity | max(message σ, `vo_velocity_sigma` = 0.3 m/s) per axis |
| | VO-yaw bias | from `vo_pose_yaw_sigma`, `gyro_noise`, `vo_yaw_rate_sigma`; window `vo_yaw_window` = 2 s |
| | ZARU / ZUPT | `zaru_rate_sigma` 2e-4 rad/s / `zupt_sigma` 0.03 m/s |
| **P0** | position | median of `init_gps_samples` = 10 fixes, (π/2)·Σ_gps/n (σ ≈ 0.24 m) |
| | yaw | `init_yaw` = π/2, `init_yaw_sigma` = 3° |
| | velocity | 0, `init_velocity_sigma` = 0.2 m/s |
| | bias | ground gyro mean, σ ≥ `init_bias_min_sigma` = 0.003 rad/s |
| **Gates** | `gate_chi2_3dof` | 16.27 = χ²₃ at 99.9 % (GPS, VO velocity, ZUPT) |
| | `gate_chi2_1dof` | 10.83 = χ²₁ at 99.9 % (bias updates) |
| | `gps_max_consecutive_rejections` | 5, then widen the position covariance |
| **Timing** | `max_measurement_lag` | 0.05 s; `gps_timeout` / `vo_timeout` / `imu_timeout` 1.0 / 0.3 / 0.1 s |
