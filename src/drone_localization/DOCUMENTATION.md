# Assignment 2 — Drone localisation: documentation

An eight-state extended Kalman filter fuses noisy GPS, drifting visual odometry
(VO) and a biased yaw-rate gyro. A separate flight node flies the §4 mission
using only that estimate as feedback. This document covers the whole
submission. It is written for the assignment's documentation requirement:
choices, pros and cons, a data-flow diagram, the parameters and the equations.

| | |
|---|---|
| **Estimate topic** | `/localization/estimate`, `nav_msgs/msg/Odometry`, frame **`map`** (ENU), child `base_link`, 100 Hz |
| **Full state + σ** | `/localization/estimate_state`, `std_msgs/msg/Float64MultiArray` `[t, px, py, pz, vx, vy, vz, yaw, b, σ_px … σ_b]` |
| **Packages** | `drone_localization` (estimator, tools), `localization_flight` (flight node) |
| **Language** | C++17 with Eigen (filter and nodes), Python (offline analysis only) |

Contents

1. [System overview](#1-system-overview)
2. [Build and run: every command](#2-build-and-run-every-command)
3. [§1 Sensor characterisation](#3-1-sensor-characterisation)
4. [§2 The filter: mathematics](#4-2-the-filter-mathematics)
5. [§3 Robustness: rejections, checks and recovery](#5-3-robustness-rejections-checks-and-recovery)
6. [Gating and consistency statistics](#6-gating-and-consistency-statistics)
7. [§4 Flight on the estimate](#7-4-flight-on-the-estimate)
8. [Parameters](#8-parameters)
9. [Design choices: pros and cons](#9-design-choices-pros-and-cons)
10. [Tests](#10-tests)
11. [Assignment checklist](#11-assignment-checklist)
12. [Known limitations and open items](#12-known-limitations-and-open-items)

---

## 1. System overview

```mermaid
flowchart LR
    subgraph SIM["Gazebo + localization_sensor_sim"]
        GPS["/localization/gps<br/>PoseWithCovarianceStamped<br/>5 Hz, map"]
        VO["/localization/vo<br/>Odometry, 30 Hz<br/>vo_odom → base_link"]
        IMU["/localization/imu<br/>Imu, 100 Hz<br/>angular_velocity.z only"]
        TRUTH["/evaluation/ground_truth<br/>Odometry, 100 Hz"]
    end
    subgraph EST["drone_localization"]
        E["estimator_node<br/>8-state EKF"]
        EV["estimate_evaluator.py<br/>plots / CSV only"]
    end
    subgraph FLY["localization_flight"]
        C["estimated_mission_node<br/>velocity + yaw-rate control"]
    end
    subgraph AP["MAVROS + ArduPilot SITL"]
        M["/mavros/setpoint_raw/local<br/>set_mode, arming, takeoff"]
        S["/mavros/state"]
    end
    GPS --> E
    VO --> E
    IMU --> E
    E -- "/localization/estimate" --> C
    E -- "/localization/estimate_state" --> EV
    TRUTH -. "offline evaluation only" .-> EV
    C -- "velocity + yaw-rate setpoints,<br/>mode / arm / takeoff" --> M
    S --> C
```

The estimator reads **only** the three sensor topics. The controller reads
**only** the estimate and `/mavros/state`. Ground truth reaches only the
evaluator, which publishes nothing that the estimator or the controller reads.
No MAVROS pose, odometry, IMU or Gazebo pose topic is used anywhere. You can
check this on the running system:

```bash
ros2 node info /localization_estimator       # subscribes: the three /localization/ sensors
ros2 node info /estimated_mission            # subscribes: /localization/estimate, /mavros/state
ros2 topic info -v /evaluation/ground_truth  # only estimate_evaluator subscribes
```

### Nodes and topics

| Node (executable) | Package | Subscribes | Publishes / calls |
|---|---|---|---|
| `localization_estimator` (`estimator_node`) | drone_localization | `/localization/gps`, `/localization/vo`, `/localization/imu` (SensorDataQoS) | `/localization/estimate`, `/localization/estimate_state` |
| `estimated_mission` (`estimated_mission_node`) | localization_flight | `/localization/estimate`, `/mavros/state` | `/mavros/setpoint_raw/local`; services `/mavros/set_mode`, `/mavros/cmd/arming`, `/mavros/cmd/takeoff` |
| `estimate_evaluator` (`estimate_evaluator.py`) | drone_localization | `/evaluation/ground_truth`, `/localization/estimate_state` | `/evaluation/estimate_error` (plotting only) |
| `sensor_check_node` | drone_localization | the three sensors | log only |

### Code structure

```
drone_localization/
  include/drone_localization/ekf.hpp, src/ekf.cpp
        Ekf: 8-state EKF. predict(), one generic gated Joseph-form update(),
        and the measurement models (position, velocity, body velocity, bias)
  include/drone_localization/localizer.hpp, src/localizer.cpp
        Localizer: initialisation, timing, GPS / VO / ZARU / ZUPT updates,
        gating policy, sensor loss and recovery
  src/estimator_node.cpp      ROS wrapper: parameters, subscriptions, publishing
  src/sensor_check_node.cpp   §1 live sensor check
  src/ekf_replay.cpp          offline replay of a CSV event stream (same Localizer)
  test/test_ekf.cpp           20 unit tests
  config/estimator.yaml       every filter parameter, commented
  launch/                     localization.launch.py, sensor_check.launch.py
  scripts/                    characterisation, recording, evaluation, gating report
  drone_localization_tools/   Python helpers: bag reading, analysis, simulator, replay
localization_flight/
  src/estimated_mission_node.cpp   mission phases, MAVROS interface, watchdogs
  src/route_controller.cpp         saturated P controller and the waypoint list
  test/test_closed_loop.cpp        EKF + controller + vehicle model, no ROS
  config/mission.yaml, launch/mission.launch.py
```

The ROS node, the offline replay and the unit tests all run the same
`Localizer` code, so offline results describe the live filter.

---

## 2. Build and run: every command

### 2.1 Build and test

From `ros2_ws`:

```bash
colcon build --packages-select drone_localization localization_flight
source install/setup.bash

# localization_sensor_sim lives at the course repository root; build it into the same workspace
colcon build --base-paths src ../localization_sensor_sim \
  --packages-select localization_sensor_sim drone_localization localization_flight

# unit tests (20) and closed-loop tests (3)
colcon test --packages-select drone_localization localization_flight --event-handlers console_direct+
colcon test-result --verbose
```

Dependencies are standard ROS 2 packages: `rclcpp`, `eigen3_cmake_module` /
Eigen, `angles`, `tf2`, `tf2_geometry_msgs`, `geometry_msgs`, `nav_msgs`,
`sensor_msgs`, `std_msgs`, `mavros_msgs`, `ament_cmake_gtest`. Install anything
missing with `rosdep install --from-paths src -y --ignore-src`. The Python tools
need NumPy and Matplotlib.

### 2.2 Simulator bring-up (repository root, separate terminals)

```bash
GZ_SIM_RESOURCE_PATH="$PWD/models:${GZ_SIM_RESOURCE_PATH:-}" \
  gz sim -r -v 4 --seed 42 "$PWD/worlds/fei_lrs_gazebo_localization.world"
scripts/run_sitl.sh
scripts/run_mavros.sh
ros2 launch localization_sensor_sim localization_sensors.launch.py seed:=42
```

Use the same seed for Gazebo and the sensor launch. On a machine with an NVIDIA
GPU, prefixing `gz sim` with
`__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`
makes Gazebo render on the GPU.

### 2.3 §1 characterisation

| Command | What it does |
|---|---|
| `ros2 launch drone_localization sensor_check.launch.py [window_s:=10.0]` | Live check. Every `window_s` of **simulation** time it reports, per sensor, the rate from header stamps and from arrival, the largest gap, out-of-order stamps, wrong frames, GPS spread, mean gyro Z and VO displacement. |
| `ros2 run drone_localization record_characterisation.sh [NAME]` | `ros2 bag record -s mcap` of `/clock`, the three sensors, `/evaluation/ground_truth`, the estimate, `/evaluation/estimate_error`, `/mavros/state`, `/rosout`. The default name is `char_<date>_<time>`. |
| `ros2 run drone_localization characterisation_flight.py --ros-args -p use_sim_time:=true` | Open-loop profile: 20 s on the ground, takeoff to 2 m, 15 s hover, a square at 0.5 m/s, ±yaw turns, land. Timed velocity setpoints, no position feedback. Parameters: `ground_s`, `takeoff_alt`, `takeoff_wait_s`, `hover_s`, `speed`, `leg_s`, `yaw_rate`, `yaw_s`, `mavros_ns`. |
| `ros2 run drone_localization characterize_sensors.py BAG [--compare BAG2] [--out DIR]` | Offline plots `rates.png`, `gps_noise.png`, `vo_drift.png`, `gyro_bias.png`, `trajectory.png` and `summary.json`, in `./characterisation_<bag>` by default. With `--compare`, prints both runs' hidden biases and the GPS error correlation side by side. |

Quick manual checks:

```bash
ros2 topic hz /localization/imu
ros2 topic echo --once /localization/vo --field child_frame_id
ros2 topic echo /localization/gps --field header
```

A full §1 session, from `ros2_ws`:

```bash
mkdir -p rosbags && cd rosbags
ros2 run drone_localization record_characterisation.sh char_seed42          # terminal 1
ros2 run drone_localization characterisation_flight.py --ros-args -p use_sim_time:=true   # terminal 2
# stop the recording after "landed and disarmed", then:
ros2 run drone_localization characterize_sensors.py char_seed42
# repeat the bring-up with --seed 73 / seed:=73, and once more with 42:
ros2 run drone_localization characterize_sensors.py char_seed42 --compare char_seed73
ros2 run drone_localization characterize_sensors.py char_seed42 --compare char_seed42b
```

### 2.4 Estimator

```bash
ros2 launch drone_localization localization.launch.py                    # estimator only
ros2 launch drone_localization localization.launch.py evaluator:=true    # + truth evaluator
ros2 launch drone_localization localization.launch.py \
  params:=/path/to/my_estimator.yaml evaluator:=true evaluation_dir:=$HOME/results/run1
```

| Launch argument | Default | Meaning |
|---|---|---|
| `params` | `share/drone_localization/config/estimator.yaml` | estimator parameter file |
| `evaluator` | `false` | also start `estimate_evaluator.py` |
| `evaluation_dir` | `evaluation` | where the evaluator writes `estimate.csv`, `truth.csv`, `errors.png` on Ctrl-C. A relative path is resolved against the directory the launch was started from. |

Single parameters can be overridden on a running node, for example
`ros2 run drone_localization estimator_node --ros-args --params-file config/estimator.yaml -p gate_chi2_3dof:=21.11 -p use_sim_time:=true`.

Replay a recorded bag into the live node, without Gazebo or ArduPilot:

```bash
ros2 launch drone_localization localization.launch.py evaluator:=true
ros2 bag play rosbags/char_seed42 --clock \
  --topics /localization/gps /localization/vo /localization/imu /evaluation/ground_truth
```

Watching the covariance live:

```bash
rviz2                       # Fixed Frame: map; add Odometry on /localization/estimate,
                            # Covariance > Position on, Orientation off, Keep 1
ros2 run rqt_plot rqt_plot /localization/estimate_state/data[9] /localization/estimate_state/data[10]
ros2 topic echo /localization/estimate_state --field data
```

Indices 9–16 of `estimate_state` hold σ of px, py, pz, vx, vy, vz, yaw and b.

### 2.5 Flight (§4)

```bash
ros2 launch localization_flight mission.launch.py                     # estimator + flight
ros2 launch localization_flight mission.launch.py evaluator:=true     # + truth evaluator
ros2 launch localization_flight mission.launch.py fly:=false          # estimator only
ros2 launch localization_flight mission.launch.py mission_params:=/path/to/mission.yaml
```

| Launch argument | Default | Meaning |
|---|---|---|
| `evaluator` | `false` | start the truth evaluator, passed on to `localization.launch.py` |
| `fly` | `true` | start `estimated_mission_node` |
| `mission_params` | `share/localization_flight/config/mission.yaml` | route, gains, watchdogs |

After launch the mission runs without any input: settle on the ground, capture
the origin, GUIDED, arm, takeoff, two laps, return, LAND.

### 2.6 Teacher's test services

```bash
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool "{data: false}"   # GPS outage (15 s)
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool "{data: false}"    # VO tracking loss
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /localization/inject_gps_outlier std_srvs/srv/Trigger "{}"           # one outlier
```

### 2.7 Offline tools (no Gazebo, no ArduPilot)

The offline simulator drives the course's own `sensor_model.py` (the exact
GPS/VO corruption used in Gazebo) with a synthetic trajectory and a Gazebo-like
biased gyro. If `localization_sensor_sim` is not built into the workspace, set
`LOCALIZATION_SENSOR_SIM_DIR=<repo>/localization_sensor_sim`.

| Command | What it does |
|---|---|
| `ros2 run drone_localization ekf_replay EVENTS.csv [--updates FILE] [key=value ...]` | Runs the `Localizer` over a CSV event stream (`imu,t,gyro_z` / `gps,t,x,y,z,var_x,var_y,var_z` / `vo,t,yaw,vbx,vby,vbz,var_vx,var_vy,var_vz`). Prints one state + σ row per prediction; `--updates` also writes every gated update as `sensor,t,nis,dof,accepted`. |
| `ros2 run drone_localization evaluate_replay.py --sim 42 [--sim 73 ...] [--yaw-follow] [--profile mission\|characterisation] [--sensors imu,gps,vo] [--out DIR] [key=value ...]` | Simulated mission through `ekf_replay`, scored against truth: RMS errors, 2σ consistency and an error plot per run. |
| `ros2 run drone_localization evaluate_replay.py --bag BAG [--recorded]` | The same on a recorded bag: replayed through `ekf_replay`, or (`--recorded`) the estimate the live node published. |
| `ros2 run drone_localization gating_report.py [--seeds 42 73 ...] [--out DIR] [key=value ...]` | The gating and consistency statistics of section 6: four figures and a summary table. |

Examples:

```bash
ros2 run drone_localization evaluate_replay.py --sim 42 --sim 73 --yaw-follow
ros2 run drone_localization evaluate_replay.py --sim 42 --sensors imu,gps          # GPS-only baseline
ros2 run drone_localization evaluate_replay.py --sim 42 vo_velocity_sigma=0.05     # overconfident VO
ros2 run drone_localization gating_report.py --seeds 42 73 7 11 123 5 99 2024 1 2 3 4 8 13 21 34 \
  --out doc/figures
```

`key=value` overrides accept the filter parameters of section 8 (for example
`accel_xy`, `gate_chi2_3dof`, `vo_velocity_sigma`, `zupt_sigma`).

---

## 3. §1 Sensor characterisation

### Acquisition

All three subscriptions use `rclcpp::SensorDataQoS()`, and every message is
processed at its **header stamp** (simulation time, `use_sim_time: true`), never
at its arrival time:

```cpp
const auto sensor_qos = rclcpp::SensorDataQoS();
gps_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
  declare_parameter<std::string>("gps_topic", "/localization/gps"), sensor_qos,
  [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {on_gps(*msg);});
...
localizer_.on_gps(rclcpp::Time(msg.header.stamp).seconds(), position, covariance);
```

Frames are checked before a message is used: GPS must be in `map`, VO in
`vo_odom` with child `base_link`. Anything else is ignored, with a warning
throttled to once per 5 s. The VO linear velocity is a **body-frame** vector and
is never treated as ENU; the filter rotates its own state into the body frame
instead (section 4.4).

### Live recording

The figures below come from the live Gazebo recording `char_20261130_231913`:
36 s, drone stationary on the ground. Its gyro bias equals the one measured in
the earlier seed-42 run.

| Quantity | Measured | Sensor configuration |
|---|---|---|
| GPS rate | 5.00 Hz, max gap 200 ms, 0 out of order | 5 Hz |
| VO rate | 30.00 Hz (stamps alternate 30 / 40 ms on the 10 ms sim clock), max gap 40 ms | 30 Hz |
| IMU rate | 100.00 Hz, max gap 10 ms | 100 Hz |
| GPS noise σ (x, y, z) | 0.56, 0.61, 0.93 m; bias +0.03, −0.02, +0.09 m | 0.6, 0.6, 0.9 m |
| VO position drift | 0.31 m after 36 s (0.50 m/min) while stationary | random-walk bias |
| VO yaw drift | −2.2° after 36 s | random-walk yaw-rate bias |
| VO body-velocity noise σ | 0.043, 0.042, 0.042 m/s | 0.03 m/s + bias |
| Gyro Z bias (stationary) | **−0.0170 rad/s** (−0.98°/s) | world: mean 0.02, σ 0.004, random sign |
| Gyro Z noise σ | 0.0039 rad/s | 0.004 rad/s |

![rates](doc/figures/live_rates.png)

![GPS noise](doc/figures/live_gps_noise.png)

![VO drift](doc/figures/live_vo_drift.png)

![gyro bias](doc/figures/live_gyro_bias.png)

The VO body-velocity *scale* error can only be measured while moving. A
stationary recording shows the velocity bias and the drift it causes.

### Seed comparison

The course sensor model draws the hidden biases first, from the seed. Repeating
a seed therefore reproduces the gyro bias, the VO velocity bias and scale, and
the GPS error sequence (correlation ≈ 1). A different seed gives different
values (correlation ≈ 0). `characterize_sensors.py A --compare B` prints both.
The offline simulator shows the same. Seed 42 draws a gyro bias of −0.028 rad/s
and a VO scale of 1.003; seed 73 draws +0.018 rad/s and 0.989. Rerunning a seed
gives identical values. See section 12 for the live
recordings still to be made.

---

## 4. §2 The filter: mathematics

### 4.1 State and frames

```math
\mathbf{x} = \begin{bmatrix} p_x & p_y & p_z & v_x & v_y & v_z & \psi & b \end{bmatrix}^\top
```

Position $`\mathbf p`$ [m] and velocity $`\mathbf v`$ [m/s] are in the ENU
`map` frame. $`\psi`$ [rad] is the ENU yaw, kept in $`(-\pi, \pi]`$. $`b`$
[rad/s] is the gyro Z bias, so the true yaw rate is $`\omega_z - b`$. The
order matches `enum StateIndex {PX, PY, PZ, VX, VY, VZ, YAW, BIAS}` in
`ekf.hpp`. The accelerometer and roll/pitch are not used.

### 4.2 Prediction

The filter predicts on every IMU message, with $`\Delta t`$ taken from the
message stamps:

```math
\begin{aligned}
\mathbf p_{k+1} &= \mathbf p_k + \mathbf v_k\,\Delta t \\
\mathbf v_{k+1} &= \mathbf v_k \quad\text{(constant velocity, white acceleration noise)} \\
\psi_{k+1} &= \operatorname{wrap}\!\big(\psi_k + (\omega_z - b_k)\,\Delta t\big) \\
b_{k+1} &= b_k \quad\text{(random walk)}
\end{aligned}
```

The Jacobian is the identity except for two blocks:

```math
F = \frac{\partial f}{\partial \mathbf x} =
\begin{bmatrix}
I_3 & \Delta t\, I_3 & 0 & 0\\
0 & I_3 & 0 & 0\\
0 & 0 & 1 & -\Delta t\\
0 & 0 & 0 & 1
\end{bmatrix},
\qquad
P^- = F P F^\top + Q
```

The term $`\partial\psi/\partial b = -\Delta t`$ correlates yaw errors with bias
errors. Because of it, any later correction of yaw also corrects the bias.

Per axis $`i`$, the process noise is the discrete white-acceleration model with
density $`q_i`$ (`accel_xy` for x and y, `accel_z` for z):

```math
Q_{p_i v_i} = q_i \begin{bmatrix} \Delta t^3/3 & \Delta t^2/2 \\ \Delta t^2/2 & \Delta t \end{bmatrix},
\qquad
Q_{\psi\psi} = \frac{\sigma_g^2}{f_g}\,\Delta t,
\qquad
Q_{bb} = \sigma_{bw}^2\,\Delta t
```

Here $`\sigma_g`$ is the gyro noise per sample at rate $`f_g`$, so
$`\sigma_g^2/f_g`$ is its spectral density, and $`\sigma_{bw}`$ is the bias random
walk. A prediction with $`\Delta t \le 0`$, a non-finite gyro value or a
non-finite result is refused and leaves the state unchanged.

### 4.3 The generic gated update

Every measurement, whatever its model, goes through one function,
`Ekf::update(r, H, R, γ)`:

```math
\begin{aligned}
\mathbf r &= \mathbf z - h(\hat{\mathbf x}^-) &&\text{innovation}\\
S &= H P^- H^\top + R &&\text{innovation covariance}\\
\varepsilon &= \mathbf r^\top S^{-1} \mathbf r &&\text{NIS, squared Mahalanobis distance}\\
&\text{reject if } \varepsilon > \gamma &&\gamma = \chi^2_m(0.999)\\
K &= P^- H^\top S^{-1} \\
\hat{\mathbf x}^+ &= \hat{\mathbf x}^- + K\mathbf r, \quad \psi^+ \leftarrow \operatorname{wrap}(\psi^+)\\
P^+ &= (I - KH)\,P^-\,(I - KH)^\top + K R K^\top &&\text{Joseph form}\\
P^+ &\leftarrow \tfrac12\big(P^+ + P^{+\top}\big)
\end{aligned}
```

Implementation choices for numerical stability:

- **S is never inverted.** It is factorised once with Eigen's LDLT. The same
  factorisation gives the NIS ($`S^{-1}\mathbf r`$) and the gain, computed as
  $`K = (S^{-1} H P^-)^\top`$, which is valid because $`S`$ and $`P`$ are
  symmetric. If the factorisation fails or $`S`$ is not positive definite, the
  update is refused.
- **The Joseph form** keeps $`P`$ positive semi-definite even with a
  suboptimal gain or round-off. The simple form $`(I-KH)P`$ does not.
- **Symmetrisation** removes the round-off asymmetry after every predict and
  update.
- **Nothing non-finite is ever committed.** If $`\hat{\mathbf x}^+`$ or
  $`P^+`$ contains NaN or Inf, the previous state is kept and the event is
  logged and counted.

**Why NIS.** If the filter is consistent and the measurement is good,
$`\varepsilon \sim \chi^2_m`$, with $`m`$ the measurement dimension and mean
$`m`$. The NIS measures the surprise in standard deviations, taking the current
uncertainty of both the estimate and the sensor into account, per direction:
the same 2 m disagreement is far more suspicious horizontally (GPS σ 0.6 m) than
vertically (σ 0.9 m), and less suspicious after an outage, when $`P`$ has grown.
That is why the gate uses $`S`$ and not a fixed distance from the estimate. With
$`\gamma = \chi^2_m(0.999)`$, a good measurement is rejected 1 time in 1000:
$`\gamma`$ = 16.27 for $`m = 3`$ and 10.83 for $`m = 1`$.

### 4.4 Measurement models

| Measurement | $`\mathbf z`$ | $`h(\mathbf x)`$ | $`H`$ | $`R`$ | Gate | Constrains |
|---|---|---|---|---|---|---|
| GPS position | GPS x, y, z | $`\mathbf p`$ | $`[I_3\ 0\ 0\ 0]`$ | message covariance (3×3 block) | 16.27 | position |
| VO body velocity | `twist.linear` (base_link) | $`R_z(\psi)^\top \mathbf v`$ | nonlinear, below | $`\operatorname{diag}(\max(\sigma^2_{msg}, \sigma^2_{vo}))`$ | 16.27 | velocity, and yaw while moving |
| VO-yaw bias | $`(G - V)/W`$ over $`W`$ = 2 s | $`b`$ | $`e_b^\top`$ | below | 10.83 | gyro bias in flight |
| Zero-rate (ZARU) | mean gyro over 1 s at rest | $`b`$ | $`e_b^\top`$ | $`\sigma_g^2/n + \sigma_{zaru}^2`$ | 10.83 | gyro bias on the ground |
| Zero-velocity (ZUPT) | $`\mathbf 0`$ at rest | $`\mathbf v`$ | $`[0\ I_3\ 0\ 0]`$ | $`\sigma_{zupt}^2 I_3`$ | 16.27 | velocity on the ground |

**VO body velocity, the genuine nonlinear EKF measurement.** VO measures the
velocity in the yaw-only body frame. With $`c = \cos\psi`$ and
$`s = \sin\psi`$:

```math
h(\mathbf x) = \begin{bmatrix} c\,v_x + s\,v_y \\ -s\,v_x + c\,v_y \\ v_z \end{bmatrix},
\qquad
H = \frac{\partial h}{\partial \mathbf x} =
\begin{bmatrix}
0\ 0\ 0 & c & s & 0 & -s\,v_x + c\,v_y & 0\\
0\ 0\ 0 & -s & c & 0 & -c\,v_x - s\,v_y & 0\\
0\ 0\ 0 & 0 & 0 & 1 & 0 & 0
\end{bmatrix}
```

The yaw column is what makes the heading observable. The unit test
`BodyVelocityJacobianMatchesNumericalDerivative` checks it against central
finite differences on 20 random states.

The σ floor $`\sigma_{vo}`$ = 0.3 m/s is ten times the per-sample noise. VO's
velocity bias and scale error are *correlated in time*, but the filter treats
the samples as independent, so it must not trust their average too much. With
0.05 m/s, only about 55 % of the position errors stayed within 2σ, and the
position was *less* accurate because the VO bias dragged it.

**Gyro bias from relative VO yaw.** Over a window from $`t_a`$ to $`t_b`$,
$`W = t_b - t_a \ge 2`$ s:

```math
G = \int_{t_a}^{t_b} \omega_z\,dt = \Delta\psi + b\,W + n_G,
\qquad
V = \operatorname{wrap}\big(\psi_{vo}(t_b) - \psi_{vo}(t_a)\big) = \Delta\psi + n_V
```

```math
z_b = \frac{G - V}{W},
\qquad
R = \left(\frac{\sqrt2\,\sigma_{vo,\psi}}{W}\right)^2 + \left(\frac{\sigma_g\sqrt{W/f_g}}{W}\right)^2 + \sigma_{vo,\dot\psi}^2
```

The true turn $`\Delta\psi`$ cancels. VO only needs to be good over 2 s, which
it is, even though its absolute yaw drifts. The gyro integral is evaluated
exactly at the VO stamps by extending the last gyro sample.

**What is not fused, and why.**
- *VO position*: it is the integral of the same velocity, so it adds drift and
  no new information.
- *Absolute VO yaw*: `vo_odom` yaw random-walks from the moment the sensor
  simulator starts. In tests, fusing it put the yaw error within 2σ only
  48–69 % of the time.
- *IMU orientation and acceleration*: forbidden by the assignment.

### 4.5 Observability

- **Position** is observed directly by GPS. During an outage it is carried by
  the VO velocity.
- **Velocity** is observed by VO (body frame), GPS (through the position
  model) and ZUPT on the ground.
- **Gyro bias** is observed by ZARU on the ground and by the relative VO yaw in
  flight.
- **Absolute yaw** is observable only while the drone moves horizontally. Then
  GPS fixes the world-frame velocity $`\mathbf v`$, VO measures the same velocity
  in the body frame, and the rotation between them is $`\psi`$. In hover,
  $`\mathbf v = 0`$, so the yaw column of the VO Jacobian is zero. GPS does not
  depend on yaw, and the gyro measures only its rate. Rotating a hovering drone
  in place would change none of the fused measurements, so yaw is only
  predicted and $`\sigma_\psi`$ grows slowly. The flight node therefore waits
  until the bias is pinned on the ground before takeoff. With a known bias, yaw
  hardly drifts in hover, and it locks to within about 1° on the first leg.

### 4.6 Initialisation

No truth and no hard-coded pose. While waiting for the first
`init_gps_samples` = 10 fixes, the filter collects data on the ground:

```math
\hat{\mathbf p}_0 = \operatorname{median}_i(\mathbf z^{gps}_i)\ \text{(per axis)},
\qquad
P_{pp,0} = \frac{\pi}{2}\,\frac{\bar\Sigma_{gps}}{n}
```

The median is robust to an outlier among the first fixes; $`\pi/2`$ is the
variance ratio of the median to the mean for Gaussian data.

```math
\hat\psi_0 = \pi/2\ (\text{spawn heading}),\ \sigma_\psi = 3^\circ;
\qquad
\hat{\mathbf v}_0 = \mathbf 0,\ \sigma_v = 0.2\ \text{m/s};
\qquad
\hat b_0 = \bar\omega_z,\ \sigma_b^2 = \max\!\left(\frac{s_\omega^2}{m},\ \sigma_{b,min}^2\right)
```

$`\bar\omega_z`$ and $`s_\omega^2`$ are the mean and variance of the $`m`$ gyro
samples received before initialisation. Typically $`m \approx 190`$, and the
bias σ is then floored at 0.003 rad/s.

### 4.7 Asynchronous timing

Measurements are applied as they arrive. The sensors are never synchronised.

```
measurement stamped t:
  t >  filter time          → predict to t with the last gyro rate, then update
  t >= filter time − 0.05 s → update at the filter time (slightly late)
  older                     → drop and count (stats.dropped)
IMU stamped t <= filter time → store the rate, never integrate twice
```

The IMU runs at 100 Hz and moves the filter to its stamp, so a VO or GPS
message stamped a few ms earlier often arrives just after the newer IMU sample.
The 0.05 s tolerance (5 IMU periods) accepts that executor and transport
jitter. The timing error it introduces is at most $`v\,\Delta t`$ =
0.5 m/s × 0.05 s = 2.5 cm, far below the GPS σ (0.6 m) and the VO σ floor. The
exact alternative, a rewind-and-replay buffer, would add much complexity for no
measurable gain here.

---

## 5. §3 Robustness: rejections, checks and recovery

| Mechanism | Protects against | Where |
|---|---|---|
| χ² innovation gate on **every** update (NIS vs $`\chi^2_m(0.999)`$) | GPS outliers, VO glitches, a wrong rest detection | `Ekf::update` |
| Five consecutive GPS rejections → raise $`P_{pp}`$ to the squared disagreement, $`P_{ii} \leftarrow \max(P_{ii}, r_i^2)`$ | lock-out: the estimate itself has drifted and every fix fails the gate | `Localizer::on_gps` |
| First fix after an outage goes through the same gate and gain | snapping to one raw measurement; an outlier right after recovery | `Localizer::on_gps` |
| Sensor loss and recovery in sim time (`gps_timeout` 1.0 s, `vo_timeout` 0.3 s, `imu_timeout` 0.1 s), logged once per transition | silent outages; log spam | `check_lost`, `mark_data` |
| VO-yaw baseline restarted after a VO gap | a bias measurement spanning the gap | `on_imu` |
| Prediction continues on IMU whatever the other sensors do; no reset, no freeze | stopping or resetting during an outage | `on_imu` |
| Measurements predicted to their stamp; late ≤ 0.05 s applied at filter time; older dropped and counted | out-of-order and duplicate stamps | `predict_to` |
| IMU stamps ≤ filter time are not integrated | double integration of a duplicate | `on_imu` |
| Non-finite input ignored with a warning | NaN or Inf from a sensor | `on_gps`, `on_vo`, `on_imu` |
| LDLT positivity check; non-finite results refused, previous state kept, counted | numerical breakdown | `Ekf::update`, `Ekf::predict` |
| Joseph form + symmetrisation | loss of symmetry or positive definiteness of P | `Ekf::update` |
| Median GPS initialisation | an outlier among the first fixes | `initialize_from_ground_data` |
| Resting detector with hysteresis (enter: < 0.3 m above ground, < 0.1 m/s for 1 s; exit: > 0.4 m or > 0.25 m/s); a rejected ZUPT ends resting at once | ZARU or ZUPT applied during takeoff; flapping | `update_resting_state` |
| Frame checks on GPS, VO and VO child frame | wrong data source | `estimator_node.cpp` |
| Sim time jumping back > 1 s re-initialises the filter (the only reset) | Gazebo reset | `estimator_node.cpp` |
| Logging: transitions, rejections and a 5 s status line; VO rejections only the first and every 30th | printing at sensor rate | throughout |

Typical log lines in the §3 test:

```text
[WARN] GPS REJECTED at t=185.20: NIS 66.8 > gate 16.27 (chi2, 3 DOF), innovation (-0.00, 4.38, 3.60) m = 5.67 m
[WARN] GPS LOST at t=204.01: no data for 1.01 s; continuing on the other sensors (position sigma 0.15, 0.13 m, velocity sigma 0.13 m/s)
[INFO] GPS RECOVERED at t=218.20 after 15.2 s (position sigma 0.26, 0.26 m, velocity sigma 0.14 m/s)
[WARN] GPS REJECTED at t=218.20: NIS 71.3 > gate 16.27 (chi2, 3 DOF), innovation (2.72, 3.51, 4.75) m = 6.50 m [first fix after outage]
[WARN] VO LOST at t=225.30: no data for 0.30 s; continuing on the other sensors (position sigma 0.14, 0.14 m, velocity sigma 0.21 m/s)
[INFO] VO RECOVERED at t=228.04 after 3.0 s (position sigma 0.32, 0.32 m, velocity sigma 0.35 m/s)
```

These are from the simulated run of section 6 (seed 42).

In the live test with the teacher's services, GPS was lost and recovered after
12.8 s. The 6.8 m outlier injected on the first fix afterwards was rejected
with NIS 118.

### §3 scenario results

Simulated with the course sensor model: 16 seeds × 2 heading modes. The
scenario has an outlier in lap 1, GPS off for 15 s in lap 2 with an outlier
requested during the outage (so it lands on the first fix after recovery), and
VO off for 3 s afterwards.

| | mean | worst |
|---|---:|---:|
| Horizontal error before the outage | 0.22 m | 0.35 m |
| Horizontal error during the 15 s GPS outage | 0.30 m | 0.52 m |
| Horizontal error during the 3 s VO dropout | 0.61 m | 0.90 m |
| Largest 10 ms correction at GPS recovery (beyond true motion) | 0.16 m | 0.24 m |
| Injected outliers rejected | **64 / 64** | |
| Numerical failures | 0 | |
| Whole-run horizontal RMS | 0.18 m | 0.27 m |

The correction at recovery is the Kalman-weighted pull of the first accepted
fix. It is proportional to how far the estimate drifted, not a snap to the
measurement.

---

## 6. Gating and consistency statistics

Produced by `gating_report.py` over 64 replays: 16 seeds × 2 heading modes
(fixed / facing each leg) × 2 scenarios (nominal / §3), with 60 s on the ground
first. Every update of the real `Localizer` is logged with its NIS through
`ekf_replay --updates`.

### NIS of every update type

![NIS distribution](doc/figures/nis_distribution.png)

| Update | DOF | Updates | Mean NIS | Consistent mean | Rejected |
|---|---:|---:|---:|---:|---:|
| GPS position (good fixes) | 3 | 46 240 | **2.95** | 3 | 0.08 % (expected 0.10 %) |
| VO body velocity | 3 | 289 600 | 0.06 | 3 | 0 |
| VO-yaw bias | 1 | 4 784 | 0.39 | 1 | 0 |
| Zero-rate (ground) | 1 | 3 600 | 0.79 | 1 | 0 |
| Zero-velocity (ground) | 3 | 3 600 | 0.07 | 3 | 0 |

- **GPS** follows the χ²₃ law almost exactly. R comes from the message
  covariance, which matches the true GPS noise, and P is consistent. The false
  rejection rate, 0.08 %, matches the designed 0.1 %. That is about 0.6 good
  fixes per flight, each costing one skipped 5 Hz fix.
- **VO, ZUPT and the VO-yaw bias** sit far below their χ² law *on purpose*.
  Their R is inflated to cover errors that are correlated in time (VO bias,
  VO yaw-rate drift, residual motion on the ground), which per-sample noise
  does not describe. A low NIS means these updates are trusted less than their
  per-sample noise would allow. The price is a looser gate for them. The gain
  is that their correlated errors cannot pull the estimate away.
- **ZARU** is close to its law: averaged over 1 s, the gyro noise is white.

On the **live Gazebo recording** of section 3 (stationary, 172 GPS updates),
the GPS mean NIS was 2.91 with no rejections, and the bias converged to
−0.0170 rad/s, the measured value.

### One §3 run: every GPS update and the gate

![GPS NIS timeline](doc/figures/gps_nis_timeline.png)

Both injected outliers sit far above the gate (NIS 67 and 71). During the 15 s
outage the filter's 2σ grows from 0.36 to 0.73 m while the true error stays
below it. The first good fix pulls it back down. During the VO dropout the
velocity is carried by GPS and the motion model, and 2σ widens to about 1 m.
Two good fixes just above the gate were rejected in this run, which is the
expected 0.1 % at work.

### Outlier margin and the threshold choice

![outlier margin](doc/figures/outlier_margin.png)

The injected outliers are 5–8 m in a random 3D direction. All 64 are rejected.
The smallest NIS is 34.9 (5th percentile 39.8, median 67), including those that
arrive as the first fix after a 15 s outage, when P is largest. The sweep on
the right shows the trade-off:

- below about 10, good fixes start to be rejected (17 % at a threshold of 5);
- above about 35, outliers start to pass;
- 16.27 (χ²₃ at 99.9 %) sits well inside the safe region, with a false
  rejection rate of 0.08 %.

99.99 % (21.11) would also work, but with less margin against the worst
vertical outlier. Vertical is the weakest direction, because GPS σ_z is 0.9 m.
Earlier runs with other parameters saw outliers as low as NIS 22.5.

### Consistency of the covariance

![consistency](doc/figures/consistency.png)

The estimation error divided by the filter's own σ should be N(0, 1), with
95.4 % within ±2σ. The filter gives x 98.8 %, y 98.4 %, z 96.4 % and yaw
97.4 %: it is **consistent to slightly conservative**, never overconfident.
Overconfidence is the dangerous direction, because it makes the gate reject
good fixes. The narrow yaw peak comes from the hover phases, where yaw σ grows
while the yaw error stays small (section 4.5).

### Accuracy, nominal mission

| Metric (32 runs, after the ground phase) | Mean | Worst |
|---|---:|---:|
| Horizontal RMS | 0.14 m | 0.22 m |
| Horizontal max | 0.31 m | 0.45 m |
| z RMS | 0.13 m | 0.25 m |
| Yaw RMS | 1.0° | 2.7° |
| Velocity RMS | 0.049 m/s | 0.059 m/s |
| Final gyro-bias error | 1e-4 rad/s | 2e-4 rad/s |

For comparison, GPS alone (`--sensors imu,gps`) gives 0.39–0.43 m horizontal
RMS on the same missions, three times worse. Without VO, the gyro bias is also
no longer observable in flight.

---

## 7. §4 Flight on the estimate

`estimated_mission_node` uses `/localization/estimate` as its **only** position
and yaw feedback. It sends ArduPilot **velocity and yaw-rate** setpoints on
`/mavros/setpoint_raw/local`. With position setpoints, ArduPilot would close the
position loop on its own EKF. With velocity setpoints, the loop is closed here,
on our estimate.

### Control law

With $`\hat{\mathbf p}, \hat\psi`$ the estimate and $`\mathbf p^*`$ the active
waypoint, $`\mathbf e = (\mathbf p^* - \hat{\mathbf p})_{xy}`$:

```math
\mathbf v_{xy} = \frac{\mathbf e}{\|\mathbf e\|}\,\min\!\big(v_{max},\ k_{xy}\|\mathbf e\|\big),
\qquad
v_z = \operatorname{clamp}\!\big(k_z (z^* - \hat z),\ \pm v_{z,max}\big),
\qquad
\dot\psi = \operatorname{clamp}\!\big(k_\psi\,\operatorname{wrap}(\psi_0 - \hat\psi),\ \pm\dot\psi_{max}\big)
```

The parameters are $`v_{max}`$ = 0.5 m/s, $`k_{xy}`$ = $`k_z`$ = 0.8 s⁻¹,
$`v_{z,max}`$ = 0.4 m/s, $`k_\psi`$ = 1.0 s⁻¹ and $`\dot\psi_{max}`$ = 0.3 rad/s.
The drone flies straight lines at 0.5 m/s, slows down inside 0.6 m, and holds
the origin heading. The yaw error uses `angles::shortest_angular_distance`, so
it is wrap-safe.

### Mission sequence (unattended after launch)

1. **WAIT_READY**: FCU connected, an estimate younger than 0.5 s with
   σ_xy < 0.3 m. Settle on the ground for 10 s of sim time, and until the
   gyro-bias σ (read from `twist.covariance[35]`) is below 2.5e-4 rad/s. That
   estimate becomes the **mission origin**: x, y, z and yaw.
2. **SET_GUIDED → ARM**: retried every 2 s or 3 s until accepted.
3. **TAKEOFF**: MAVROS takeoff service to 2 m. The phase ends when the
   **estimated** height reaches 70 % of 2 m.
4. **CLIMB**: velocity control to origin + (0, 0, 2 m).
5. **ROUTE**: (0,0) → (0,−4) → (2.5,−4) → (2.5,0) → (0,0), twice, at 2 m. A
   waypoint is reached when the estimate is within 0.3 m horizontally and
   0.35 m vertically.
6. **FINAL_HOLD**: 3 s above the origin, then **LAND** mode, then wait for the
   disarm and log `MISSION COMPLETE` with the landing offset and flight time.

The route is 26 m at 0.5 m/s. With climb, hold and landing, the mission takes
about 70–80 s.

**Watchdogs.** An estimate older than 0.5 s → zero-velocity hover; older than
3 s, or σ_xy > 2 m → LAND. A real non-GUIDED mode held for 1.5 s counts as a
pilot takeover and stops the setpoints. An empty mode or a lost link, which
MAVROS reports on a missed heartbeat, is treated as unknown, and the node keeps
flying.

**The GPS outage** needs nothing in the controller: the estimator carries the
position on VO, and the controller keeps flying the estimate.

---

## 8. Parameters

All estimator values are in `drone_localization/config/estimator.yaml`, and
all flight values in `localization_flight/config/mission.yaml`.

### Process noise Q

| Parameter | Value | Meaning |
|---|---:|---|
| `accel_xy` | 0.1 m²/s³ | horizontal white-acceleration density $`q_{x,y}`$ |
| `accel_z` | 0.1 m²/s³ | vertical white-acceleration density $`q_z`$ |
| `gyro_noise` | 0.004 rad/s | gyro noise per sample $`\sigma_g`$ (measured 0.0039) |
| `gyro_rate` | 100 Hz | $`f_g`$, converts $`\sigma_g`$ to a density |
| `bias_walk` | 2e-5 rad/s/√s | bias random walk $`\sigma_{bw}`$ |

### Measurement noise R

| Measurement | Value |
|---|---|
| GPS | message covariance: σ 0.6, 0.6, 0.9 m |
| VO body velocity | max(message σ, `vo_velocity_sigma` = 0.3 m/s) per axis |
| VO-yaw bias | from `vo_pose_yaw_sigma` 0.0052 rad, $`\sigma_g`$, `vo_yaw_rate_sigma` 0.005 rad/s, window `vo_yaw_window` 2 s |
| ZARU | $`\sigma_g^2/n`$ + `zaru_rate_sigma`² (2e-4 rad/s), every `rest_update_period` 1 s |
| ZUPT | `zupt_sigma` 0.03 m/s |

### Initial covariance P0

| Parameter | Value |
|---|---|
| `init_gps_samples` | 10 fixes, median, $`P_{pp} = (\pi/2)\,\bar\Sigma_{gps}/n`$ (σ ≈ 0.24 m) |
| `init_yaw`, `init_yaw_sigma` | π/2 (spawn heading), 0.052 rad (3°) |
| `init_velocity_sigma` | 0.2 m/s |
| `init_bias_sigma` | 0.03 rad/s, used if fewer than 10 gyro samples arrived |
| `init_bias_min_sigma` | 0.003 rad/s, floor on the ground-mean bias σ |

### Gates and timing

| Parameter | Value | Meaning |
|---|---:|---|
| `gate_chi2_3dof` | 16.27 | χ²₃ at 99.9 %: GPS, VO velocity, ZUPT |
| `gate_chi2_1dof` | 10.83 | χ²₁ at 99.9 %: VO-yaw bias, ZARU |
| `gps_max_consecutive_rejections` | 5 | then inflate the position covariance |
| `max_measurement_lag` | 0.05 s | late measurements applied at the filter time |
| `gps_timeout`, `vo_timeout`, `imu_timeout` | 1.0, 0.3, 0.1 s | loss detection (logging and the VO-yaw baseline) |
| `rest_enter_height` / `rest_exit_height` | 0.3 / 0.4 m | resting-detector hysteresis |
| `rest_enter_speed` / `rest_exit_speed` | 0.1 / 0.25 m/s | |
| `rest_enter_time` | 1.0 s | |

Topic and frame parameters: `gps_topic`, `vo_topic`, `imu_topic`,
`estimate_topic`, `map_frame`, `body_frame`, `vo_frame`, `status_period_s`.

### Flight

| Parameter | Value |
|---|---|
| `route`, `laps`, `altitude` | the §4 offsets, 2 laps, 2.0 m |
| `kp_xy`, `max_speed_xy` | 0.8 s⁻¹, 0.5 m/s |
| `kp_z`, `max_speed_z` | 0.8 s⁻¹, 0.4 m/s |
| `kp_yaw`, `max_yaw_rate` | 1.0 s⁻¹, 0.3 rad/s |
| `accept_xy`, `accept_z` | 0.3 m, 0.35 m |
| `origin_max_sigma`, `ground_settle_s`, `settle_max_bias_sigma` | 0.3 m, 10 s, 2.5e-4 rad/s |
| `takeoff_reached_fraction`, `takeoff_timeout_s`, `climb_tolerance` | 0.7, 60 s, 0.25 m |
| `estimate_timeout_s`, `estimate_lost_land_s`, `max_position_sigma` | 0.5 s, 3 s, 2 m |
| `mode_abort_after_s`, `final_hold_s`, `setpoint_rate_hz` | 1.5 s, 3 s, 20 Hz |

---

## 9. Design choices: pros and cons

| Choice | Pros | Cons |
|---|---|---|
| **EKF with the nonlinear VO body-velocity model** (instead of rotating VO with the current yaw estimate, a linear KF) | Exact Jacobian; VO velocity also corrects yaw while moving; no approximation to defend | Needs a Jacobian (verified by a numeric test); linearisation error at large yaw errors |
| **Predict on every IMU message**, measurements predicted to their stamp | Uses the fastest sensor as the clock; exact stamps; no synchronisation | Measurements more than 0.05 s late are dropped instead of being replayed |
| **One generic gated update** for all sensors | Every measurement gets the same numerical safeguards; small code | All models must provide H explicitly |
| **χ² gate at 99.9 %** on NIS | Statistically justified, adapts to P (works after outages); 64/64 outliers rejected | About 0.6 good fixes rejected per flight |
| **Covariance inflation after 5 rejections** | Cannot lock out GPS for good; never resets the state | A burst of 5 real outliers would widen P briefly |
| **Relative VO yaw for the bias**, not absolute VO yaw | Immune to the `vo_odom` drift since simulator start | Absolute yaw comes only from motion (unobservable in hover) |
| **ZARU and ZUPT on the ground** | Bias known before takeoff, so yaw holds in hover; velocity pinned at rest | Needs a resting detector, and a false "resting" would be harmful (hysteresis plus ZUPT gating guard it) |
| **Inflated VO R (0.3 m/s floor)** | Covers time-correlated VO bias; consistent covariance | Uses less of the VO information than white noise would allow |
| **Median GPS initialisation, ground gyro mean as bias** | No truth, no hard-coded pose; robust to an early outlier | The drone must stand still for about 2 s at start |
| **Separate flight node** (not the A1 `mission_executor`) | Provably no forbidden feedback; estimator and controller in separate processes, so filter work never delays the 20 Hz setpoints | Does not reuse the A1 node, which the common rules describe as the base |
| **Velocity + yaw-rate setpoints** | The position loop is closed on our estimate, not on ArduPilot's EKF | Takeoff and LAND still use ArduPilot's own modes (allowed services) |
| **C++/Eigen core with a CSV replay tool** | Live node, replay and tests run the same code; deterministic regression tests | Python tools need the binary built |

---

## 10. Tests

```bash
colcon test --packages-select drone_localization localization_flight --event-handlers console_direct+
```

**`test_ekf`, 20 unit tests:**

| Area | Tests |
|---|---|
| EKF maths | `PredictConstantVelocity`, `PredictRejectsNonIncreasingTime`, `YawIntegratesBiasCorrectedRateAndWraps`, `PositionUpdateMovesTowardMeasurementAndShrinksCovariance`, `GateRejectsOutlierWithoutChangingState`, `RandomUpdatesKeepCovariancePsd`, `BodyVelocityJacobianMatchesNumericalDerivative`, `BodyVelocityUpdateRotatesIntoWorld` |
| Localizer | `InitialisesFromMedianOfGpsAndGyroMean`, `MeasurementTiming`, `StationaryConvergence`, `RelativeVoYawEstimatesGyroBiasInFlight`, `RelativeVoYawAtLargeSimTimeHasNoStartupSpike`, `ZeroRateUpdateKeepsYawStillDuringLongGroundWait`, `ZeroVelocityUpdateDoesNotPinTakeoff` |
| §3 | `FifteenSecondGpsOutageStaysFiniteAndRecoversWithoutReset`, `VoDropoutCarriedByGps`, `VerticalFiveMetreOutlierRejectedEvenRightAfterOutage`, `ConsecutiveRejectionsInflateCovarianceInsteadOfLockingOut`, `NonFiniteInputsAreIgnored` |

**`test_closed_loop`, 3 tests:** the controller saturates and points at the
target; the route has 9 waypoints over two laps; and the real `Localizer` plus
the controller fly both laps on a vehicle model with a 15 s GPS outage and an
outlier. That run must give route time 45–110 s, cross-track error < 0.9 m,
altitude error < 0.6 m, final error < 0.6 m and estimate error < 0.8 m, and the
outlier must be rejected.

**Regression.** Eight fixed simulated runs replayed through `ekf_replay` give
bit-identical output before and after every refactor.

---

## 11. Assignment checklist

| Requirement | Section |
|---|---|
| Sensor-data QoS, header stamps used | 3 |
| Frame checks; VO twist is body-frame | 3, 4.4 |
| Rates, GPS noise, VO drift, gyro bias shown | 3 (stationary; moving and second seed open, see 12) |
| Second seed differs, same seed reproduces | 2.3, 3 |
| Truth never reaches the estimator | 1 |
| State `[x, y, z, vx, vy, vz, yaw, gyro_bias]` in this order | 4.1 |
| Constant-velocity prediction, gyro − bias, Δt from stamps | 4.2 |
| P maintained; Q and R configurable | 4.2, 4.3, 8 |
| Asynchronous updates; duplicate and out-of-order stamps handled | 4.7, 5 |
| Yaw wrapped in innovation and state | 4.2, 4.3, 4.4 |
| Gyro bias estimated | 4.4, 4.5 |
| GPS + documented VO fields, all flight states constrained | 4.4, 4.5 |
| VO body velocity: nonlinear model + Jacobian | 4.4 |
| Deliberate initialisation | 4.6 |
| Output topic and frame named, consumed by the controller | top table, 1, 7 |
| 15 s GPS outage, VO loss: continue, no reset, no NaN | 5, 6 |
| Innovation gate using the expected covariance, configurable | 4.3, 6, 8 |
| Smooth recovery | 5, 6 |
| Rejections and timeouts logged, not at sensor rate | 5 |
| No MAVROS or truth feedback in the controller | 1, 7 |
| Origin from the first valid estimate; 2 m; two laps; 0.5 m/s; land | 7 |
| Unattended through the outage | 7 |
| README: topic, frame, Q, R, P0, gates, equations, body-velocity treatment | this document, sections 4 and 8 |
| Choices, pros and cons, data-flow diagram | 9, 1 |
| Recording of characterisation, outlier, outage and full flight | open, see 12 |

---

## 12. Known limitations and open items

- **Recording still to do.** The deliverables ask for a rosbag or screen
  recording of the characterisation, one outlier rejection, the 15 s outage and
  the complete autonomous flight. The live flight and the live outage/outlier
  test have been run, but not yet recorded together.
- **§1 recordings.** The live recording in section 3 is stationary only and
  covers one seed. A moving recording (`characterisation_flight.py`) and a
  second-seed recording, plus a repeat of the first seed, are still to be made
  for the comparison.
- **Yaw is unobservable in hover** (section 4.5). It is mitigated by pinning
  the bias on the ground first.
- **Late measurements beyond 0.05 s are dropped**, not replayed.
- **VO's hidden biases grow with simulator uptime.** Start the sensor launch
  shortly before the mission, not long before it.
- **Takeoff and landing use ArduPilot's takeoff service and LAND mode**, which
  run on ArduPilot's own EKF. Both are allowed MAVROS services, and our
  estimate decides when takeoff ends and drives everything from the climb to
  the final hold.
- **Built and tested on one ROS 2 distribution.** A Humble build has not been
  checked yet.
