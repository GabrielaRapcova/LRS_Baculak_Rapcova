# A2 — Drone localisation: design and defence

This document covers Assignment 2, *Drone localisation*
([assignment](../../../assignments/assignment2/localization.md)), against the
documentation rules of
[A1.4](../../../assignments/assignment1/04_documentation_and_defence.md). For
each decision it says what was chosen, how it works, why, which alternatives
were rejected, and the pros and cons. Quick start, topics and parameters:
[README](README.md). Development notes per increment are archived in
[doc/development_log.md](doc/development_log.md). In this
document, §1–§4 always mean the assignment's sections; "section N" means a
section of this document.

An eight-state extended Kalman filter fuses noisy GPS, drifting visual odometry
(VO) and a biased yaw-rate gyro. A separate flight node flies the §4 route using
only that estimate as feedback.

| Result | Value | Section |
|---|---|---|
| Live autonomous flight (takeoff, 2 laps at 2 m, return, land) | completed unattended, landed **5.6 cm** from the takeoff point | 6.1 |
| Live horizontal error, VO and GPS available | **0.14 m RMS**, 0.30 m max | 6.1 |
| Live 6.8 s VO dropout in a corner | 0.70 m max, inside the filter's 2σ | 6.1 |
| Simulated 15 s GPS outage | 0.30 m mean, 0.52 m worst | 6.2 |
| Injected GPS outliers rejected | **64 / 64** (simulated); live 6.8 m outlier rejected, NIS 118 | 4, 6.2 |
| Good GPS fixes falsely rejected | 0.08 % (designed: 0.10 %) | 6.2 |
| Covariance consistency (errors within 2σ, ideal 95.4 %) | 96–100 % | 6.1, 6.2 |

---

## 1. System design

The estimator owns the state; the flight node owns the mission. They share one
topic, `/localization/estimate`, and run as separate processes. Nothing either
of them reads comes from MAVROS localisation or ground truth.

### Data processing

```mermaid
flowchart TD
    GPS["GPS 5 Hz<br/>PoseWithCovarianceStamped, map"] --> CHK
    VO["VO 30 Hz<br/>Odometry: body velocity, drifting yaw"] --> CHK
    IMU["IMU 100 Hz<br/>angular_velocity.z only"] --> CHK
    CHK["Frame, finite-value and stamp checks<br/>(header stamps, sim time)"] --> INIT
    INIT{"Initialised?"} -- "no: collect 10 GPS fixes<br/>and the ground gyro mean" --> I0["Initial state: GPS median,<br/>spawn yaw, v = 0, bias = gyro mean"]
    INIT -- yes --> TIME["Timing: predict to the measurement stamp;<br/>≤ 0.05 s late: apply now; older: drop"]
    TIME --> PRED["Prediction on every IMU sample:<br/>constant velocity, yaw += (ω − b)Δt"]
    TIME --> MEAS["Measurement models:<br/>GPS position · VO body velocity R(ψ)ᵀv<br/>VO-yaw over 2 s → bias · ZARU / ZUPT at rest"]
    MEAS --> GATE{"NIS ≤ χ²(99.9 %)?"}
    GATE -- yes --> UPD["Joseph-form update<br/>LDLT solve, symmetrise, finite check"]
    GATE -- "no: reject and log;<br/>5 GPS in a row → widen P" --> STATE
    I0 --> STATE
    PRED --> STATE["State x, covariance P"]
    UPD --> STATE
    STATE --> PUB["/localization/estimate (Odometry, map)<br/>/localization/estimate_state (x and σ)"]
    PUB --> ORG["Flight node: origin = estimate after 10 s ground settle"]
    ORG --> CTRL["Waypoint + saturated P control on the estimate"]
    CTRL --> SP["Velocity + yaw-rate setpoints → MAVROS → ArduPilot"]
```

### ROS interfaces and execution

```mermaid
flowchart LR
    subgraph P1["process: estimator_node (single-threaded executor)"]
        E["localization_estimator<br/>callbacks: on_gps, on_vo, on_imu<br/>(one mutually exclusive group, no timers)"]
    end
    subgraph P2["process: estimated_mission_node (single-threaded executor)"]
        F["estimated_mission<br/>callbacks: on_estimate, on_state<br/>20 Hz sim-time timer: phase machine + setpoints"]
    end
    subgraph P3["process: estimate_evaluator.py (optional)"]
        EV["estimate_evaluator"]
    end
    subgraph SIM["Gazebo, localization_sensor_sim, ArduPilot SITL, MAVROS"]
        S1["/localization/gps<br/>/localization/vo<br/>/localization/imu"]
        GT["/evaluation/ground_truth"]
        MS["/mavros/state"]
        MSP["/mavros/setpoint_raw/local"]
        SRV["services: /mavros/set_mode<br/>/mavros/cmd/arming, /mavros/cmd/takeoff"]
    end
    S1 -- "SensorDataQoS" --> E
    E -- "/localization/estimate<br/>Odometry, 100 Hz" --> F
    MS --> F
    F --> MSP
    F -. "async service calls" .-> SRV
    E -- "/localization/estimate_state" --> EV
    GT -. "evaluation only" .-> EV
```

**Threads.** Each node has one thread and one mutually exclusive callback group.
The estimator does all its work in its sensor callbacks; an 8×8 EKF step takes
far less than the 10 ms between IMU samples. Estimation and control are separate **processes**, which is
stronger than the assignment's hint of separate callback groups: filter work
can never delay the setpoint timer. Service calls are asynchronous with response
callbacks, so the timer never blocks.

| Node | Subscribes | Publishes / calls |
|---|---|---|
| `localization_estimator` | `/localization/gps`, `/localization/vo`, `/localization/imu` | `/localization/estimate`, `/localization/estimate_state` |
| `estimated_mission` | `/localization/estimate`, `/mavros/state` | `/mavros/setpoint_raw/local`; `set_mode`, `cmd/arming`, `cmd/takeoff` |
| `estimate_evaluator` (optional) | `/evaluation/ground_truth`, `/localization/estimate_state` | `/evaluation/estimate_error` (plotting only) |

`ros2 node info /localization_estimator` and `ros2 node info /estimated_mission`
show these lists on the running system. `ros2 topic info -v
/evaluation/ground_truth` shows that only the evaluator subscribes to truth.

**Code structure.** `Ekf` (`ekf.hpp/.cpp`) is the maths: predict, one generic
gated update, measurement models. `Localizer` (`localizer.hpp/.cpp`) is the
sensor logic: initialisation, timing, gating policy, loss and recovery. The ROS
node (`estimator_node.cpp`), the offline replay (`ekf_replay.cpp`) and the unit
tests all run the same `Localizer`, so offline results describe the live
filter. The flight node is `estimated_mission_node.cpp` (phases, MAVROS) with
`route_controller.cpp` (control law, waypoints).

---

## 2. Sensor characterisation (§1)

**Acquisition.** All three subscriptions use `rclcpp::SensorDataQoS()` (best
effort, as the sensor publisher). Every message is processed at its header
stamp in simulation time, never at its arrival time. Frames are checked: GPS in
`map`, VO in `vo_odom` with child `base_link`. A wrong frame is ignored, with a
warning throttled to once per 5 s. The VO twist is a body-frame velocity and is
never treated as ENU (section 3.3).

**Tools.** `sensor_check_node` reports rates, gaps, stamp order, frames and the
truth-free noise, bias and drift live. `characterize_sensors.py` turns a
recorded bag into plots and a summary; `--compare` checks a second seed
(Appendix A).

Live Gazebo recording `char_20261130_231913`: 36 s, stationary.

| Quantity | Measured | Sensor configuration |
|---|---|---|
| Rates | GPS 5.00 Hz, VO 30.00 Hz, IMU 100.00 Hz; no out-of-order stamps | 5 / 30 / 100 Hz |
| GPS noise σ (x, y, z) | 0.56, 0.61, 0.93 m | 0.6, 0.6, 0.9 m |
| VO position drift (stationary) | 0.31 m in 36 s (0.50 m/min); yaw −2.2° | random-walk biases |
| VO body-velocity noise σ | 0.043 m/s per axis | 0.03 m/s + bias |
| Gyro Z bias / noise | **−0.0170 rad/s** / 0.0039 rad/s | mean 0.02, random sign / 0.004 |

The VO stamps alternate between 30 and 40 ms because a 30 Hz schedule runs on
the 10 ms simulation clock.

![rates](doc/figures/live_rates.png)
![GPS noise](doc/figures/live_gps_noise.png)
![VO drift](doc/figures/live_vo_drift.png)
![gyro bias](doc/figures/live_gyro_bias.png)

**Seeds.** The sensor model draws its hidden biases from the seed. Repeating a
seed reproduces the gyro bias, the VO bias and scale, and the GPS error
sequence (correlation ≈ 1); another seed changes them. In the offline simulator,
seed 42 draws a gyro bias of −0.028 rad/s and seed 73 +0.018 rad/s.

---

## 3. Estimator design (§2)

### 3.1 Filter, state and prediction

**Chosen:** an EKF with exactly the mandated state, predicted on every IMU
message.

```math
\mathbf{x} = \begin{bmatrix} p_x & p_y & p_z & v_x & v_y & v_z & \psi & b \end{bmatrix}^\top
```

Position and velocity are in the ENU `map` frame. $`\psi`$ is in
$`(-\pi, \pi]`$; the true yaw rate is $`\omega_z - b`$. With $`\Delta t`$ from the
stamps:

```math
\mathbf p_{k+1} = \mathbf p_k + \mathbf v_k\Delta t,\quad
\mathbf v_{k+1} = \mathbf v_k,\quad
\psi_{k+1} = \operatorname{wrap}\big(\psi_k + (\omega_z - b_k)\Delta t\big),\quad
b_{k+1} = b_k
```

```math
F = \begin{bmatrix}
I_3 & \Delta t\, I_3 & 0 & 0\\
0 & I_3 & 0 & 0\\
0 & 0 & 1 & -\Delta t\\
0 & 0 & 0 & 1
\end{bmatrix},\qquad
P^- = F P F^\top + Q
```

```math
Q_{p_i v_i} = q_i \begin{bmatrix} \Delta t^3/3 & \Delta t^2/2 \\ \Delta t^2/2 & \Delta t \end{bmatrix},\qquad
Q_{\psi\psi} = \frac{\sigma_g^2}{f_g}\Delta t,\qquad
Q_{bb} = \sigma_{bw}^2\Delta t
```

$`q_i`$ is the white-acceleration density, $`\sigma_g`$ the gyro noise per
sample at rate $`f_g`$, and $`\sigma_{bw}`$ the bias random walk. The term
$`\partial\psi/\partial b = -\Delta t`$ correlates yaw and bias errors, so every
later yaw correction also corrects the bias.

**Why / alternatives.** A linear KF would need VO velocity rotated into ENU with
the current yaw estimate before the update. That is allowed, but it treats an
estimated yaw as exact, and the VO velocity could no longer correct yaw. A UKF
would handle the one nonlinearity (yaw) no better at 8 states, and its sigma
points are harder to explain and test. The IMU is the fastest sensor and drives
yaw, so it is the natural clock.

**Pros:** exact use of every stamp, cheap (8×8), standard and explainable.
**Cons:** linearisation error if the yaw error became large (it stays within a
few degrees: 1.7° live, 1.0° RMS in simulation). The constant-velocity model lags at corners when VO is missing
(section 6.1).

### 3.2 One gated measurement update

**Chosen:** every measurement goes through one function,
`Ekf::update(r, H, R, γ)`:

```math
\begin{aligned}
\mathbf r &= \mathbf z - h(\hat{\mathbf x}^-), \qquad S = H P^- H^\top + R\\
\varepsilon &= \mathbf r^\top S^{-1}\mathbf r \qquad\text{(NIS; reject if } \varepsilon > \gamma = \chi^2_m(0.999)\text{)}\\
K &= P^- H^\top S^{-1}, \qquad \hat{\mathbf x}^+ = \hat{\mathbf x}^- + K\mathbf r,\quad \psi^+ \leftarrow \operatorname{wrap}(\psi^+)\\
P^+ &= (I - KH)\,P^-\,(I - KH)^\top + K R K^\top, \qquad P^+ \leftarrow \tfrac12\big(P^+ + P^{+\top}\big)
\end{aligned}
```

- **S is never inverted.** One LDLT factorisation gives both the NIS and the
  gain, $`K = (S^{-1} H P^-)^\top`$. If S is not positive definite, the update is
  refused.
- **The Joseph form** keeps P positive semi-definite under round-off and
  suboptimal gains. The short form $`(I-KH)P`$ does not.
- **Nothing non-finite is committed.** A NaN or Inf result keeps the previous
  state and is logged and counted.

**NIS** is the squared Mahalanobis distance of the measurement from the
prediction. For a consistent filter and a good measurement,
$`\varepsilon \sim \chi^2_m`$ with mean $`m`$, the measurement dimension. It
judges a disagreement against the current uncertainty of both the estimate and
the sensor, per direction. The same 2 m difference is more suspicious
horizontally (GPS σ 0.6 m) than vertically (0.9 m), and less suspicious after
an outage, when P has grown.

**Why / alternatives.** One function means one set of numerical safeguards for
every sensor. The alternative, a hand-written update per sensor, repeats them
and invites mistakes. **Cons:** every model must supply H explicitly.

### 3.3 Which measurements are fused

| Measurement | $`h(\mathbf x)`$ | $`R`$ | Gate | Constrains |
|---|---|---|---|---|
| GPS position | $`\mathbf p`$, $`H = [I_3\ 0\ 0\ 0]`$ | message covariance | 16.27 | position |
| VO body velocity (`twist.linear`, base_link) | $`R_z(\psi)^\top\mathbf v`$, nonlinear | max(message σ, 0.3 m/s)² per axis | 16.27 | velocity; yaw while moving |
| VO yaw change over 2 s | $`b`$ | see section 3.4 | 10.83 | gyro bias in flight |
| Zero-rate update (ZARU), at rest | $`b`$ | $`\sigma_g^2/n + \sigma_{zaru}^2`$ | 10.83 | gyro bias on the ground |
| Zero-velocity update (ZUPT), at rest | $`\mathbf v`$ | $`\sigma_{zupt}^2 I_3`$ | 16.27 | velocity on the ground |

**VO body velocity: the genuine nonlinear EKF measurement.** With
$`c = \cos\psi`$, $`s = \sin\psi`$:

```math
h(\mathbf x) = \begin{bmatrix} c\,v_x + s\,v_y \\ -s\,v_x + c\,v_y \\ v_z \end{bmatrix},\qquad
H = \begin{bmatrix}
0\ 0\ 0 & c & s & 0 & -s\,v_x + c\,v_y & 0\\
0\ 0\ 0 & -s & c & 0 & -c\,v_x - s\,v_y & 0\\
0\ 0\ 0 & 0 & 0 & 1 & 0 & 0
\end{bmatrix}
```

The filter rotates its own state into the body frame instead of rotating the
measurement into ENU. That way the yaw column of H lets VO correct the heading.
The unit test `BodyVelocityJacobianMatchesNumericalDerivative` checks H against
finite differences on 20 random states.

**Not fused, and why.**
- *VO position*: it is the integral of the same VO velocity, so it adds drift
  and no new information.
- *Absolute VO yaw*: the `vo_odom` yaw random-walks from the moment the sensor
  simulator starts. Fused, it put the yaw error within 2σ only 48–69 % of the
  time in tests.
- *VO angular twist*: never filled by the simulator (zero, covariance 1e6).

**Pros:** every flight state is constrained, without trusting the drifting VO
pose. **Cons:** absolute yaw is observable only while moving (section 3.4).

### 3.4 Gyro bias and yaw observability

**Bias in flight, from relative VO yaw.** Over a window
$`W = t_b - t_a \ge 2`$ s, with $`G`$ the gyro integral and $`V`$ the VO yaw
change:

```math
G = \Delta\psi + bW + n_G,\qquad V = \operatorname{wrap}\big(\psi_{vo}(t_b) - \psi_{vo}(t_a)\big) = \Delta\psi + n_V
```

```math
z_b = \frac{G - V}{W},\qquad
R = \Big(\frac{\sqrt2\,\sigma_{vo,\psi}}{W}\Big)^2 + \Big(\frac{\sigma_g\sqrt{W/f_g}}{W}\Big)^2 + \sigma_{vo,\dot\psi}^2
```

The true turn $`\Delta\psi`$ cancels. VO only needs to be good over 2 s, which
it is even though its absolute yaw drifts. The gyro integral is evaluated
exactly at the VO stamps.

**Bias on the ground, from ZARU.** A resting detector driven only by the
estimate applies ZARU and ZUPT once per second. It enters below 0.3 m above the
ground estimate, under 0.1 m/s, held for 1 s. It exits above 0.4 m or 0.25 m/s,
and immediately if a ZUPT is rejected. The bias is therefore known before
takeoff.

**Yaw in hover is unobservable.** GPS does not depend on yaw, and the gyro
measures only its rate. VO velocity carries yaw information in proportion to
$`|\mathbf v|`$: at $`\mathbf v = 0`$ the yaw column of H is zero. Rotating a
hovering drone in place would change none of the fused measurements, so in
hover yaw is only predicted and $`\sigma_\psi`$ grows. Once the drone moves,
GPS fixes the world-frame velocity, VO sees the same velocity in the body frame,
and the angle between them is the heading. Pinning the bias on the ground first
keeps the hover drift small: yaw stayed within 1.7° in the live flight.

**Alternatives.** Using the configured simulator bias is forbidden. A bias
estimated only from the ground mean, without a state, could not follow a
changing bias and would ignore the yaw–bias correlation. **Cons of the
choice:** a false "resting" would be harmful; the hysteresis and the ZUPT gate
guard against it.

### 3.5 Noise tuning

| | Value | Reason |
|---|---|---|
| GPS R | from the message (σ 0.6, 0.6, 0.9 m) | matches the measured noise; GPS NIS mean 2.95 against an ideal 3 |
| Gyro noise $`\sigma_g`$ | 0.004 rad/s | measured 0.0039 |
| VO velocity σ floor | **0.3 m/s**, ten times the white noise | VO bias and scale errors are correlated in time, but the filter assumes independent samples. At 0.05 m/s, only about 55 % of errors stayed within 2σ, and accuracy got *worse* because the bias dragged the position. |
| $`q_{xy}`$, $`q_z`$ | 0.1 m²/s³ | smooth flight at 0.5 m/s; higher values follow GPS noise |
| Bias random walk | 2e-5 rad/s/√s | the Gazebo bias is practically constant over a flight |

**Pros:** consistent covariance (section 6), which the gate relies on. **Cons:** VO
information is used conservatively.

### 3.6 Initialisation

The filter waits for 10 GPS fixes while the drone stands on the ground:

```math
\hat{\mathbf p}_0 = \operatorname{median}_i\,\mathbf z^{gps}_i,\quad P_{pp,0} = \frac{\pi}{2}\frac{\bar\Sigma_{gps}}{n};\qquad
\hat\psi_0 = \frac{\pi}{2},\ \sigma_\psi = 3^\circ;\qquad
\hat{\mathbf v}_0 = \mathbf 0,\ \sigma_v = 0.2\ \text{m/s};\qquad
\hat b_0 = \bar\omega_z,\ \sigma_b^2 = \max\Big(\frac{s_\omega^2}{m}, \sigma_{b,min}^2\Big)
```

The median is robust to an outlier among the first fixes; $`\pi/2`$ is the
variance ratio of the median to the mean. $`\pi/2`$ is also the known spawn
heading. The bias is the mean of the ~190 gyro samples received before
initialisation, floored at σ 0.003 rad/s.

**Alternatives:** the first fix alone (an outlier would start the filter 6 m
off), or truth (forbidden). **Cons:** about 2 s of standing still are needed.

### 3.7 Asynchronous timing

```
measurement stamped t:
  t >  filter time           → predict to t with the last gyro rate, then update
  t >= filter time − 0.05 s  → update at the filter time (slightly late)
  older                      → drop and count
IMU stamped ≤ filter time    → store the rate, never integrate twice
```

The IMU moves the filter forward to its stamp at 100 Hz. A VO or GPS message
stamped a few ms earlier often arrives just after the newer IMU sample, because
of callback order, transport and executor jitter. The 0.05 s tolerance (5 IMU
periods) accepts that. The error it introduces is at most
$`v\Delta t`$ = 0.5 m/s × 0.05 s = 2.5 cm, far below the GPS σ and the VO σ
floor.

**Alternative:** a rewind-and-replay buffer, which is exact but much more code
for no measurable gain here. **Cons:** a measurement more than 0.05 s late is
dropped.

---

## 4. Missing and bad measurements (§3)

**Gate.** All updates are gated on the NIS at $`\chi^2_m(0.999)`$: 16.27 for
3 DOF, 10.83 for 1 DOF. A good measurement is rejected 1 time in 1000. Because
the gate uses S, it widens automatically after an outage, when P is large, so
the first good fix after recovery is accepted and an outlier is not.

**Choice of threshold.** The injected outliers are 5–8 m in a random direction.
Over 64 simulated outliers the smallest NIS was 34.9 (median 67), including
those arriving as the first fix after a 15 s outage. The sweep below shows that
good fixes start to be rejected below about 10, and outliers start to pass
above about 35. 16.27 sits well inside the safe range. 21.11 (99.99 %) would
also work, but with less margin for the worst vertical outlier; earlier
parameter sets saw outliers as low as NIS 22.5.

![outlier margin](doc/figures/outlier_margin.png)

**Recovery without reset.**

```cpp
if (gps_consecutive_rejections_ >= config_.gps_max_consecutive_rejections) {   // 5
  ekf_.inflate_position_variance(innovation.cwiseAbs2());   // P_ii = max(P_ii, r_i^2); x unchanged
  gps_consecutive_rejections_ = 0;
}
```

The first fix after an outage goes through the normal gate and gain, so there
is no snap to one raw measurement. If the estimate has truly drifted and every
fix fails the gate, five rejections in a row widen P to the disagreement. The
next fixes then pass and pull the state back through the gain. Lock-out is
impossible, and the state is never overwritten.

| Mechanism | Protects against |
|---|---|
| Prediction on every IMU message; no reset, no freeze | stopping during an outage |
| Loss and recovery detected in sim time (GPS 1.0 s, VO 0.3 s, IMU 0.1 s), logged once per transition | silent outages, log spam |
| VO-yaw baseline restarted after a VO gap | a bias measurement spanning the gap |
| Stamps: predicted to, ≤ 0.05 s late accepted, older dropped; IMU stamps ≤ filter time not integrated | out-of-order and duplicate messages |
| Non-finite inputs ignored; non-finite results refused | NaN or Inf |
| LDLT positivity check, Joseph form, symmetrisation | loss of positive definiteness |
| Median initialisation | an outlier among the first fixes |
| Frame checks | wrong data source |
| Sim time jumping back > 1 s re-initialises (the only reset) | Gazebo reset |
| Warning if a second node publishes the estimate topic | two estimators interleaving (section 6.1) |
| Logging: transitions, rejections, a 5 s status line; VO rejections only the first and every 30th | printing at sensor rate |

Simulated §3 run, seed 42:

```text
[WARN] GPS REJECTED at t=185.20: NIS 66.8 > gate 16.27 (chi2, 3 DOF), innovation (-0.00, 4.38, 3.60) m = 5.67 m
[WARN] GPS LOST at t=204.01: no data for 1.01 s; continuing on the other sensors (position sigma 0.15, 0.13 m, velocity sigma 0.13 m/s)
[INFO] GPS RECOVERED at t=218.20 after 15.2 s (position sigma 0.26, 0.26 m, velocity sigma 0.14 m/s)
[WARN] GPS REJECTED at t=218.20: NIS 71.3 > gate 16.27 (chi2, 3 DOF), innovation (2.72, 3.51, 4.75) m = 6.50 m [first fix after outage]
[WARN] VO LOST at t=225.30: no data for 0.30 s; continuing on the other sensors (position sigma 0.14, 0.14 m, velocity sigma 0.21 m/s)
[INFO] VO RECOVERED at t=228.04 after 3.0 s (position sigma 0.32, 0.32 m, velocity sigma 0.35 m/s)
```

**Pros:** statistically justified and adaptive. **Cons:** about 0.6 good GPS
fixes are rejected per flight, at a cost of one skipped 5 Hz fix each. A burst
of 5 real outliers would widen P briefly.

---

## 5. Flight on the estimate (§4)

**A separate node instead of the A1 `mission_executor`.** The A1 node is built
around MAVROS local position as feedback and around the A1 mission files. Rewiring it would
leave a forbidden input one remap away. A small dedicated node makes it provable
from `ros2 node info` that the only position feedback is
`/localization/estimate`. It also runs in its own process, so filter work never
delays setpoints. **Con:** the A1 node is not reused, although the common rules
describe A2 as extending it.

**Velocity and yaw-rate setpoints, not position setpoints.** With position
setpoints, ArduPilot would close the position loop on its own EKF. With
`setpoint_raw/local` velocity and yaw rate, the loop is closed here, on our
estimate. With the estimate $`\hat{\mathbf p}, \hat\psi`$ and the active
waypoint $`\mathbf p^*`$, $`\mathbf e = (\mathbf p^* - \hat{\mathbf p})_{xy}`$:

```math
\mathbf v_{xy} = \frac{\mathbf e}{\|\mathbf e\|}\min\big(v_{max},\,k_{xy}\|\mathbf e\|\big),\qquad
v_z = \operatorname{clamp}\big(k_z(z^* - \hat z),\ \pm v_{z,max}\big),\qquad
\dot\psi = \operatorname{clamp}\big(k_\psi\operatorname{wrap}(\psi_0 - \hat\psi),\ \pm\dot\psi_{max}\big)
```

The parameters are $`v_{max}`$ = 0.5 m/s, $`k_{xy}`$ = $`k_z`$ = 0.8 s⁻¹,
$`v_{z,max}`$ = 0.4 m/s, $`k_\psi`$ = 1.0 s⁻¹ and $`\dot\psi_{max}`$ = 0.3 rad/s.
The drone flies straight lines at 0.5 m/s, slows down inside 0.6 m, and holds
the origin heading. The yaw error uses `angles::shortest_angular_distance`, so
it is wrap-safe.

**Sequence** (20 Hz phase machine, unattended after launch):

1. Wait for the FCU and an estimate younger than 0.5 s with σ_xy < 0.3 m. Settle
   10 s on the ground, and until the bias σ is below 2.5e-4 rad/s, so yaw holds
   in hover. That estimate becomes the **origin** (x, y, z, yaw).
2. GUIDED and arm, retried until accepted.
3. MAVROS takeoff to 2 m. The phase ends when the **estimated** height reaches
   70 %.
4. Climb to origin + 2 m on the estimate. Then (0,0) → (0,−4) → (2.5,−4) →
   (2.5,0) → (0,0), twice. A waypoint is reached within 0.3 m horizontally and
   0.35 m vertically.
5. Hold 3 s above the origin, LAND, wait for the disarm, and log
   `MISSION COMPLETE` with the landing offset.

**Takeoff and landing** use ArduPilot's takeoff service and LAND mode, which run
on ArduPilot's own EKF. Both are MAVROS services the assignment allows. Our
estimate decides when takeoff ends and drives everything from the climb to the
final hold.

**Watchdogs.** An estimate older than 0.5 s → zero-velocity hover. Older than
3 s, or σ_xy > 2 m → LAND. A real non-GUIDED mode held for 1.5 s counts as a
pilot takeover and stops the setpoints. An empty mode, which MAVROS reports on a
missed heartbeat, is treated as unknown, and the node keeps flying. The GPS
outage needs nothing in the controller: the estimator carries the position on
VO.

---

## 6. Evidence

### 6.1 Live flight

The full autonomous mission flown in Gazebo + ArduPilot SITL, with
`estimate_evaluator` recording truth for scoring only. VO was disabled with the
teacher's service for 6.8 s in the corner of lap 2.

![live flight](doc/figures/live_flight.png)

| Metric | VO and GPS available | 6.8 s VO dropout |
|---|---:|---:|
| Horizontal RMS / max | **0.14 / 0.30 m** | 0.39 / 0.70 m |
| z RMS / max | 0.15 / 0.52 m | 0.42 / 0.83 m |
| Velocity RMS | 0.064 m/s | 0.56 m/s |
| Yaw RMS / max (whole flight) | 0.47° / 1.7° | |
| Errors within 2σ (x, y, z, yaw) | 98.6, 100, 99.6, 100 % | 100 % |
| Airborne time; landing offset from takeoff | 62 s; **5.6 cm** | |

Without VO, the velocity is carried by GPS and the constant-velocity model. The
estimate therefore lags in the corner: the orange track in the figure. The
filter's 2σ grows to about 1 m at once and covers the error, and it is back near
0.4 m about 3 s after VO returns. During the dropout the estimated z
sagged, so the controller climbed the drone about 0.25 m before VO returned.

*Note on this run.* A second estimator was running by mistake:
`localization.launch.py` was started next to `mission.launch.py`, which already
includes the estimator. Both received the same sensors and agreed to within
1 cm after 30 s, so the flight was not affected. The numbers above use one
filter. The estimator now warns when another node publishes its topic.

Live §3 test (earlier run): GPS was lost and recovered after 12.8 s, and the
6.8 m outlier injected on the first fix afterwards was rejected with NIS 118.

### 6.2 Simulated statistics

`gating_report.py` replays 64 simulated missions through the real `Localizer`:
16 seeds × 2 heading modes × (nominal, §3). The §3 scenario has an outlier in
lap 1, a 15 s GPS outage in lap 2 with an outlier on the first fix after it, and
a 3 s VO dropout. The simulator is the course's own `sensor_model.py`. Every
update's NIS is logged with `ekf_replay --updates`.

![NIS distribution](doc/figures/nis_distribution.png)

| Update | DOF | Updates | Mean NIS (ideal = DOF) | Rejected |
|---|---:|---:|---:|---:|
| GPS position, good fixes | 3 | 46 240 | **2.95** | 0.08 % |
| VO body velocity | 3 | 289 600 | 0.06 | 0 |
| VO-yaw bias | 1 | 4 784 | 0.39 | 0 |
| ZARU | 1 | 3 600 | 0.79 | 0 |
| ZUPT | 3 | 3 600 | 0.07 | 0 |

GPS follows the χ²₃ law, and its false rejection rate matches the designed
0.1 %. VO, ZUPT and the VO-yaw bias sit far below their law **on purpose**:
their R is inflated for errors correlated in time (section 3.5). On the live stationary
recording, the GPS mean NIS was 2.91 with no rejections.

![GPS NIS timeline](doc/figures/gps_nis_timeline.png)

In this run both outliers sit far above the gate (NIS 67 and 71). During the
outage 2σ grows from 0.36 to 0.73 m and stays above the true error. Two good
fixes just above the gate were rejected, the expected 0.1 % at work.

![consistency](doc/figures/consistency.png)

Errors divided by the filter's own σ should be N(0, 1), with 95.4 % within
±2σ. The filter gives x 98.8 %, y 98.4 %, z 96.4 % and yaw 97.4 %: consistent
to slightly conservative, never overconfident. Overconfidence would make the
gate reject good fixes.

| 32 runs each | Nominal: mean / worst | §3 scenario: mean / worst |
|---|---:|---:|
| Horizontal RMS | 0.14 / 0.22 m | 0.18 / 0.27 m |
| z RMS | 0.13 / 0.25 m | – |
| Yaw RMS | 1.0 / 2.7° | – |
| Horizontal error during the 15 s GPS outage | – | 0.30 / 0.52 m |
| Horizontal error during the 3 s VO dropout | – | 0.61 / 0.90 m |
| Largest 10 ms correction at GPS recovery | – | 0.16 / 0.24 m |
| Outliers rejected | – | 64 / 64 |

GPS alone (`--sensors imu,gps`) gives 0.39–0.43 m horizontal RMS on the same
missions, three times worse.

### 6.3 Tests

`colcon test` runs 20 unit tests (`test_ekf`) and 3 closed-loop tests
(`test_closed_loop`).

- **EKF maths:** prediction, wrap, gate leaves the state unchanged, random
  updates keep P positive semi-definite, Jacobian against finite differences.
- **Localizer:** median initialisation, timing, bias from relative VO yaw, ZARU,
  ZUPT not pinning takeoff.
- **§3 tests:** 15 s GPS outage, VO dropout, a vertical 5 m outlier right after
  an outage, consecutive-rejection recovery, NaN inputs.
- **Closed loop:** the `Localizer` and controller fly both laps on a vehicle
  model through a 15 s outage and an outlier. Cross-track error < 0.9 m, final
  error < 0.6 m, outlier rejected.

Eight fixed replays are bit-identical before and after every refactor.

---

## 7. Known limitations

- **Yaw is unobservable in hover** (section 3.4). This is mitigated by pinning the
  bias on the ground; in flight yaw stays below 2°.
- **The constant-velocity model lags in corners when VO is missing**: 0.70 m
  live, within 2σ. A motion model with the commanded velocity would help, but
  the commands are not an allowed estimator input.
- **Measurements more than 0.05 s late are dropped**, not replayed.
- **VO's hidden biases grow with simulator uptime.** Start the sensor launch
  shortly before the mission.
- **Takeoff and LAND run on ArduPilot's own EKF** (allowed services).
- **Only one ROS 2 distribution built and tested so far**; a Humble build is
  still to be checked.
- **Two estimators can be started by mistake** (section 6.1). The estimator warns, but
  does not stop either one.

---

## 8. Defence preparation

**Small changes on request.** Parameters live in
`drone_localization/config/estimator.yaml` and
`localization_flight/config/mission.yaml`. Edit the file under `src/` and
either rebuild, or pass it directly without rebuilding:
`params:=$PWD/src/drone_localization/config/estimator.yaml` or
`mission_params:=$PWD/src/localization_flight/config/mission.yaml`.

| Request | Parameter | Expected effect |
|---|---|---|
| Stricter / looser outlier gate | `gate_chi2_3dof` (16.27) | 11.34 (99 %): ~1 % of good fixes rejected; 21.11: fewer false rejections, less margin |
| Trust VO more | `vo_velocity_sigma` (0.3) | 0.05: overconfident, errors leave 2σ, worse accuracy (`evaluate_replay.py --sim 42 vo_velocity_sigma=0.05`) |
| Smoother / faster estimate | `accel_xy`, `accel_z` (0.1) | lower: smoother, slower to follow turns; higher: follows GPS noise |
| Detect a GPS loss sooner | `gps_timeout` (1.0 s) | earlier LOST log; filtering itself is unchanged |
| Accept later messages | `max_measurement_lag` (0.05 s) | more late messages used; larger timing error |
| Fly faster / higher | `max_speed_xy` (0.5), `altitude` (2.0) | route time and height |
| Different route or laps | `route`, `laps` | waypoint list in ENU offsets from the origin |
| Tighter waypoints | `accept_xy` (0.3), `accept_z` (0.35) | more precise corners, longer flight |
| Shorter ground wait | `ground_settle_s` (10 s) | earlier takeoff, less certain bias |

**Questions to expect.**
- *Why is yaw unobservable in hover?* At v = 0 the VO yaw column of H vanishes,
  GPS does not depend on yaw, and the gyro gives only the rate (section 3.4).
- *Why a 0.05 s lag?* Callback and transport jitter around the 10 ms IMU step;
  the error is at most 2.5 cm (section 3.7).
- *What is NIS?* rᵀS⁻¹r, χ²-distributed for a consistent filter; the gate is its
  99.9 % point (sections 3.2 and 4).
- *Does the VO topic carry velocity?* Yes, `twist.linear` in `base_link`. The
  angular twist is empty (section 3.3).
- *Why Joseph form, why LDLT?* They keep P positive semi-definite and never
  invert S (section 3.2).
- *Why velocity setpoints?* So the loop closes on our estimate, not on
  ArduPilot's EKF (section 5).

**Evidence checklist.**

- [x] Live autonomous flight on the estimate (section 6.1)
- [x] Live GPS outage and outlier rejection (section 6.1)
- [x] Live sensor characterisation, stationary (section 2)
- [ ] Moving characterisation recording and a second-seed recording, for the `--compare` check
- [ ] Rosbag or screen recording of the characterisation, an outlier rejection, the 15 s outage and the complete flight, committed or linked here
- [ ] Fresh-clone build on the lab machine (Humble and Jazzy)

---

## Appendix A. Build and run

### Build and test

From `ros2_ws`:

```bash
colcon build --packages-select drone_localization localization_flight
source install/setup.bash
# localization_sensor_sim lives at the repository root; build it into the same workspace:
colcon build --base-paths src ../localization_sensor_sim \
  --packages-select localization_sensor_sim drone_localization localization_flight
colcon test --packages-select drone_localization localization_flight --event-handlers console_direct+
colcon test-result --verbose
```

Dependencies are standard ROS 2 packages (`rclcpp`, Eigen, `angles`, `tf2`,
`tf2_geometry_msgs`, `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `std_msgs`,
`mavros_msgs`, `ament_cmake_gtest`) plus NumPy and Matplotlib for the tools.
Install missing ones with `rosdep install --from-paths src -y --ignore-src`.

### Simulator (repository root, one terminal each)

```bash
GZ_SIM_RESOURCE_PATH="$PWD/models:${GZ_SIM_RESOURCE_PATH:-}" \
  gz sim -r -v 4 --seed 42 "$PWD/worlds/fei_lrs_gazebo_localization.world"
scripts/run_sitl.sh
scripts/run_mavros.sh
ros2 launch localization_sensor_sim localization_sensors.launch.py seed:=42
```

Use the same seed for both. On an NVIDIA machine, prefix `gz sim` with
`__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`
to render on the GPU.

### Mission (§4)

```bash
ros2 launch localization_flight mission.launch.py                    # estimator + flight
ros2 launch localization_flight mission.launch.py evaluator:=true    # + truth evaluator
ros2 launch localization_flight mission.launch.py fly:=false         # estimator only
```

`mission.launch.py` **includes the estimator**: do not start
`localization.launch.py` next to it. Arguments: `evaluator` (false), `fly`
(true), `mission_params` (installed `mission.yaml`), plus `params` and
`evaluation_dir`, which are passed on to the estimator launch.

### Estimator only

```bash
ros2 launch drone_localization localization.launch.py [params:=FILE] [evaluator:=true] [evaluation_dir:=DIR]
ros2 bag play BAG --clock --topics /localization/gps /localization/vo /localization/imu /evaluation/ground_truth
```

The evaluator writes `estimate.csv`, `truth.csv` and `errors.png` to
`evaluation_dir` on Ctrl-C. A relative path is resolved against the directory
the launch was started from.

### Teacher's test services

```bash
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool "{data: false}"   # GPS outage
ros2 service call /localization/set_gps_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool "{data: false}"    # VO loss
ros2 service call /localization/set_vo_enabled std_srvs/srv/SetBool "{data: true}"
ros2 service call /localization/inject_gps_outlier std_srvs/srv/Trigger "{}"           # one outlier
```

### §1 characterisation

```bash
ros2 launch drone_localization sensor_check.launch.py [window_s:=10.0]          # live check
ros2 run drone_localization record_characterisation.sh char_seed42             # terminal 1: record
ros2 run drone_localization characterisation_flight.py --ros-args -p use_sim_time:=true   # terminal 2
ros2 run drone_localization characterize_sensors.py char_seed42 [--out DIR]    # plots + summary.json
ros2 run drone_localization characterize_sensors.py char_seed42 --compare char_seed73
```

- `record_characterisation.sh` records `/clock`, the sensors, truth, the
  estimate, `/evaluation/estimate_error`, `/mavros/state` and `/rosout` to MCAP.
- `characterisation_flight.py` flies an open-loop profile: 20 s on the ground,
  takeoff, hover, a 0.5 m/s square, yaw turns, land. Its parameters are
  `ground_s`, `takeoff_alt`, `hover_s`, `speed`, `leg_s`, `yaw_rate`, `yaw_s`
  and `mavros_ns`.

### Offline tools (no Gazebo)

The simulator drives the course's `sensor_model.py`. Set
`LOCALIZATION_SENSOR_SIM_DIR=<repo>/localization_sensor_sim` if that package is
not built in the workspace.

```bash
ros2 run drone_localization ekf_replay EVENTS.csv [--updates FILE] [key=value ...]
ros2 run drone_localization evaluate_replay.py --sim 42 [--sim 73] [--yaw-follow] [--sensors imu,gps] [key=value ...]
ros2 run drone_localization evaluate_replay.py --bag BAG [--recorded]
ros2 run drone_localization gating_report.py [--seeds 42 73 ...] [--out DIR] [key=value ...]
```

- `ekf_replay` reads `imu,t,gyro_z`, `gps,t,x,y,z,var_x,var_y,var_z` and
  `vo,t,yaw,vbx,vby,vbz,var_vx,var_vy,var_vz` lines. It prints the state and σ
  after every prediction; with `--updates`, it also writes every gated update as
  `sensor,t,nis,dof,accepted`.
- `key=value` overrides any filter parameter of Appendix B.

### Watching it run

```bash
rviz2 --ros-args -p use_sim_time:=true
ros2 run plotjuggler plotjuggler --ros-args -p use_sim_time:=true
ros2 topic echo /localization/estimate_state --field data
```

- **RViz:** Fixed Frame `map`. Add an Odometry display on
  `/localization/estimate` with Keep 1, Covariance → Position on and
  Orientation off; this draws the position ellipsoid. Add the same topic again
  with Keep 1000 and no covariance for the trail.
- **PlotJuggler:** subscribe to `/localization/estimate_state` (σ, indices
  9–16) and `/evaluation/estimate_error`, and plot each error against ±2σ.

## Appendix B. Parameters

### Estimator (`estimator.yaml`)

| Group | Parameter | Value |
|---|---|---|
| Q | `accel_xy`, `accel_z` | 0.1, 0.1 m²/s³ |
| Q | `gyro_noise`, `gyro_rate` | 0.004 rad/s, 100 Hz |
| Q | `bias_walk` | 2e-5 rad/s/√s |
| R | GPS | message covariance |
| R | `vo_velocity_sigma` | 0.3 m/s (floor on the message σ) |
| R | `vo_yaw_window`, `vo_pose_yaw_sigma`, `vo_yaw_rate_sigma` | 2 s, 0.0052 rad, 0.005 rad/s |
| R | `zaru_rate_sigma`, `zupt_sigma`, `rest_update_period` | 2e-4 rad/s, 0.03 m/s, 1 s |
| P0 | `init_gps_samples` | 10 (median; σ ≈ 0.24 m) |
| P0 | `init_yaw`, `init_yaw_sigma` | π/2, 0.052 rad (3°) |
| P0 | `init_velocity_sigma` | 0.2 m/s |
| P0 | `init_bias_sigma`, `init_bias_min_sigma` | 0.03 (without gyro samples), 0.003 rad/s |
| Gates | `gate_chi2_3dof`, `gate_chi2_1dof` | 16.27, 10.83 (99.9 %) |
| Gates | `gps_max_consecutive_rejections` | 5 |
| Timing | `max_measurement_lag` | 0.05 s |
| Timing | `gps_timeout`, `vo_timeout`, `imu_timeout` | 1.0, 0.3, 0.1 s |
| Resting | `rest_enter_height`, `rest_exit_height` | 0.3, 0.4 m |
| Resting | `rest_enter_speed`, `rest_exit_speed`, `rest_enter_time` | 0.1, 0.25 m/s, 1.0 s |
| Topics | `gps_topic`, `vo_topic`, `imu_topic`, `estimate_topic` | `/localization/…` |
| Frames | `map_frame`, `body_frame`, `vo_frame` | `map`, `base_link`, `vo_odom` |
| Logging | `status_period_s` | 5 s |

### Flight (`mission.yaml`)

| Parameter | Value |
|---|---|
| `route`, `laps`, `altitude` | the §4 offsets, 2, 2.0 m |
| `kp_xy`, `max_speed_xy` | 0.8 s⁻¹, 0.5 m/s |
| `kp_z`, `max_speed_z` | 0.8 s⁻¹, 0.4 m/s |
| `kp_yaw`, `max_yaw_rate` | 1.0 s⁻¹, 0.3 rad/s |
| `accept_xy`, `accept_z` | 0.3 m, 0.35 m |
| `origin_max_sigma`, `ground_settle_s`, `settle_max_bias_sigma` | 0.3 m, 10 s, 2.5e-4 rad/s |
| `takeoff_reached_fraction`, `takeoff_timeout_s`, `climb_tolerance` | 0.7, 60 s, 0.25 m |
| `estimate_timeout_s`, `estimate_lost_land_s`, `max_position_sigma` | 0.5 s, 3 s, 2 m |
| `mode_abort_after_s`, `final_hold_s`, `setpoint_rate_hz` | 1.5 s, 3 s, 20 Hz |

## Appendix C. Topics and message fields

| Topic | Type | Fields |
|---|---|---|
| `/localization/estimate` | `nav_msgs/Odometry` | frame `map` (ENU), child `base_link`. Position, yaw quaternion, pose covariance from P (roll/pitch 1e6 = unknown), body-frame twist, `twist.covariance[35]` = bias variance. Published at the IMU rate. |
| `/localization/estimate_state` | `std_msgs/Float64MultiArray` | `[0 t, 1–3 p, 4–6 v, 7 yaw, 8 b, 9–16 σ of those 8]` |
| `/evaluation/estimate_error` | `std_msgs/Float64MultiArray` | `[t, ex, ey, ez, evx, evy, evz, eyaw]`, estimate − truth in ENU (evaluation only) |
| `/localization/vo` (input) | `nav_msgs/Odometry` | `twist.linear` = body velocity in `base_link` (fused). Pose = drifting `vo_odom` position and yaw (only yaw *changes* used). `twist.angular` empty. |

## Appendix D. Assignment checklist

| Requirement | Section |
|---|---|
| Sensor-data QoS, header stamps, frame checks, body-frame VO | 2, 3.3 |
| Rates, GPS noise, VO drift, gyro bias; second seed | 2 (moving and second-seed recordings open, section 8) |
| No truth or MAVROS localisation in estimator or controller | 1 |
| State `[x, y, z, vx, vy, vz, yaw, gyro_bias]`, constant velocity, gyro − bias, Δt from stamps | 3.1 |
| P maintained; Q and R configurable | 3.1, 3.5, App. B |
| Asynchronous updates; duplicate and out-of-order stamps | 3.7, 4 |
| Yaw wrapped in state and innovation | 3.1–3.4 |
| Gyro bias estimated | 3.4 |
| GPS + documented VO fields; all flight states constrained | 3.3, 3.4 |
| VO body velocity: nonlinear model + Jacobian | 3.3 |
| Deliberate initialisation | 3.6 |
| Output topic and frame named, consumed by the controller | 1, App. C |
| 15 s GPS outage, VO loss; no reset, no NaN; smooth recovery | 4, 6 |
| Innovation gate with the expected covariance, configurable | 3.2, 4 |
| Rejections and timeouts logged, not at sensor rate | 4 |
| Origin from a valid estimate; 2 m; two laps; 0.5 m/s; land; unattended | 5, 6.1 |
| Choices, pros and cons, diagrams | 1, 3–5 |
| Recording of characterisation, outlier, outage and complete flight | open (section 8) |
