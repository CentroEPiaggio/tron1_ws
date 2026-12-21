# Architecture

```
            tron1_planning (teleop)           tron1_eval (scenario_runner)
                 │ /tron1/cmd_vel, /tron1/body_ref, /tron1/estop, enable
                 ▼
 ┌──────────────────────────── tron1_control (controller host, 500 Hz) ──────┐
 │  pluginlib: pd_stand | rl_policy | lqr_wip | wbc_qp   (param `controller`) │
 └──────────────┬───────────────────────────────────▲────────────────────────┘
                │ /tron1/joint_command               │ /tron1/joint_states, /tron1/imu
                ▼                                    │
 ┌──────────────────────────── tron1_bridge ─────────┴───────────────────────┐
 │  safety filter, watchdog, e-stop       the only user of limxsdk            │
 └──────────────┬───────────────────────────────────▲────────────────────────┘
                │ limxsdk RobotCmd                   │ RobotState, ImuData (1 kHz)
                ▼                                    │
     backend sim: tron1_sim (MuJoCo, 1 kHz PD)  or  backend real: TRON1 at 10.192.1.2
```

ROS 2 Jazzy (Ubuntu 24.04, Python 3.12); Humble can be chosen instead (README, "ROS distribution"). C++ (ament_cmake) for bridge and control, Python
(ament_python) for simulator, planning and evaluation.

## Packages

| Package | Lang | Role |
|---|---|---|
| `tron1_msgs` | msg | `JointCommand` (per-joint q, dq, tau, kp, kd), `Push.srv` |
| `tron1_bridge` | C++ | limxsdk <-> ROS, safety. Component `tron1_bridge::Bridge` |
| `tron1_control` | C++ | controller host component + plugins; `WheelfootPolicy` and WIP model (ROS-free, unit-tested) |
| `tron1_sim` | Python | MuJoCo on the limxsdk simulator interface, push / mismatch / ground truth; MJCF generated from `tron1_description` |
| `tron1_planning` | Python | teleop: Joy -> cmd_vel, body_ref, enable, e-stop |
| `tron1_description` | xacro, launch | our URDF/xacro (torus tyres; meshes from upstream `robot_description`), robot_state_publisher + RViz |
| `tron1_model` | C++ | thunder model, generated from `tron1_description` and `config/tron1.yaml`; tested against Pinocchio |
| `tron1_gazebo` | | placeholder for a Gazebo simulator package, empty |
| `tron1_eval` | Python | scenarios, runner (records MCAP), metrics, report; MuJoCo model checks (`check_sim`, `check_wheels`) |
| `tron1_bringup` | launch | `sim`, `real`, `eval` launch files; one YAML per controller |
| `third_party/*` | | git submodules: `limxsdk_lowlevel`, `robot_description`, tron1-rl-deploy-python (reference only) |

## Interfaces

| Name | Type | From -> to |
|---|---|---|
| `/tron1/joint_states` | sensor_msgs/JointState (motor order, effort = measured torque) | bridge -> all |
| `/tron1/imu` | sensor_msgs/Imu | bridge -> control |
| `/tron1/joint_command` | tron1_msgs/JointCommand | control -> bridge |
| `/tron1/cmd_vel` | geometry_msgs/Twist (vx, vy, yaw rate) | planning / eval -> control |
| `/tron1/body_ref` | geometry_msgs/Pose (position.z = height; unused by current controllers) | planning -> control |
| `/tron1/estop` | std_msgs/Empty (any message latches the e-stop) | anyone -> bridge |
| `/tron1/robot_joy` | sensor_msgs/Joy (robot remote) | bridge -> anyone |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | bridge |
| `/tron1/sim/ground_truth` | nav_msgs/Odometry (pose in world, twist in body frame) | sim -> eval |
| `/tron1/control/enable` | std_srvs/SetBool | -> control |
| `/tron1/bridge/reset` | std_srvs/Trigger (clear e-stop) | -> bridge |
| `/tron1_sim/reset`, `/tron1_sim/push` | Trigger, tron1_msgs/Push | -> sim |

Sensor topics use `SensorDataQoS` (best effort). All stamps are the ROS clock of the bridge.

## Timing

- Robot / simulator: joint PD at 1 kHz on the drives (or in `tron1_sim`), state + IMU at 1 kHz.
- Controller host: fixed 500 Hz wall timer for every controller (the rate LimX uses);
  `rl_policy` evaluates the network every 10th tick (50 Hz, as in training).
- The real-time critical loop (joint PD) never goes through ROS: ROS only carries setpoints and gains. If DDS latency between host and bridge matters, `composed:=true` puts both nodes in one process with intra-process communication; nothing else changes.

## Controller plugin interface

`tron1_control/controller_base.hpp`:
```cpp
void configure(rclcpp::Node &node, const std::string &prefix, double dt);  // read params under "params."
void start(const RobotState &state);                                     // on enable
JointCommand update(const RobotState &state, const Reference &ref);      // every tick
```
Controllers never touch topics, so all of them see the same inputs, rate and command interface.
A new controller = a class + a line in `plugins.xml` + `config/controllers/<name>.yaml`.

## Safety (bridge)

- **Watchdog**: no `/tron1/joint_command` for `watchdog_timeout_ms` (50 ms sim, 20 ms real) -> damping command (Kp 0, Kd `damping_kd`) at 500 Hz. Also the start-up state. Forwarding resumes when commands resume. Disabling the controller therefore means damping.
- **E-stop** (latched until `/tron1/bridge/reset`): `/tron1/estop`, robot remote L1+X, a measured joint position beyond its limit by `limit_margin`, EtherCAT/IMU error diagnostics.
- **Filter** on every command: gains clamped to `kp_max`/`kd_max`, position targets to the joint limits, then the target is shrunk so the torque the drive will compute from the current state, `kp(q-q_m) + kd(dq-dq_m) + tau`, stays within `tau_max` (the LimX deploy code does the same).
- **Real backend**: commands are forwarded only after the robot reports calibration OK; `bridge_real.yaml` lowers the torque caps for the first gantry tests.

## lqr_wip model

Planar wheeled inverted pendulum with the legs fixed at `leg_pose`; parameters from the URDF with Pinocchio (`wip_params.cpp`): body (all links but the wheels) mass M, CoM distance l from the axle, pitch inertia I_b about its CoM, wheel mass m_w and inertia I_w, radius r, half track d, yaw inertia I_z. With x the axle position, theta the lean of the body CoM (positive forward, = IMU pitch + offset) and tau the total wheel torque, Lagrange's equations linearized about upright give

```
(M + 2 m_w + 2 I_w / r^2) x'' + M l theta''            = tau / r
 M l x''                    + (I_b + M l^2) theta''  - M g l theta = -tau
```

State `[∫(v - v_ref), theta, theta_dot, v - v_ref]` (the integral removes the steady velocity error from CoM errors), forward-Euler discretization at the control period, discrete LQR. Yaw is decoupled: `I_z psi'' = d (tau_R - tau_L) / r`, a 1-state LQR on the yaw-rate error. Measurements:
pitch from the IMU quaternion, theta_dot = gyro y, `v = r (mean wheel joint velocity + theta_dot)`, yaw rate from the wheels `r (dq_R - dq_L) / 2d` (feeding back the gyro across the legs, which act as a torsional spring between wheel track and body, gave a ~0.5 Hz limit cycle in MuJoCo).
Legs: PD (150 / 4) plus a static feed-forward `-Jᵀ f` that carries half the weight per leg.

Validated before porting with a Python twin in MuJoCo: with the RL leg gains (42 / 2.5) the legs sag and the rigid-leg model fails; with 150 / 4 plus feed-forward it balances, tracks a 0.5 m/s step and a 0.5 rad/s yaw-rate command. The C++ code reproduces the twin's parameters and gains exactly.

## Evaluation

`eval.launch.py` starts sim + bridge + one controller + `scenario_runner`, which for every scenario in `tron1_eval/config/scenarios.yaml`: disables control, sets the model mismatch and resets the sim, clears the e-stop, enables control, waits `settle_time`, records an MCAP bag while playing the reference profile (50 Hz) and the pushes, and stops early after a fall. `report` reads all bags and writes `report.md`, `metrics.csv` and one plot per scenario.

Metrics: forward-velocity and yaw-rate RMSE (ground truth vs reference), pitch std and max deviation, recovery time after a push (velocity error < 0.1 m/s and pitch rate < 0.2 rad/s held 0.5 s), peak and RMS joint torque, energy proxy ∫Σ|τ·q̇|dt, falls, success rate. Evaluation runs in simulation only (it needs the ground truth and the push / mismatch hooks).

## Adding Gazebo later

Attach Gazebo at the simulator end, not inside the ROS stack: any simulator that speaks the limxsdk simulator interface (`subscribeRobotCmdForSim`, `publishRobotStateForSim`, `publishImuDataForSim` on 127.0.0.1) is invisible to the bridge, the controllers and teleop. LimX's own URDF already references such a Gazebo plugin (`libpointfoot_hw_sim.so`, in tron1-rl-deploy-ros). Two options:

1. A Gazebo plugin (or a small node next to Gazebo) that does what `tron1_sim/mujoco_sim.py` does: read joint state / IMU from Gazebo, publish them with the `*ForSim` calls, apply the PD law to the received `RobotCmd`. This is the simple one and keeps one code path.
2. For evaluation, give it the same ROS hooks as `tron1_sim` (`~/reset`, `~/push`, mismatch parameters, `/tron1/sim/ground_truth`); then `eval.launch.py` only needs a `simulator` argument.

The only thing that changes between simulators is which process is started in `sim.launch.py`.
