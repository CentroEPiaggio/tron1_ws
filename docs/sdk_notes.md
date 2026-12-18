# limxsdk notes (TRON1, wheel-foot)

What the workspace relies on, read from the sources. Versions studied on 2026-11-28:

| Source | Commit | What was read |
|---|---|---|
| limxsdk-lowlevel | `077022c` | `include/limxsdk/{pointfoot,apibase,datatypes}.h`, `CMakeLists.txt`, `python3/examples/api/example_tron1.py`, wheel contents |
| tron1-mujoco-sim | `988123a` | `simulator.py`, README |
| tron1-rl-deploy-python | `f15f783` | `controllers/WheelfootController.py`, `controllers/model/WF_TRON1A/params.yaml`, `main.py` |
| tron1-rl-deploy-ros2 | `19e604c` | `robot_hw/src/*`, `robot_hw/config/joystick.yaml`, `WheelfootController.cpp` |
| tron1-rl-isaaclab | `a5645b1` | `tasks/locomotion/cfg/WF/limx_base_env_cfg.py`, `assets/config/wheelfoot_cfg.py` |
| tron1-robot-description | `8e44031` | `pointfoot/WF_TRON1A/{urdf,xml}` |

## Packages and platforms

- **C++**: prebuilt `lib/{amd64,aarch64,arm32}/liblimxsdk_lowlevel.so` + headers in `include/limxsdk/`. The repo's `CMakeLists.txt` builds as a ROS 2 ament package named `limxsdk_lowlevel` (`ament_export_libraries(limxsdk_lowlevel)`), so `find_package(limxsdk_lowlevel)` + `ament_target_dependencies(... limxsdk_lowlevel)` works (as in tron1-rl-deploy-ros2). It also builds examples unless `-DEXAMPLE=OFF`. Needs glibc >= 2.29 (Ubuntu 24.04 has 2.39).
- **Python**: wheel `limxsdk-4.1.2-cp38-abi3-manylinux_2_29_{x86_64,aarch64}.whl` (also on PyPI). It is abi3 and the extension does not link libpython, so it imports on Python 3.12 (Jazzy; checked 2026-12-18, and before on 3.10 with Humble). The older 3.4.2 wheel pinned by tron1-mujoco-sim's submodule was a CPython 3.8-only build.

## Initialisation

```cpp
limxsdk::PointFoot *robot = limxsdk::PointFoot::getInstance();   // singleton; TRON1 is "PointFoot"
robot->init("127.0.0.1");   // simulator on this machine; real robot: "10.192.1.2"
```
```python
robot = Robot(RobotType.PointFoot)          # limxsdk.robot.Robot / RobotType
robot.init("127.0.0.1")
```
- `init()` reads the **`ROBOT_TYPE`** environment variable (`WF_TRON1A` for the wheel-foot) and fails without it. The bridge sets it from its `robot_type` parameter if it is not already set.
- `getMotorNumber()` (8 for wheel-foot), `getMotorNames()`.
- Simulator side: `Robot(RobotType.PointFoot, True)` (`is_sim`), then
  `subscribeRobotCmdForSim(cb)`, `publishRobotStateForSim(state)`, `publishImuDataForSim(imu)`.

## Motor order (WheelFoot, from `pointfoot.h`)

`0 abad_L, 1 hip_L, 2 knee_L, 3 wheel_L, 4 abad_R, 5 hip_R, 6 knee_R, 7 wheel_R` for both `RobotState` and `RobotCmd`. The MJCF joints follow the same order after the free joint.

## Callbacks (run on SDK threads)

| Call | Message |
|---|---|
| `subscribeRobotState(cb)` | `RobotState { uint64 stamp [ns]; vector<float> tau, q, dq; vector<string> motor_names }` |
| `subscribeImuData(cb)` | `ImuData { uint64 stamp; float acc[3], gyro[3], quat[4] }`, **quat order (w, x, y, z)** |
| `subscribeSensorJoy(cb)` | `SensorJoy { stamp; vector<float> axes; vector<int32> buttons }` (robot remote) |
| `subscribeDiagnosticValue(cb)` | `DiagnosticValue { stamp; int32 level (OK=0, WARN=1, ERROR=2); string name; int32 code; string message }` |

Diagnostic names used by LimX: `imu`, `ethercat`, `calibration` (code 0 = OK, 1 = in progress, -1 = failed). The LimX deploy code starts the controller only after `calibration` code 0 and stops on `ethercat` / `imu` ERROR; the bridge does the same (forward only after calibration, e-stop on error).
The simulator publishes no diagnostics.

## Command

```cpp
limxsdk::RobotCmd cmd(n);   // sizes all vectors; parallel_solve_required defaults to true
cmd.stamp = ...;            // not initialised by the constructor
cmd.mode[i]  // 0 torque-position hybrid (used by LimX), 1 velocity, 2 position, 3 torque
cmd.q, cmd.dq, cmd.tau, cmd.Kp, cmd.Kd   // per joint, float
robot->publishRobotCmd(cmd);              // returns bool
```
Joint law (computed by the drives on the robot, by `simulator.py` in MuJoCo, every 1 ms):
`tau_out = Kp*(q - q_meas) + Kd*(dq - dq_meas) + tau`.

## Rates

- SDK docs: commands "typically at 1 kHz". The simulator steps at the MJCF timestep (1 ms) and publishes state + IMU every step, on wall-clock time (`limxsdk.robot.Rate`).
- LimX deploy loop: `loop_frequency: 500` Hz, `decimation: 10` -> policy at **50 Hz**.
- Isaac Lab training (WF): `sim.dt = 0.005` (200 Hz), `decimation = 4` -> 50 Hz.
- Damping-only example: Kp = 0, Kd = 1.0 Nm s/rad.

## Robot remote (LimX layout, `joystick.yaml`)

Axes: 0 left horizontal, 1 left vertical, 2 right horizontal, 3 right vertical.
Buttons: A 0, B 1, X 2, Y 3, L1 4, R2 5, L2 6, R1 7, ... LimX: **L1+Y start, L1+X stop**.
`cmd_vel = (axes[1], axes[0], axes[2]) * 0.5`.

## Wheel-foot RL policy (reference: `WheelfootController.py`, isaaclab)

- ONNX: `encoder.onnx` input `[280]` (10 x 28 history) -> `[3]`; `policy.onnx` input `[34]` = `[encoder_out(3), obs(28), scaled_commands(3)]` -> `[8]`. Both 1-D, float32.
- Observation (28): `gyro * 0.25`, projected gravity (3), leg joint positions minus defaults (6), joint velocities `* 0.05` (8), last actions (8). Isaac Lab order is breadth-first (abad_L, abad_R, hip_L, hip_R, knee_L, knee_R, wheel_L, wheel_R): the deploy code reorders inputs and outputs (`swap_positions`).
- Commands: `diag(1.5, 1.0, 0.5) * (vx, vy, yaw_rate)`.
- Legs: `q_des = 0.25 * a + default`, Kp 42, Kd 2.5. Wheels: `dq_des = 0.8 * a`, Kp 0, Kd 0.8. Actions are clipped every tick so the predicted torque stays within 80 Nm (legs) / 40 Nm (wheels).

Quirks of the reference, and what `tron1_control` does about them:

1. Actions are clipped **in place** every 500 Hz tick, and for the wheels `last_actions` stores the value before that tick's clip. -> Replicated exactly (it changes the next observation).
2. In WALK mode the hip offsets (`init_joint_angles[1]`, `[5]`) are forced to 0. -> Replicated.
3. The history buffer holds unclipped observations; the policy gets the clipped ones. -> Replicated.
4. Wheel velocity target = action x `wheel_joint_damping` (0.8), while the Isaac Lab action scale is 1.0. -> Replicated (it is what LimX validates in MuJoCo); check it when training our own policy.
5. `imu_orientation_offset` is passed as (roll, pitch, yaw) values to `from_euler('zyx', ...)`; the C++ ROS 2 reference uses (yaw, pitch, roll). -> We use ZYX (yaw, pitch, roll). Offsets are zero for the official robots, so the result is identical.
6. Stand mode: the wheel command is written to joint 0 (`set_joint_command(0, ...)`), the ramp starts from 0 rather than the measured pose and lasts `stand_duration / 3`. -> Not replicated: `rl_policy` ramps from the measured pose to the same stand pose (hips -0.9 / 0.9) and damps the wheels. In the LimX MuJoCo flow the policy is already running when the robot is reset, so our sim config uses `stand_duration: 0`.
7. tron1-rl-deploy-ros2 (C++) uses ros2_control joint order and different indices for isaaclab. -> We follow the Python reference, which talks to limxsdk in motor order like our bridge.

`src/tron1_control/test/` checks the C++ port against the Python reference tick by tick (observation and joint command over 35 ticks, 4 policy evaluations).

## Robot model facts used

- WF_TRON1A: 22.3 kg, wheel radius 0.127 m, both wheel axes +y, hip/knee axes mirrored L/R.
- URDF effort limits 80 Nm (legs), 40 Nm (wheels); MJCF `ctrlrange` the same; joint position limits in `tron1_bringup/config/bridge.yaml`.
- MJCF: `timestep 0.001`, free-floating base at z = 0.92 m, IMU site at the base origin with sensors `quat`, `gyro`, `acc`.
