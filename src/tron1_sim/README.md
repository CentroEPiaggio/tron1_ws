# tron1_sim

MuJoCo simulation of the TRON1 behind the limxsdk simulator interface: `tron1_bridge` talks to it as it would to the real robot. It also gives the ground truth, pushes, reset and model mismatch; how to launch it and the service calls are in the [workspace README](../../README.md#4-simulation).

## The MuJoCo model

`models/tron1.xml` is made from our description (`tron1_description/urdf/tron1.urdf`), so MuJoCo, Pinocchio and the thunder model (`tron1_model`) see the same robot. It is generated; don't edit it.

```bash
./generate_models.bash                     # workspace root, host: after changing the xacro or config/mjcf.yaml
ros2 run tron1_sim make_mjcf               # only this step, in a container from the workspace root
colcon test --packages-select tron1_sim    # fails if models/tron1.xml is stale
```

- `make_mjcf` (`tron1_sim/mjcf.py`) converts the URDF with MuJoCo's `MjSpec`. It adds what the URDF does not carry, from `config/mjcf.yaml`:
  - the free joint of the base;
  - the floor, light and camera;
  - the IMU site and sensors (`quat`, `gyro`, `acc`, at the `base_Link` origin), and the joint position sensors;
  - one motor per joint;
  - joint armature, damping and wheel friction loss;
  - the contact settings.
- The values are those of LimX's MJCF (`robot_description`, `pointfoot/WF_TRON1A/xml/robot.xml`), except the contact margin (below).
- Joint ranges and torque limits (±80 N m legs, ±40 N m wheels) come from the URDF.
- **Tyres:** the collision of each tyre is the 25 coaxial disks of the URDF, which approximate the torus of the model ([tron1_description](../tron1_description/README.md#tyre-collision)). LimX's MJCF has one thin cylinder of radius 0.127 m instead. The tyre shape matters for `rl_policy`, which was trained on LimX's cylinder: on our model it tracks worse after a lateral push and when turning in place (push_lateral vel_rmse 0.030 → 0.058 m/s); with LimX's cylinder put into our model it gives back its old results (eval of 2026-12-21, `design/single_workspace_plan.md`, S3.5). `lqr_wip` is not affected.
- **Meshes:** the file names them without a folder; they are in the `robot_description` package. Load the model with `tron1_sim.mjcf.load_model(path)`, which sets the folder. A plain `MjModel.from_xml_path` does not find them.
- **Viewer:** the visual meshes are in group 1. The collision shapes are in group 3, hidden by default; press 3 in the viewer to show them.
- **Which model runs (2026-12-21):** `sim_node` loads `models/tron1.xml` by default. LimX's model can still be run, with the parameter `model_path` or the launch argument of the same name: `ros2 launch tron1_bringup sim.launch.py model_path:=$(ros2 pkg prefix robot_description)/share/robot_description/pointfoot/WF_TRON1A/xml/robot.xml` (the same for `eval.launch.py`).

The physics of this model is checked by `check_sim` and `check_wheels` of [tron1_eval](../tron1_eval/README.md#model-checks).

### Contact margin

**What it is.** MuJoCo starts a contact between two shapes as soon as they are closer than the *margin*, not only when they touch. It then pushes them apart until their distance equals the margin, apart from a small soft penetration under load. So a margin works like an invisible layer around the shapes: the robot rests on that layer, not on the floor.

**How it adds up.** The margin of a contact is the sum of the margins of the two shapes. Measured with our model standing (MuJoCo 3.17, 2026-12-20):

| Floor margin | Tyre margin | Margin of the contact | Gap between tyre and floor | Model's contact point (lowest point of the torus) |
|---|---|---|---|---|
| 0 | 0 | 0 | −0.07 mm | −0.19 mm |
| 1 mm | 0 | 1 mm | +0.93 mm | +0.81 mm |
| 0 | 1 mm | 1 mm | +0.93 mm | +0.81 mm |
| **1 mm** | **1 mm** | **2 mm** | **+1.93 mm** | **+1.81 mm** |
| 2 mm | 0 | 2 mm | +1.93 mm | +1.81 mm |

Gap and contact point differ by about 0.1 mm because the 25 disks approximate the torus from inside, with the robot slightly tilted.

**Why it matters.** LimX's MJCF gives 1 mm to every shape, the floor included: that is the bold row. The wheels then float 1.9 mm above the floor, as if the tyres were 1.9 mm larger than in the controller's model. `check_wheels` sees it:
- the contact point the controller expects is 1.86 mm above the ground, against a limit of ±0.5 mm;
- the wheel slips at up to 0.023 m/s, against a limit of 0.02 m/s.

With margin 0 the contact point is 0.14 mm below the ground: that is the soft penetration under the robot's weight. Both checks pass.

**Choice (Giorgio, 2026-12-20):** margin 0 (`config/mjcf.yaml`). LimX's own model keeps its 1 mm. With it the wheels of the evaluations made on that model (before 2026-12-21) also stand about 2 mm higher than their 0.127 m radius. LimX does not document why it uses a margin.
