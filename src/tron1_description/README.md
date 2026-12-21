# tron1_description

URDF/xacro of the LimX TRON1 wheel-foot robot (WF_TRON1A): kinematics, inertias, collisions; the launches for robot_state_publisher and RViz. Origin and changes are listed in `NOTICE.md`.

- Main file: `urdf/tron1.urdf.xacro`. Model constants are in `urdf/const.xacro`.
- **`urdf/tron1.urdf`** is its expansion, committed: the one URDF that everything reads (RViz, the controllers, Pinocchio in the checks, the MuJoCo model, the thunder model). Don't edit it; after changing the xacro run `./generate_models.bash` (workspace root, host; see ["Robot models"](../../README.md#robot-models)). A test fails while it is stale.
- Meshes: from the upstream package `robot_description` (submodule `src/third_party/tron1-robot-description`), not copied here. They are referenced as `package://robot_description/...`, so the URDF has no absolute path.
- Joints, in this order: `abad_L_Joint, hip_L_Joint, knee_L_Joint, wheel_L_Joint`, then the same for R. These are the LimX SDK names.
- Frames: `base_Link` (the floating base), `imu_Link`, `<abad|hip|knee|wheel>_<L|R>_Link`.
- Total mass 22.264 kg.
- **Tyres** (`urdf/const.xacro`, `tyre_*`): a torus measured on the wheel mesh. Outer radius 0.1298 m (LimX gives 0.127 m as the wheel radius; the mesh reaches 0.1298 m), crown radius 0.023 m (the radius of the tyre cross-section, from a circle fit on the mesh, approximate because of the tread), centred 7.7 mm outwards along the axle.
  - The collision is 25 coaxial disks, each 1.84 mm wide, covering the tyre cross-section (no torus shape in URDF/SDF). The outer corners of each disk lie on the torus. See [Tyre collision](#tyre-collision) below.
  - Tilting a wheel moves the contact sideways, by about crown radius × sin(tilt).
  - `tron1_model/config/tron1.yaml` must have the same values (contact_builder: `radius`, `crown_radius`, `offset`).

```bash
ros2 launch tron1_description description.launch.py   # robot_state_publisher on /tron1/joint_states + RViz (rviz:=false)
ros2 launch tron1_description display.launch.py       # RViz with joint sliders, no robot needed
colcon test --packages-select tron1_description        # tron1.urdf up to date; names, mass, physical inertias
```

`description.launch.py` is included by `tron1_bringup`'s `sim.launch.py` and `real.launch.py`.

Who uses this description (2026-12-21): everything. RViz, the controllers (`lqr_wip`, `wbc_qp`: `urdf_file: package://tron1_description/urdf/tron1.urdf`), the simulator (`sim_node`'s default model, `tron1_sim/models/tron1.xml`, made from it), the model checks and the thunder model. LimX's `robot.urdf` and `robot.xml` are no longer used by default; the dynamics of the two descriptions are the same (total mass 22.264 kg against 22.273, CoM within 0.2 mm), the tyres and the collisions differ.

## Tyre collision

URDF and SDF have no torus, so the tyre is built from simple shapes. Two ways were compared on 2026-11-23 in the Gazebo workspace (`tron1_ws_gazebo`; scripts were in its `log/exp_tyre/`, not tracked):
- a **ring of spheres** of radius 0.023 m whose centres lie on a circle of radius 0.1068 m (the former collision, 180 spheres);
- **coaxial disks** of equal width across the tyre, each with its outer corners on the torus (the current one, 25 disks; parameter `tyre_disks`).

**Geometry** (exact), against the torus, for any tilt of the wheel up to 20°:

| Collision | Wheel stands lower by | Contact point sideways | Contact point along the rolling direction |
|---|---|---|---|
| 180 spheres | up to 16 µm, rippling as the wheel rolls | exact | up to ±1.9 mm off, rippling as it rolls |
| 9 disks | up to 150 µm | jumps in 2.6 mm steps | exact |
| **25 disks** | **up to 19 µm** | **jumps in 0.9 mm steps** | **exact** |

Spheres follow the torus exactly when the wheel tilts, but the wheel is slightly polygonal when it rolls. Disks are exactly round when rolling, but tilting moves the contact across the tyre in steps. With 25 disks both errors are as small as with 180 spheres.

**Cost** (whole balancing simulation in Gazebo, controller included, real-time limit lifted):

| Collision | Speed vs real time |
|---|---|
| 360 spheres | 0.44× (cannot run in real time) |
| 180 spheres | 1.5× |
| 90 spheres | 3.8× |
| 25 disks | 7.2× |
| 5 or 9 disks | 8.5× |

With 180 spheres, the tyre took about 80 % of each physics step. The likely cause: the bounding box of each sphere overlaps those of about 27 neighbours on the same wheel, and the collision detector looks at every such pair before discarding it (2428 pairs per wheel; the number, and the cost, grow 4× when the spheres double). The disks of a wheel give 300 pairs.

**Wheel-contact check:** `check_wheels` checks that the tyre touches the ground where the controller's model says, and rolls without slip. In Gazebo (`tron1_ws_gazebo`): 0.02 mm into the ground, slip ≤ 1 cm/s. In MuJoCo (`ros2 run tron1_eval check_wheels`, [tron1_eval](../tron1_eval/README.md#check_wheels-the-tyre-against-the-controllers-model)): 0.14 mm into it, slip ≤ 1.9 cm/s.

**Behaviour:** the same. With 5, 9 and 25 disks and with 90 spheres, all the stability cases pass, with the same numbers within a few hundredths of a degree. The lateral margins with 9 and 25 disks match those with 180 spheres within the search step. After a push, the robot stopped closer to its start with disks: 0–2 mm, against 3–8 mm with 180 spheres and up to 14 mm with 90. This is probably the rolling ripple of the spheres acting as a small rolling resistance; not verified.
