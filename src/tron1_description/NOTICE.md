# Origin of this package

Adapted from [limxdynamics/robot-description](https://github.com/limxdynamics/robot-description),
commit `83dc603` (2026-10-16), model `pointfoot/WF_TRON1A`. Licensed under Apache-2.0 (see `LICENSE`).

Copied unchanged: `urdf/materials.xacro`. The meshes are not copied: the xacro takes them from the upstream package `robot_description` (submodule `src/third_party/tron1-robot-description`, `pointfoot/WF_TRON1A/meshes`). They are byte-identical to the `83dc603` meshes copied in `tron1_ws_gazebo` (checked 2026-12-18, submodule at `8e44031`).

Changes (all marked or listed here):
- `urdf/leg.xacro`:
  - mesh paths point to the meshes of the `robot_description` package;
  - joint names `<x>_<L|R>_Joint`, as in the LimX SDK and in their URDF/MuJoCo (their xacro used `_joint`);
  - ROS 1 transmissions removed.
- `urdf/const.xacro`: `abad_mass` 1.469 kg, as in their URDF and MuJoCo (their xacro had 1.496); total-mass comment corrected.
- `urdf/tron1.urdf.xacro` (from their `robot.xacro`):
  - robot name `tron1`;
  - no `use_support`/`use_gazebo` args, Gazebo tags or ros2_control tags (they live in tron1_gazebo);
  - no camera;
  - no 1 mm collision box on `imu_Link`.
