# Using Thunder Dynamics for the robot model (instead of Pinocchio)

> **Status (2026-12-18): the model is in, no controller uses it yet.** `tron1_model` (generated, tested against Pinocchio) and our `tron1_description` were ported from the Gazebo workspace; see their READMEs. The rest of this note is the plan of 2026-11-28.
>
> Notes from 2026-11-28. Thunder facts were checked on the
> CentroEPiaggio/thunder_dynamics repository that day (`main` @ `ed2c5ad`, `feature/gs/floating`
> @ `fe977fd`); re-check them before starting.

Goal: generate the TRON1 model with [Thunder Dynamics](https://github.com/CentroEPiaggio/thunder_dynamics)
so that the code running on the robot needs no Pinocchio or CasADi, and use the Thunder plugins
under development (linearized system, precise wheel contacts) in the controllers.

**Verdict: feasible, no blocker.** The points below are what has to be done right.

## What Thunder offers today

- **Generated library**: CasADi-generated C code (`<robot>_gen.cpp/.h`) plus a C++ wrapper (`thunder_<robot>.cpp/.h`). Its CMake template links only **Eigen** and **yaml-cpp** (C++14), both already available in ROS 2 Jazzy. Portable C code: compiles the same on x86_64 and aarch64.
- **Branched robots** (two legs from one base): tree kinematics on `main`, with a test (`tests/cpp/test_tree_kinematics.cpp`).
- **Floating base**: only on `feature/gs/floating`, with a biped-tree fixture and floating-base tests compared against Pinocchio (`tests/python/test_floating_base.py`). TRON1 depends on that branch until it is merged.
- URDF loader on `main` (`urdf_loader`); the TRON1 URDF is `src/third_party/tron1-robot-description/pointfoot/WF_TRON1A/urdf/robot.urdf`.

## Points to get right

1. **Generator out of the build, generated code in the repo.** Thunder itself needs CasADi; the robot should build only the generated code.
   - New package `tron1_model` (ament_cmake) holding the generated files, **committed**, with its own `CMakeLists.txt` (not Thunder's template, see point 4).
   - A script that re-runs `thunder gen` when the URDF or the Thunder plugins change.
   - Others can then build and run the workspace without Thunder; only whoever changes the model needs it.
   - CasADi (and Thunder) go into the dev image only; check how Thunder expects CasADi to be installed before changing the Dockerfile.

2. **Thunder submodule outside `src/`**, e.g. `tools/thunder/`. The floating branch contains a ROS package (`src/thunder_ros_test/`) that colcon would otherwise try to build.

3. **No local-path submodule URL.** A local path cannot be cloned by other users of the shared workspace, and it is not visible inside the container (only the project folder is mounted).
   - Push the plugin branch to a reachable remote (a branch on CentroEPiaggio or a private fork) and point the submodule there, pinned to a commit. If private, only people with access can regenerate; nobody is blocked from building because the generated code is committed.
   - Do **not** mark it `shallow = true` like the LimX submodules: it is developed in place.
   - Workflow: the submodule checks out a detached commit, so switch to the branch before working in it; commit and push inside the submodule first, then commit the new pointer in the workspace.

4. **yaml-cpp version.** Thunder's generated `CMakeLists.txt` template requires yaml-cpp >= 0.8 and otherwise downloads it from GitHub with `FetchContent` during the build. Ubuntu 24.04 (Jazzy) ships 0.8.0, so this is met; on Ubuntu 22.04 (Humble, 0.7, still selectable, see the README) every build fetches it from the network and an offline build fails. Building the generated sources with `tron1_model`'s own CMake is still recommended.

5. **Cross-check against Pinocchio.** Keep Pinocchio in the dev image for tests only and compare the generated model on random configurations (mass matrix, CoM, Jacobians, gravity terms). Note that the MuJoCo MJCF and the URDF differ slightly (base mass 9.595 kg in the MJCF vs 9.585 kg + 0.010 kg IMU link in the URDF).

## How it fits the workspace

- **`lqr_wip`**: the linearization plugin replaces the hand-derived pendulum equations (`tron1_control/src/wip_model.cpp`) and the Pinocchio parameter extraction (`wip_params.cpp`). The controller plugin interface, topics and bridge do not change.
- **Wheel contacts**: precise contacts would replace two simplifications in `lqr_wip`: the leg gravity feed-forward assumes the contact point is straight below the axle, and the velocity estimate `v = r (mean wheel velocity + pitch rate)` assumes rolling without slip.
- **`wbc_qp`** (placeholder): build on the Thunder model instead of Pinocchio.
- **Joint order**: Thunder orders joints by URDF traversal; the whole workspace uses the limxsdk motor order (`abad_L, hip_L, knee_L, wheel_L, abad_R, hip_R, knee_R, wheel_R`). Map by joint name once, in `tron1_model`.
- **Floating-base state**: the real robot measures orientation (IMU) and joint states but not the base position (no odometry). Controllers should only use model quantities that depend on those.
- **Real time**: if the wrapper returns dynamically sized Eigen matrices, each call may allocate. Acceptable at 500 Hz for now; check it before running on the onboard computer.

## Suggested steps

1. Push the plugin branch to a reachable remote.
2. Add it as a submodule in `tools/thunder/` (not shallow, pinned).
3. Add CasADi + Thunder to the dev image.
4. Write the Thunder config for WF_TRON1A (URDF loader, floating base, tree, the new plugins) and the generation script; create `tron1_model` with the generated files and its own CMake.
5. Add the Pinocchio cross-check test.
6. Port `lqr_wip` (then `wbc_qp`) to `tron1_model`; re-run the evaluation and compare with the current Pinocchio-based numbers in `eval_results/`.
