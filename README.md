# TRON1 wheel-foot ROS 2 workspace

ROS 2 **Humble** workspace to control the LimX Dynamics TRON1 wheel-foot (WF_TRON1A) in MuJoCo and on the real robot with the same controllers, and to compare model-based controllers with RL policies under identical conditions.

- Design: [docs/architecture.md](docs/architecture.md)
- SDK facts and the LimX conventions we follow: [docs/sdk_notes.md](docs/sdk_notes.md)
- Training in MuJoCo instead of Isaac Lab (not implemented): [docs/mujoco_training.md](docs/mujoco_training.md)
- Robot model with Thunder Dynamics instead of Pinocchio (plan): [docs/thunder_integration.md](docs/thunder_integration.md)

```
src/
  tron1_msgs/         JointCommand.msg, Push.srv
  tron1_bridge/       the only limxsdk user: state -> ROS, commands -> robot, watchdog, e-stop (C++)
  tron1_control/      controller host + plugins pd_stand, rl_policy, lqr_wip, wbc_qp (C++)
  tron1_sim/          MuJoCo behind the limxsdk simulator interface, push/mismatch hooks (Python)
  tron1_planning/     teleop (Python)
  tron1_description/  robot_state_publisher + RViz
  tron1_eval/         scenarios, runner, metrics, report (Python)
  tron1_bringup/      launch files and configuration
  third_party/        submodules: limxsdk-lowlevel, tron1-robot-description, tron1-rl-deploy-python
docker/isaaclab/      separate Isaac Lab training image
```

## 1. Setup

Host: Linux with [Docker Engine](https://docs.docker.com/engine/install/) and the [post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/) (docker without sudo). Optional: VS Code with the Dev Containers extension; NVIDIA Container Toolkit for GPU.

```bash
git clone <this repo> tron1
cd tron1
git submodule update --init --depth 1   # not recursive: a nested copy of limxsdk-lowlevel breaks colcon
./build.bash          # builds the image tron1:humble (ROS 2 Humble + all dependencies)
```

Everything is installed in the image (`docker/Dockerfile`): ROS packages, Pinocchio and proxsuite (apt), MuJoCo 3.17, **limxsdk 4.1.2** (pip wheel, the same version as the C++ library in `src/third_party/limxsdk-lowlevel`), ONNX Runtime 1.23.2 (C++ from NuGet in `/opt/onnxruntime`, Python from pip). The workspace folder is mounted into the container at `/workspace/<folder name>`, so you edit on the host and build inside.

## 2. Containers

You work inside containers of the `tron1:humble` image. There are three kinds:

| Container | Start with | Lifetime | For |
|---|---|---|---|
| throw-away | `./run.bash [dev\|sim\|real\|eval]` | removed when the shell or launch exits | one-off shells, launching a service from the host |
| terminal, `tron1_dev` | `./run.bash -p` | keeps running after you exit the shell, until `./stop.bash` | everyday work from host terminals |
| VS Code, `tron1_code` | VS Code, "Reopen in Container" | stopped when the VS Code window closes | editing, IntelliSense, debugging |

```bash
./run.bash -p         # terminal 1: shell in tron1_dev (created or started if needed); -r recreates it
./attach.bash         # terminal 2: another shell in the running one (tron1_dev or tron1_code)
./attach.bash -t      #   or explicitly tron1_dev; -c for tron1_code (needed when both run)
./stop.bash           # stop tron1_dev; -d also removes it; -c: the VS Code one
```
`run.bash` and `attach.bash` also take a command after `--` and work without a terminal (pipes, scripts): `./attach.bash -- ros2 topic list | grep tron1`, `./run.bash sim -- ros2 launch tron1_bringup sim.launch.py viewer:=false`.

All of them mount the workspace at `/workspace/<folder name>` (edit on the host, build and run inside), use host networking and the same `ROS_DOMAIN_ID` (nodes in one container see those in another), and share the bash history (`docker/commandhistory/`). Image, compose files and helper scripts are in `docker/`; `.devcontainer/` only has `devcontainer.json` and its compose override. The recipe is written down in general form in [docs/docker_workflow.md](docs/docker_workflow.md).

- **After `./build.bash`** the running containers keep the old image: `./run.bash -r` recreates `tron1_dev` (`./run.bash -p` warns when the image or the compose configuration is newer than the container), in VS Code run "Dev Containers: Rebuild Container". Throw-away containers always use the current image. Anything installed by hand inside a container (outside the workspace folder) is lost when it is recreated: put it in the Dockerfile.
- **Build artifacts are valid inside the containers**, not on the host: `build/` and `install/` contain `/workspace/<folder name>` paths (do a clean `colcon build` once after moving the workspace or renaming its folder). Avoid spaces in the folder name.
- **Do not `colcon build` in two containers at the same time**: they share `build/`, `install/` and `log/`.
- **GPU**: Intel and AMD GPUs work in every container (`/dev/dri` is mounted). NVIDIA needs the NVIDIA Container Toolkit and `docker-compose.nvidia.yml`: `GPU=1 ./run.bash ...`; for `tron1_dev` it only counts when the container is created, `GPU=1 ./run.bash -r`. The VS Code container has no NVIDIA GPU by default, see below.
- **VS Code settings**: host user settings apply in the container; project settings are in `.vscode/settings.json`; container-only ones go in `customizations.vscode.settings` of `devcontainer.json`. `~/.vscode-server` is mounted so the server and extensions are not downloaded at every start (works offline).

Files in `docker/` and `.devcontainer/`:

| File | Content | Used by |
|---|---|---|
| `docker-compose.yml` | image, mounts, networking, real-time limits; services `dev`, `dev-permanent`, `sim`, `real`, `eval` | everything (plain compose names the dev container e.g. `tron1-dev-1`) |
| `.devcontainer/docker-compose.vscode.yml` | `dev` only: container name `tron1_code`, `~/.vscode-server` | VS Code (`dockerComposeFile` in `devcontainer.json`) |
| `docker-compose.nvidia.yml` | NVIDIA GPU for `dev`, `dev-permanent`, `sim`, `eval` | `GPU=1 ./run.bash`, or added by hand |
| `env.bash`, `utils.bash` | writes `docker/.env` (UID/GID, workspace); names and helpers shared by the scripts | `build.bash`, `run.bash`, `attach.bash`, `stop.bash`, `devcontainer.json` |

**NVIDIA GPU in the VS Code container**: add the NVIDIA file to the list in `.devcontainer/devcontainer.json`, then "Dev Containers: Rebuild Container":
```json
"dockerComposeFile": ["../docker/docker-compose.yml", "docker-compose.vscode.yml", "../docker/docker-compose.nvidia.yml"],
```
The devcontainer then does not start on machines without the NVIDIA toolkit (e.g. the robot's onboard computer). To choose per machine instead, copy the configuration to `.devcontainer/gpu/devcontainer.json` with a different `"name"` (e.g. "TRON1 ROS2 Humble Dev (GPU)") and the paths one level up (`../../docker/...`):
```json
"dockerComposeFile": ["../../docker/docker-compose.yml", "../docker-compose.vscode.yml", "../../docker/docker-compose.nvidia.yml"],
```
"Reopen in Container" then asks which configuration to use. Both create `tron1_code`, so switching between them needs "Rebuild Container".

## 3. Build (inside a container)

```bash
./first_compile.bash  # first time: submodules, colcon build, unit tests
colcon build          # afterwards (symlink-install and Release are the defaults, .colcon/defaults.yaml)
source install/setup.bash
```

Unit tests: `colcon test --packages-select tron1_bridge tron1_control tron1_eval && colcon test-result --verbose`.
`tron1_control/test/test_wheelfoot_policy` checks the C++ observation builder and policy against the LimX Python reference; regenerate its fixture with `python3 src/tron1_control/test/gen_reference.py`.

## 4. Simulation

```bash
ros2 launch tron1_bringup sim.launch.py controller:=rl_policy            # official LimX policy
ros2 launch tron1_bringup sim.launch.py controller:=lqr_wip teleop:=true rviz:=true
```
Or from the host: `CONTROLLER=lqr_wip ./run.bash sim`.

Controllers: `pd_stand`, `rl_policy`, `lqr_wip`, `wbc_qp` (placeholder, does not balance), one YAML each in `src/tron1_bringup/config/controllers/`. Arguments: `viewer`, `rviz`, `teleop` (USB gamepad via `joy`; mapping in `config/teleop.yaml`), `composed` (bridge + controller in one process).

Useful commands:
```bash
ros2 topic pub -r 20 /tron1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
ros2 service call /tron1/control/enable std_srvs/srv/SetBool "{data: false}"   # -> bridge damping
ros2 service call /tron1_sim/reset std_srvs/srv/Trigger                         # robot back to start
ros2 service call /tron1_sim/push tron1_msgs/srv/Push "{force: {x: 60.0}, duration: 0.2}"
ros2 topic pub --once /tron1/estop std_msgs/msg/Empty                           # latched e-stop
ros2 service call /tron1/bridge/reset std_srvs/srv/Trigger                      # clear it
```
The simulator runs on wall-clock time: if it cannot keep real time (slow machine, software rendering) wheel-foot balance degrades first; run with `viewer:=false` or a GPU.

## 5. Evaluation

```bash
src/tron1_eval/run_eval.bash rl_policy lqr_wip     # or from the host: CONTROLLERS="rl_policy lqr_wip" ./run.bash eval
```
Each controller runs every scenario of `src/tron1_eval/config/scenarios.yaml` (velocity step and ramp, yaw step, pushes, mass / CoM / friction / motor-strength mismatch) at the same rate and through the same interface. Bags (MCAP) and metadata go to `eval_results/<controller>/<scenario>/` in the workspace; the report (`report.md`, `metrics.csv`, plots) to `eval_results/report/`. Single scenario: `ros2 launch tron1_bringup eval.launch.py controller:=lqr_wip only:=push_longitudinal viewer:=true`.

## 6. Real robot

Connect the computer to the robot's network so that `10.192.1.2` (SDK default) is reachable; the containers use host networking. Bring-up order (milestone 6): robot on a gantry, `pd_stand` first.

```bash
ros2 launch tron1_bringup real.launch.py controller:=pd_stand robot_ip:=10.192.1.2
```
- The bridge forwards commands only after the robot reports calibration OK, and sends damping until then and whenever commands stop (watchdog 20 ms).
- Control starts **disabled**: gamepad L1+Y (see `config/teleop.yaml`) or `ros2 service call /tron1/control/enable std_srvs/srv/SetBool "{data: true}"`.
- E-stop: robot remote **L1+X** (always active, in the bridge), gamepad L1+X, or `/tron1/estop`. Test both before anything else, then the watchdog (kill the controller: the robot must go limp).
- `config/bridge_real.yaml` caps torques at 30 Nm (legs) / 15 Nm (wheels); raise step by step.
- `rl_policy` on the robot: set `stand_duration: 1.0` (LimX default) in `config/controllers/rl_policy.yaml`.

## 7. aarch64 (robot onboard computer)

All dependencies exist for arm64 (ROS apt packages, limxsdk aarch64 wheel and C++ library, ONNX Runtime NuGet build, MuJoCo wheels). Build the image for arm64 on the host with buildx (QEMU emulation, slow) or natively on the board:
```bash
docker buildx build --platform linux/arm64 -t tron1:humble-arm64 \
  --build-arg MYUID=$(id -u) --build-arg MYGID=$(id -g) --build-arg USER=$USER \
  -f docker/Dockerfile docker
```
On the board, `./build.bash` works unchanged (the architecture is detected). Check first which OS and Docker version the onboard computer runs.

## 8. Training our own policy (Isaac Lab)

Isaac Lab is the supported training path: it is LimX's validated pipeline, and MuJoCo then stays an independent sim-to-sim check. Training in MuJoCo (MuJoCo Warp / Playground) is possible but less explored and **not tested here**: [docs/mujoco_training.md](docs/mujoco_training.md) lists what the policy must look like to run in this workspace and what has to be ported.

Separate image, needs an RTX-class NVIDIA GPU (not the dev laptop):
```bash
docker compose -f docker/isaaclab/docker-compose.yml build
docker compose -f docker/isaaclab/docker-compose.yml run --rm train
# inside:
${ISAACLAB_PATH}/isaaclab.sh -p scripts/rsl_rl/train.py --task Isaac-Limx-WF-Blind-Flat-v0 --num_envs 4096 --headless
${ISAACLAB_PATH}/isaaclab.sh -p scripts/rsl_rl/play.py --task Isaac-Limx-WF-Blind-Flat-Play-v0   # exports ONNX
```
`play.py` writes `policy.onnx` and `encoder.onnx` to an `exported/` folder next to the checkpoint (under `docker/isaaclab/logs/`). To deploy: make a folder like `src/tron1_control/policies/wf_tron1a_isaaclab/` with the two ONNX files and a `params.yaml` in the LimX format (copy the official one and adjust if the training config changed), then point `policy_dir` in `config/controllers/rl_policy.yaml` (or a copy of it) to it. Validate sim-to-sim in MuJoCo with the evaluation before the real robot.

## Licenses

Upstream LimX code and models (submodules, the vendored official policy in `src/tron1_control/policies/`) are Apache-2.0. `tron1_sim` is based on tron1-mujoco-sim's `simulator.py`.
