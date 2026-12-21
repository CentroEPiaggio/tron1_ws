# Training the RL policy in MuJoCo instead of Isaac Lab

> **Status: not implemented, not tested.** The supported training path is Isaac Lab
> (`docker/isaaclab/`, README section 8): LimX's validated pipeline, with MuJoCo kept as an
> independent sim-to-sim check. This page is a starting point for whoever wants to train in
> MuJoCo instead: what the policy must look like to run in this workspace, which tools exist, and
> what has to be ported. Tool facts were checked on 2026-11-28; re-check them before starting.

## Why one might

- One physics engine end to end: the same MJCF (`tron1_sim/models/tron1.xml`, loaded with `tron1_sim.mjcf.load_model`), contact model and PD law as `tron1_sim` and the evaluation. No USD conversion.
- Lighter than Isaac Sim: MuJoCo Warp needs an NVIDIA GPU but not an RTX one or Omniverse.

What is lost: MuJoCo would no longer be an *independent* check. A policy that exploits MuJoCo's contact model would pass our evaluation; keep a second engine (Isaac Lab play, or Gazebo) for the sim-to-sim step before the real robot.

## The contract: what the workspace expects

`rl_policy` (`src/tron1_control/src/wheelfoot_policy.cpp`) runs any policy that follows the LimX wheel-foot conventions. Keep them and **nothing in the workspace changes**. All details, with the quirks of the reference code, are in [sdk_notes.md](sdk_notes.md#wheel-foot-rl-policy-reference-wheelfootcontrollerpy-isaaclab).

| Item | Value |
|---|---|
| Files | a folder with `params.yaml` (LimX format, copy the official one), `encoder.onnx`, `policy.onnx` |
| Rates | policy at 50 Hz; deployment runs a 500 Hz loop with `decimation: 10` |
| Joint order (network side) | `abad_L, abad_R, hip_L, hip_R, knee_L, knee_R, wheel_L, wheel_R` (`rl_type: isaaclab`) |
| Observation (28) | gyro x 0.25 (3), projected gravity (3), leg joint pos - default (6, no wheels), joint vel x 0.05 (8), last action (8) |
| History | last 10 observations, oldest first, unclipped (280) |
| Encoder | `[280] -> [3]`: an **estimate of the base linear velocity** (body frame) |
| Policy input | `[encoder_out (3), obs (28, clipped +-100), commands (3)]` = 34 |
| Commands | `(vx, vy, yaw_rate) * (1.5, 1.0, 0.5)` |
| Actions (8) | legs: `q_des = 0.25 a + default`, Kp 42, Kd 2.5; wheels: `dq_des = 0.8 a`, Kp 0, Kd 0.8 |
| Torque limits | 80 Nm legs, 40 Nm wheels (the deploy code also clips actions against them every tick) |

The encoder in LimX's RSL-RL fork (`tron1-rl-isaaclab/rsl_rl`) is trained with its own optimizer and an MSE loss between its output and the true base linear velocity (`critic_obs[:, 0:3]` in
`rsl_rl/algorithm/ppo.py`); the actor gets the encoder output, the critic gets privileged observations (true base velocity, unscaled joint states, ...). Note the wheel action: the deploy code sends `0.8 a` as velocity target, while the Isaac Lab action term has scale 1.0. A new policy should be trained with the same mapping the deploy code applies (or change both).

Validation is the same as for an Isaac policy: `tron1_control/test/gen_reference.py` style checks are not needed (the deploy code is unchanged), but run it in `tron1_sim` with `rl_policy` and then the evaluation (`src/tron1_eval/run_eval.bash`).

## Tools (as of 2026-11-28)

**MuJoCo Warp** (`google-deepmind/mujoco_warp`, `pip install mujoco-warp`): GPU MuJoCo on NVIDIA Warp. Supports the same features as MuJoCo except a short list (see its README), including all collision pairs, so cylinder wheels on height fields (rough terrain) work.

**MuJoCo Playground** (`google-deepmind/mujoco_playground`, `pip install playground`, Python 3.12-3.14): the MuJoCo team's PyTorch RL framework on MuJoCo Warp and `reaf-sim`, with an RSL-RL integration (`mujoco_playground/rl/rsl_rl/`) and `train` / `play` CLIs. On `main` there is **no velocity-tracking locomotion task** yet; the G1 whole-body tracking task (`mujoco_playground/tasks/whole_body/tracking/`: `task.py`, `mdp.py`, `reset.py`) shows how a task is structured there.

**MJX-JAX + Brax** (the older Playground suite, now in the `rss2025/` folder of the same repo, no longer released on PyPI): has joystick locomotion environments (`go1`, `g1`, `t1`, `berkeley_humanoid`, `spot`, ...) and sim-to-sim ONNX export scripts (`rss2025/mujoco_playground/experimental/sim2sim/`), so it is the closer template for a velocity-tracking task. But training uses Brax PPO (not RSL-RL), and MJX-JAX does not support collisions between a cylinder and a height field (or sphere, box, mesh): the TRON1 wheels would work on flat ground only.

Suggested route: MuJoCo Warp + Playground with RSL-RL, using the `rss2025` Go1 joystick env as a reference for rewards and commands and the whole-body tracking task as a reference for the new API.

## What has to be ported from tron1-rl-isaaclab

Read these files (`exts/bipedal_locomotion/bipedal_locomotion/` unless noted):

- `tasks/locomotion/cfg/WF/limx_base_env_cfg.py`: observation groups (policy, history, critic, commands) with noise, actions, command ranges, rewards and weights, randomization events (mass, friction, pushes, ...), terminations, curriculum; `sim.dt = 0.005`, `decimation = 4`.
- `tasks/locomotion/robots/limx_wheelfoot_env_cfg.py`: wheel-foot specific overrides.
- `assets/config/wheelfoot_cfg.py`: actuator model (implicit PD, gains, effort and velocity limits).
- `tasks/locomotion/mdp/`: custom observation and reward terms (e.g. `joint_pos_rel_exclude_wheel`).
- `tasks/locomotion/agents/limx_rsl_rl_ppo_cfg.py`: network sizes, PPO and encoder settings.
- `rsl_rl/` (repo root): LimX's fork with the encoder (`modules/mlp_encoder.py`, `algorithm/ppo.py`,
  `storage/`, `runner/`); `scripts/rsl_rl/play.py` + `utils/wrappers/rsl_rl/` for the ONNX export.

Main pieces of work:

1. **Environment**: load the MJCF, apply the PD law in the environment like `tron1_sim` does (the MJCF actuators are torque `motor`s with `ctrlrange` +-80 / +-40). Decide the physics step: 0.005 s with decimation 4 matches the Isaac Lab training; 0.001 s with decimation 20 matches the 1 kHz drives and `tron1_sim` exactly but costs 5x more.
2. **MDP**: observations (incl. noise and the history), commands, rewards, randomization, terminations, curriculum, from the files above. Expect reward re-tuning: the engines differ.
3. **Learning**: Playground's RSL-RL integration targets upstream RSL-RL, which has no LimX encoder. Either run LimX's fork behind Playground's vec-env wrapper, or add the velocity estimator (separate MSE loss on the true base velocity) to the training loop.
4. **Export**: `encoder.onnx` and `policy.onnx` with 1-D float inputs as above (LimX's `export_mlp_as_onnx` shows how), plus a `params.yaml`.

## Environment

Playground needs Python >= 3.12. The ROS Jazzy image has 3.12, but Playground brings JAX and CUDA: use a separate image or venv, as for Isaac Lab. A `docker/mujoco_training/` image (CUDA base + `uv`, following Playground's install instructions for CUDA 12 or 13) would mirror `docker/isaaclab/`; it has not been written.
