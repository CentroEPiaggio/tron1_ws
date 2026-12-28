WF_TRON1A policy without yaw drift at zero command. Trained from scratch with
`Isaac-Tron1-WF-NoDrift-v0` (`docker/isaaclab/tron1_training/`): 4096 envs, checkpoint 9500 of
10000, seed 42, exported with `export.py`. `params.yaml` is the official LimX file, unchanged.

Sim-to-sim in plain MuJoCo, same script for both policies (one training seed; the checkpoint was
chosen among 5000-10000 with these same tests):

| | official | this policy |
|---|---|---|
| yaw rate at rest, mean of 20 starts [rad/s] | +0.0455 | +0.0009 |
| pitch oscillation at rest, peak to peak [deg] | 0.4 | 1.0 |
| yaw rate for yaw command +1 / -1 [rad/s] | +0.573 / -0.258 | +0.593 / -0.592 |
| step to forward command +1 / -1 | falls / falls | ok / ok |
| 0.2 s push held, +x / -x [N] | 80 / 120 | 80 / 120 |
| 0.2 s push held, +y / -y [N] | 40 / 120 | 80 / 80 |

**Not tested yet** with the ROS controller, in Gazebo or on the real robot.
To use it, set `policy_dir` in a copy of `rl_policy.yaml` to
`package://tron1_control/policies/wf_tron1a_no_drift`.
