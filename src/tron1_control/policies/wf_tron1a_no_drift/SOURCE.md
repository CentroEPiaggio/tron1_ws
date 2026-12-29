WF_TRON1A policy without yaw drift at zero command and with little pitch oscillation at rest.
Trained in two steps with `docker/isaaclab/tron1_training/` (4096 envs, seed 42):
1. `Isaac-Tron1-WF-NoDrift-v0` from scratch, checkpoint 9500 of 10000;
2. `Isaac-Tron1-WF-Still-v0` from that checkpoint, checkpoint 1500 of 3000.

Exported with `export.py`. `params.yaml` is the official LimX file, unchanged.

Sim-to-sim in plain MuJoCo, same script for all policies (one training seed; the checkpoint was
chosen among 12 with these same tests):

| | official | step 1 | this policy |
|---|---|---|---|
| yaw rate at rest, mean of 20 starts [rad/s] | +0.0455 | +0.0009 | +0.0003 |
| forward velocity at rest, mean of 20 starts [m/s] | -0.005 | +0.002 | +0.012 |
| pitch oscillation at rest, peak to peak [deg] | 0.4 | 1.0 | 0.07 |
| same, with 0.1 / 0.3 Nm joint friction [deg] | 2.1 / 4.3 | 3.2 / 5.9 | 1.7 / 3.3 |
| yaw rate for yaw command +1 / -1 [rad/s] | +0.573 / -0.258 | +0.593 / -0.592 | +0.613 / -0.616 |
| step to forward command +1 / -1 | falls / falls | ok / ok | ok / ok |
| 0.2 s push held, +x / -x [N] | 80 / 120 | 80 / 120 | 160 / 120 |
| 0.2 s push held, +y / -y [N] | 40 / 120 | 80 / 80 | 80 / 80 |

Known limits: it creeps forward at about 1 cm/s at zero command, and still oscillates with joint friction.

**Not tested yet** with the ROS controller, in Gazebo or on the real robot.
To use it, set `policy_dir` in a copy of `rl_policy.yaml` to
`package://tron1_control/policies/wf_tron1a_no_drift`.
