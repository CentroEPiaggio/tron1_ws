WF_TRON1A policy that balances on the left wheel only, with the right wheel up, at zero command.

**Simulation only: do not run it on the real robot, or with the ROS `rl_policy` controller as it is.**
- `WheelfootPolicy` forces the hip default angles to zero, but this policy needs the ones in
  `params.yaml`. In MuJoCo, with the hip defaults at zero, it falls in less than a second.
- The controller starts by moving the joints to the default angles. This policy must start already
  balanced on one wheel (pose below): there is no transition from two wheels yet.

Trained with `docker/isaaclab/tron1_training/`, task `Isaac-Tron1-WF-OneWheel-v0` (4096 envs, seed 42),
from scratch, checkpoint 5000 of 5000. Exported with `export.py`. `params.yaml` is the LimX file with
other default joint angles (`HOLD` in `one_wheel_cfg.py`) and stiffness 40, as in training.

Start pose (`POSE` in `one_wheel_cfg.py`): base at 0.80 m, leaning 8 deg to the left, right wheel 15 cm up.

| joint [rad] | abad | hip | knee |
|---|---|---|---|
| left | -0.198 | 0.2546 | 0.5891 |
| right | -0.100 | -0.5223 | -1.0446 |

To balance on the right wheel, mirror the state and the commands (left/right joints swapped; abad, hip
and knee with the opposite sign).

Sim-to-sim in plain MuJoCo, with a round tyre and starting from the pose above with small errors
(one training seed; the checkpoint was chosen among 7 with these same tests):

| | result |
|---|---|
| 20 s without falling, with sensor noise | 20 of 20 |
| same on the right wheel (mirrored), without noise | 6 of 6 |
| 0.2 s sideways push held, 20 / 30 / 45 N | 6 / 3 / 0 of 6 |
| 0.2 s forward or backward push held, 30 / 45 / 60 N | 6 / 6 / 4 of 6 |

Known limits: it slowly drives in a circle (about 0.4 m radius, one turn in about 50 s), and it swings
the raised leg to balance: the wheel is about 50 cm up on average, not at the 15 cm asked for in the reward.
