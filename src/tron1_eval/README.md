# tron1_eval

Evaluation of the controllers and checks of the simulation model.

- **Scenarios** (velocity steps, pushes, model mismatch), MCAP bags, metrics and report: how to run them is in the [workspace README](../../README.md#5-evaluation); the scenarios are in `config/scenarios.yaml`.
- **Model checks:** below.

## Model checks

They check the MuJoCo model of `tron1_sim` (`models/tron1.xml`) against physics and against the controller's model. They run on MuJoCo directly, without ROS: they are deterministic and take under a second each. Pinocchio, on the URDF of `tron1_description`, is the reference.

```bash
ros2 run tron1_eval check_sim       # prints the table, exit code 1 if a check fails
ros2 run tron1_eval check_wheels
colcon test --packages-select tron1_eval    # both, as tests
```

They are ported from `tron1_ws_gazebo` (Gazebo, 2026-11-23), with the same procedure and limits. The shared parts are in `tron1_eval/robot_model.py`:
- the Pinocchio model;
- the mapping of a MuJoCo state to Pinocchio: quaternion w x y z to x y z w; linear velocity from world to base axes; joints matched by name;
- the contact point of the model's tyre;
- the standing equilibrium.

### `check_sim`: physics laws

The robot falls from 30 m with its joints held in an asymmetric posture, and is pushed with 100 N for 0.1 s in the air.

| Check | Result (2026-12-20) | Expected |
|---|---|---|
| free-fall CoM acceleration | −9.8099 m/s² | −9.81 ± 0.05 |
| CoM Δv from the push | 0.4494 m/s | 0.4492 ± 0.005 (impulse / 22.264 kg) |
| position step = velocity at the end of the step × 1 ms | exact | within 0.02 m/s |
| quaternion norm | 1 | within 1e-6 |
| total mass, MuJoCo − URDF | 0 | within 1e-9 kg |
| CoM, MuJoCo − Pinocchio | 0 | within 1e-6 m |

The last two are new compared with Gazebo: they check the conversion of the URDF into MuJoCo. The posture is asymmetric (left ≠ right) so that a wrong joint mapping changes the CoM.

### `check_wheels`: the tyre against the controller's model

Does the MuJoCo tyre touch the ground where the controller's model says, and roll without slip?
1. The robot starts at the standing equilibrium with all joints held, and stands for 1 s. The equilibrium has knees at ±0.4 rad, the posture of the balance controller; base height and pitch are solved so that the CoM is above the contacts.
2. The wheels are freed (zero torque) while the legs stay held, and a 10 N push for 0.1 s starts the fall. The robot tips over as a passive pendulum; the base reaches about 0.9 m/s.
3. At every step Pinocchio computes the model's contact point, the lowest point of the torus in `tron1_model/config/tron1.yaml`, as the controller does. From the release until a tilt of 30° it must:
   - stay at the ground: mean within 0.5 mm, worst within 1 mm;
   - not slide: 0.02 m/s along the rolling direction, 0.01 m/s across.

| Result (2026-12-20, 25 disks, margin 0) | Value | Limit | Gazebo (2026-11-23) |
|---|---|---|---|
| contact point height, mean | −0.14 mm | ±0.5 mm | −0.020 mm |
| contact point height, worst | −0.21 mm | ±1 mm | −0.028 mm |
| slip along, max | 0.019 m/s | 0.02 m/s | 0.003–0.010 m/s |
| slip across, max | 0.003 m/s | 0.01 m/s | 0.0000 m/s |

What the numbers mean:
- **Contact height:** the negative values are the penetration of MuJoCo's soft contact under the robot's weight. Gazebo's contact is stiffer.
- **Slip along the rolling direction:** close to the limit, but it is not sliding. The tyre uses less than 10 % of the friction (tangential/normal force < 0.1, friction 0.6). The slip grows with the wheel speed, by the same amount with friction 2.0. It is the compliance of MuJoCo's soft contact.
- **With LimX's 1 mm contact margin** the check fails: contact point +1.86 mm, slip 0.023 m/s. See [tron1_sim, "Contact margin"](../tron1_sim/README.md#contact-margin).

The legs are held with a stiff PD (KP 1e4 N m/rad). With 1000 they sag 0.02 rad, and the robot drifts 2° from the equilibrium before the release. The tilt at the release, 8°, is mostly the equilibrium's own pitch (7.8°), measured from the vertical as in Gazebo.
