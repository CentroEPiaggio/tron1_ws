# tron1_model

Thunder dynamics model of the TRON1 wheel-foot, as a C++ library (`tron1_model`, class `thunder_tron1`).

- Floating base with **body twist**.
- Kinematics and dynamics.
- Rolling contacts of the two wheels, with the tyres as a torus (outer radius 0.1298 m, crown radius 0.023 m, centred 7.7 mm outwards; the values of `tron1_description`).
- Linearisation of the constrained dynamics (thunder `lin_builder`).

The code in `generated/` is generated, so don't edit it. It is committed so the workspace builds without the thunder container.

## Conventions (thunder floating base, `twist: body`)

| Input | Meaning |
|---|---|
| `set_pose_base([p; quat])` | base origin and orientation in world; quaternion **x y z w**, normalised by the caller |
| `set_twist_base([v; w])` | velocity of the base origin and angular velocity, in **base axes**, i.e. `[Rᵀṗ; Rᵀω]` (the gyro gives `w` directly) |
| `set_acc_base` | time derivative of the `twist_base` components; this is not the classical acceleration |
| `set_q`, `set_dq`, `set_ddq` | joints, in the order `abad_L, hip_L, knee_L, wheel_L, abad_R, hip_R, knee_R, wheel_R` (LimX SDK names `*_Joint`) |

Outputs are stacked `[base (6); joints (8)]`, `nv = 14`:
- `get_M()`, `get_C()`, `get_Cdq()`, `get_G()`, `get_tau()`. Their first 6 rows are the base wrench in base axes.
- `get_J_<frame>()` and `get_J_<frame>_dot()` for the named frames `wheel_L_Link`, `wheel_R_Link`, `imu_Link`. These are 6×14 and give `[v; ω]` of the frame origin in **world axes**.
- Per wheel:
  - `get_p_contact_<wheel>()`: contact point, the lowest point of the tyre torus: `c + o a + (R − ρ) d − ρ z` (thunder `docs/plugins/contact_builder_plugin.md`);
  - `get_R_contact_<wheel>()`: contact frame (rolling direction, lateral, normal);
  - `get_J_contact_<wheel>()` (3×14): rolling without slipping is `J_contact u = 0`;
  - `get_J_contact_<wheel>_dot()`: the drift is `J_contact_dot u`.

- Linearisation, with `set_tau_j` (8) and `set_lambda_contact` (6, world axes, L then R) as extra inputs at the operating point:
  - `get_lin_E()` (20×20) `= [M, −J_cᵀ; J_c, 0]`;
  - `get_lin_Fx()`, `get_lin_Fu()` (20×14) and `get_lin_Ftau()` (20×8): derivatives of the residual of dynamics and rolling w.r.t. the configuration (tangent coordinates, body retraction), the velocities and the joint torques;
  - `get_lin_Ak()` (14×14): kinematics of the tangent coordinates.

  A, B, C, D follow with one solve with `lin_E` (`tron1_control/linearization.hpp`). They are not generated explicitly: on this robot the explicit form takes 160 s to compile and 72 µs per evaluation. The descriptor form takes 18 s, and 13 µs including the LU of `lin_E`.

The full definitions are in thunder's `docs/floating_base.md`, `docs/plugins/contact_builder_plugin.md` and `docs/plugins/lin_builder_plugin.md`.

## Regenerating

The thunder configuration is `config/tron1.yaml`; it is the single source of truth. After changing it, or after changing `tron1_description`, run on the host:

```bash
Tron1/generate_tron1_model.bash          # this workspace (tron1_ws); tron1_ws_gazebo for the Gazebo one
```

The script and thunder are not in this repository: they are in Giorgio's `Tron1` folder (`thunder_cli.bash`, thunder from `thunder_contacts`). Without them the package still builds, from the committed `generated/`.

The script runs three steps:
1. it expands the xacro in a throw-away container of this workspace (`./run.bash dev`; the workspace must be built);
2. it runs `thunder gen` in the thunder container (`Tron1/thunder_cli.bash`);
3. it copies the result into `generated/` and the URDF into `config/tron1.urdf`.

`generated/THUNDER_VERSION` records the thunder commit used.

## Tests

`colcon test --packages-select tron1_model` compares the model with Pinocchio's free-flyer on the same URDF:
- the joint order;
- `M`, `G`, `Cdq`, `C` and `tau`;
- the wheel `J` and `J_dot`;
- the contact point (the lowest point of the torus, from Pinocchio's wheel frame) and `J_contact u` against the velocity of the wheel point at the contact.

It also fails if `config/tron1.urdf` no longer matches `tron1_description` (the model is stale). The comparison ignores comments and the folder of the meshes, an absolute path that changes when the workspace moves.
