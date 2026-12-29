"""Balance on the left wheel at zero command, starting from the balanced pose (right wheel up).

Balancing on the right wheel is the mirror image of the same policy. Changes with respect to
Isaac-Limx-WF-Blind-Flat-v0 (everything else is LimX's):
- model: round tyres (round_wheel.py);
- default joint angles (zero action) hold the balanced pose: params.yaml must have the same ones;
- rewards: OneWheelRewardsCfg below; - episodes also end when the right wheel touches the ground;
- randomization: smaller than LimX's; pushes last 0.2 s instead of one 0.02 s step.
"""
import math
import os

import torch
from bipedal_locomotion.assets.config.wheelfoot_cfg import WHEELFOOT_CFG
from bipedal_locomotion.tasks.locomotion import mdp
from bipedal_locomotion.tasks.locomotion.agents.limx_rsl_rl_ppo_cfg import WF_TRON1AFlatPPORunnerCfg
from bipedal_locomotion.tasks.locomotion.cfg.WF.limx_base_env_cfg import EventsCfg, RewardsCfg, TerminationsCfg
from bipedal_locomotion.tasks.locomotion.robots.limx_wheelfoot_env_cfg import WFBlindFlatEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_from_euler_xyz, quat_mul, sample_uniform

from .round_wheel import CENTER_Y, RADIUS, SECTION, with_round_wheels

# Balanced pose (from MuJoCo, same tyre): base at 0.80 m, leaning 8 deg to the left, no pitch, centre
# of mass above the contact point, right wheel 15 cm up.
LEAN = -math.radians(8.0)
BASE_HEIGHT = 0.80
CONTACT = (-0.0050, -0.0544, -BASE_HEIGHT)  # contact point from the base, base heading, world vertical [m]
POSE = {"abad_L_Joint": -0.198, "hip_L_Joint": 0.2546, "knee_L_Joint": 0.5891,
        "abad_R_Joint": -0.100, "hip_R_Joint": -0.5223, "knee_R_Joint": -1.0446, "wheel_L_Joint": 0.0, "wheel_R_Joint": 0.0}
# Default angles, i.e. the PD target for zero action: the pose + static torque / 40, so that it carries the weight.
HOLD = {"abad_L_Joint": 0.4009, "hip_L_Joint": 0.3659, "knee_L_Joint": -0.4622,
        "abad_R_Joint": -0.1627, "hip_R_Joint": -0.5663, "knee_R_Joint": -1.1841, "wheel_.*": 0.0}
SIDE = {"L": 1.0, "R": -1.0}


def tyre(env, side):
    """Lowest point of a tyre, and its axle direction. World frame."""
    robot = env.scene["robot"]
    i = robot.body_names.index(f"wheel_{side}_Link")
    pos, quat = robot.data.body_link_pos_w[:, i], robot.data.body_link_quat_w[:, i]
    axle = quat_apply(quat, torch.tensor([0.0, 1.0, 0.0], device=pos.device).expand_as(pos))
    up = torch.tensor([0.0, 0.0, 1.0], device=pos.device).expand_as(pos)
    radial = torch.nn.functional.normalize(up - axle * axle[:, 2:3], dim=-1)
    return pos + SIDE[side] * CENTER_Y * axle - (RADIUS - SECTION) * radial - SECTION * up, axle


def fall_to_side(env):
    """Lateral distance [m] of the centre of mass from the contact point + 0.28 s * its lateral velocity."""
    robot = env.scene["robot"]
    if not hasattr(env, "_link_mass"):  # masses are randomized once, at startup
        env._link_mass = robot.root_physx_view.get_masses().to(env.device).unsqueeze(-1)
    share = env._link_mass / env._link_mass.sum(dim=1, keepdim=True)
    com = (robot.data.body_com_pos_w * share).sum(dim=1)
    vel = (robot.data.body_com_lin_vel_w * share).sum(dim=1)
    contact, axle = tyre(env, "L")
    side = torch.nn.functional.normalize(axle[:, :2], dim=-1)
    return ((com - contact)[:, :2] * side).sum(-1) + 0.28 * (vel[:, :2] * side).sum(-1)


def lateral_balance(env, std: float):
    return torch.exp(-(fall_to_side(env) / std).square())


def right_wheel_height(env, target: float, std: float):
    height = tyre(env, "R")[0][:, 2] - env.scene.env_origins[:, 2]
    return torch.exp(-((height - target) / std).square())


def in_contact(env, sensor_cfg: SceneEntityCfg, threshold: float):
    force = env.scene.sensors[sensor_cfg.name].data.net_forces_w[:, sensor_cfg.body_ids]
    return (force.norm(dim=-1) > threshold).all(dim=1).float()


def pitch_l2(env):
    return env.scene["robot"].data.projected_gravity_b[:, 0].square()


def reset_on_one_wheel(env, env_ids, angle: float, joint: float, lin_vel: float, ang_vel: float):
    """Balanced pose with small random errors, turned about the contact point, any heading."""
    robot = env.scene["robot"]
    n, dev = len(env_ids), env.device

    def rand(size, limit):
        return sample_uniform(-limit, limit, size, dev)

    zero = torch.zeros(n, device=dev)
    yaw = rand((n,), math.pi)
    error = quat_from_euler_xyz(rand((n,), angle), rand((n,), angle), yaw)
    contact = torch.tensor(CONTACT, device=dev).expand(n, 3)
    pos = quat_apply(error, -contact)
    pos[:, 2] += 0.003  # joint errors can move the wheel a few mm down
    pos[:, :2] += rand((n, 2), 0.5)
    lean = quat_from_euler_xyz(zero + LEAN, zero, zero)
    quat = quat_mul(error, lean)
    robot.write_root_pose_to_sim(torch.cat((pos + env.scene.env_origins[env_ids], quat), dim=-1), env_ids=env_ids)
    robot.write_root_velocity_to_sim(torch.cat((rand((n, 3), lin_vel), rand((n, 3), ang_vel)), dim=-1), env_ids=env_ids)
    q = torch.tensor([POSE[j] for j in robot.joint_names], device=dev).repeat(n, 1)
    q += rand(q.shape, 1.0) * torch.tensor([joint * (0.3 if "_L_" in j else 1.0) for j in robot.joint_names], device=dev)
    robot.write_joint_state_to_sim(q, rand(q.shape, ang_vel), env_ids=env_ids)


def push(env, env_ids, force: float, steps: int, probability: float):
    """Horizontal push on the base, any direction, constant for some control steps."""
    robot = env.scene["robot"]
    if not hasattr(env, "_push_left"):
        env._push_left = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)
        env._push_force = torch.zeros(env.num_envs, 1, 3, device=env.device)
        env._push_body = robot.find_bodies("base_Link")[0]
    env._push_left -= 1
    env._push_left[env.episode_length_buf <= 1] = 0
    new = (env._push_left <= 0) & (torch.rand(env.num_envs, device=env.device) < probability)
    n = int(new.sum())
    size, angle = force * torch.rand(n, device=env.device), sample_uniform(-math.pi, math.pi, (n,), env.device)
    env._push_force[new, 0] = torch.stack((size * angle.cos(), size * angle.sin(), torch.zeros_like(size)), dim=-1)
    env._push_left[new] = steps
    env._push_force[env._push_left <= 0] = 0.0
    robot.set_external_force_and_torque(env._push_force, torch.zeros_like(env._push_force), body_ids=env._push_body)


def robot_friction(env, env_ids, friction: tuple[float, float]):
    """One friction coefficient per robot (LimX's version would give each disk of a tyre its own), no bounce."""
    view = env.scene["robot"].root_physx_view
    m = view.get_material_properties()
    m[:] = 0.0
    m[..., :2] = sample_uniform(*friction, (m.shape[0], 1, 1), "cpu")
    view.set_material_properties(m, torch.arange(m.shape[0], device="cpu"))


@configclass
class OneWheelRewardsCfg(RewardsCfg):
    rew_left_wheel_contact = RewTerm(func=in_contact, weight=1.0, params={
        "sensor_cfg": SceneEntityCfg("contact_forces", body_names="wheel_L_Link"), "threshold": 1.0})
    rew_right_wheel_height = RewTerm(func=right_wheel_height, weight=1.0, params={"target": 0.15, "std": 0.05})
    rew_lateral_balance = RewTerm(func=lateral_balance, weight=2.0, params={"std": 0.05})

    def __post_init__(self):
        # these ask for two equal legs
        self.rew_leg_symmetry = None
        self.rew_same_foot_x_position = None
        self.pen_feet_distance = None
        # balancing needs the body to lean and the legs to move
        self.pen_flat_orientation_l2 = RewTerm(func=pitch_l2, weight=-12.0)
        self.stand_still.weight = -1.0
        self.pen_ang_vel_xy.weight = -0.05
        self.pen_vel_non_wheel_l2.weight = -0.01


@configclass
class OneWheelTerminationsCfg(TerminationsCfg):
    right_wheel_contact = DoneTerm(func=mdp.illegal_contact, params={
        "sensor_cfg": SceneEntityCfg("contact_forces", body_names="wheel_R_Link"), "threshold": 1.0})
    fallen = DoneTerm(func=mdp.bad_orientation, params={"limit_angle": 0.8})


@configclass
class OneWheelEventsCfg(EventsCfg):
    def __post_init__(self):
        self.robot_physics_material = EventTerm(func=robot_friction, mode="startup", params={"friction": (0.6, 1.0)})
        self.reset_robot_base = EventTerm(func=reset_on_one_wheel, mode="reset", params={
            "angle": math.radians(2.0), "joint": 0.05, "lin_vel": 0.05, "ang_vel": 0.1})
        self.reset_robot_joints = None  # done by reset_on_one_wheel
        self.push_robot = EventTerm(func=push, mode="interval", interval_range_s=(0.0, 0.0),
                                    params={"force": 30.0, "steps": 10, "probability": 0.004})


@configclass
class WFOneWheelEnvCfg(WFBlindFlatEnvCfg):
    """Small disturbances: pushes up to 30 N, centre of mass of each link within 1 cm."""

    rewards: OneWheelRewardsCfg = OneWheelRewardsCfg()
    terminations: OneWheelTerminationsCfg = OneWheelTerminationsCfg()
    events: OneWheelEventsCfg = OneWheelEventsCfg()

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = with_round_wheels(WHEELFOOT_CFG).replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.robot.init_state = self.scene.robot.init_state.replace(pos=(0.0, 0.0, 0.85), joint_pos=HOLD)
        cmd = self.commands.base_velocity
        cmd.heading_command, cmd.ranges.heading = False, None
        cmd.rel_standing_envs, cmd.rel_heading_envs = 1.0, 0.0
        cmd.ranges.lin_vel_x = cmd.ranges.lin_vel_y = cmd.ranges.ang_vel_z = (0.0, 0.0)
        self.randomize(force=30.0, com=0.01, base_mass=0.5, scale=0.05, gains=0.1)

    def randomize(self, force, com, base_mass, scale, gains):
        ev, around = self.events, (1.0 - scale, 1.0 + scale)
        ev.push_robot.params["force"] = force
        ev.robot_center_of_mass.params["com_distribution_params"] = ((-com, com),) * 3
        ev.add_base_mass.params["mass_distribution_params"] = (-base_mass, base_mass)
        ev.add_link_mass.params["mass_distribution_params"] = around
        ev.radomize_rigid_body_mass_inertia.params["mass_inertia_distribution_params"] = around
        ev.randomize_actuator_gains.params["stiffness_distribution_params"] = (1.0 - gains, 1.0 + gains)
        ev.randomize_actuator_gains.params["damping_distribution_params"] = (1.0 - gains, 1.0 + gains)


@configclass
class WFOneWheelHardEnvCfg(WFOneWheelEnvCfg):
    """Medium disturbances: pushes up to 60 N, centre of mass of each link within 2 cm."""

    def __post_init__(self):
        super().__post_init__()
        self.randomize(force=60.0, com=0.02, base_mass=1.0, scale=0.1, gains=0.2)


@configclass
class WFOneWheelRunnerCfg(WF_TRON1AFlatPPORunnerCfg):
    """LimX's PPO without mirrored samples: here the two legs do different things."""

    def __post_init__(self):
        self.experiment_name = "wf_tron_1a_one_wheel"
        self.max_iterations = 5000
        self.policy.init_noise_std = 0.5
        self.device = os.environ.get("TRON1_RL_DEVICE", self.device)  # "cpu" for smoke tests
