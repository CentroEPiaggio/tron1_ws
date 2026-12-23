"""LimX blind-flat wheel-foot task, changed to remove the yaw drift at zero command.

Changes with respect to Isaac-Limx-WF-Blind-Flat-v0 (everything else is LimX's):
- rewards: two narrow tracking terms, + 0.5 exp(-err^2 / 0.01) on yaw rate and on forward velocity;
- commands: 15% standing robots (was 2%), heading correction on half of them (was all, which hides
  the drift during training), no lateral velocity (the wheels cannot do it);
- PPO: mirrored samples (symmetry.py).
"""
import os

import rsl_rl.runner.on_policy_runner as runner_module
import torch
from bipedal_locomotion.tasks.locomotion import mdp
from bipedal_locomotion.tasks.locomotion.agents.limx_rsl_rl_ppo_cfg import WF_TRON1AFlatPPORunnerCfg
from bipedal_locomotion.tasks.locomotion.cfg.WF.limx_base_env_cfg import EventsCfg, RewardsCfg
from bipedal_locomotion.tasks.locomotion.robots.limx_wheelfoot_env_cfg import WFBlindFlatEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.utils import configclass

from .symmetry import JOINT_ORDER, SymmetricPPO

runner_module.SymmetricPPO = SymmetricPPO  # the LimX runner looks the class up by name in its own module


def track_lin_vel_x_exp(env, command_name: str, std: float):
    error = env.command_manager.get_command(command_name)[:, 0] - env.scene["robot"].data.root_lin_vel_b[:, 0]
    return torch.exp(-error.square() / std**2)


def check_joint_order(env, env_ids):
    """symmetry.py depends on the joint order: stop if the robot model changes it."""
    names = list(env.scene["robot"].joint_names)
    if names != JOINT_ORDER:
        raise RuntimeError(f"joint order is {names}, the mirror expects {JOINT_ORDER}")


@configclass
class NoDriftRewardsCfg(RewardsCfg):
    rew_ang_vel_z_fine = RewTerm(func=mdp.track_ang_vel_z_exp, weight=0.5,
                                 params={"command_name": "base_velocity", "std": 0.1})
    rew_lin_vel_x_fine = RewTerm(func=track_lin_vel_x_exp, weight=0.5,
                                 params={"command_name": "base_velocity", "std": 0.1})


@configclass
class NoDriftEventsCfg(EventsCfg):
    check_joints = EventTerm(func=check_joint_order, mode="startup")


@configclass
class WFNoDriftEnvCfg(WFBlindFlatEnvCfg):
    rewards: NoDriftRewardsCfg = NoDriftRewardsCfg()
    events: NoDriftEventsCfg = NoDriftEventsCfg()

    def __post_init__(self):
        super().__post_init__()
        cmd = self.commands.base_velocity
        cmd.rel_standing_envs = 0.15
        cmd.rel_heading_envs = 0.5
        cmd.ranges.lin_vel_y = (0.0, 0.0)


@configclass
class WFNoDriftRunnerCfg(WF_TRON1AFlatPPORunnerCfg):
    def __post_init__(self):
        self.experiment_name = "wf_tron_1a_no_drift"
        self.algorithm.class_name = "SymmetricPPO"
        self.device = os.environ.get("TRON1_RL_DEVICE", self.device)  # "cpu" for smoke tests
