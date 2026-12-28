"""No-drift task, changed to remove the pitch oscillation at zero command (about 1.3 Hz).

The policy reacted too strongly to its own velocity estimate. Changes with respect to no_drift_cfg.py:
- rewards: no narrow term on forward velocity; - 2 (pitch rate)^2 when the command is zero;
- WFStillFrictionEnvCfg only: random joint friction up to 0.3 Nm, absent in LimX's training.
Meant to continue from a no-drift checkpoint (train.py --resume True --checkpoint_path ...).
"""
import torch
from bipedal_locomotion.tasks.locomotion import mdp
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from .no_drift_cfg import NoDriftEventsCfg, NoDriftRewardsCfg, WFNoDriftEnvCfg


def pitch_rate_still_l2(env, command_name: str, threshold: float):
    still = env.command_manager.get_command(command_name).norm(dim=1) < threshold
    return env.scene["robot"].data.root_ang_vel_b[:, 1].square() * still


@configclass
class StillRewardsCfg(NoDriftRewardsCfg):
    pen_pitch_rate_still = RewTerm(func=pitch_rate_still_l2, weight=-2.0,
                                   params={"command_name": "base_velocity", "threshold": 0.05})

    def __post_init__(self):
        self.rew_lin_vel_x_fine = None


# PhysX joint friction is a coefficient. Measured in Isaac Sim 4.5: torque = 0.6 * coefficient * force
# through the joint, linear between 50 and 100 N. Standing loads [N] from MuJoCo; the upper limits
# below give 0.3 Nm on every joint, the lower limit is zero.
STANDING_LOAD = {"abad": 48.0, "hip": 62.0, "knee": 85.0, "wheel": 100.0}


def joint_friction(joint, max_torque=0.3):
    return EventTerm(func=mdp.randomize_joint_parameters, mode="startup",
                     params={"asset_cfg": SceneEntityCfg("robot", joint_names=f"{joint}_.*"),
                             "friction_distribution_params": (0.0, max_torque / (0.6 * STANDING_LOAD[joint])),
                             "operation": "abs", "distribution": "uniform"})


@configclass
class FrictionEventsCfg(NoDriftEventsCfg):
    friction_abad = joint_friction("abad")
    friction_hip = joint_friction("hip")
    friction_knee = joint_friction("knee")
    friction_wheel = joint_friction("wheel")


@configclass
class WFStillEnvCfg(WFNoDriftEnvCfg):
    rewards: StillRewardsCfg = StillRewardsCfg()


@configclass
class WFStillFrictionEnvCfg(WFStillEnvCfg):
    events: FrictionEventsCfg = FrictionEventsCfg()
