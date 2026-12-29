"""One-wheel task on CPU: starting pose, reward terms, pushes, terminations.

    isaaclab.sh -p /workspace/tron1_training/test_one_wheel.py
"""
import os
import sys

from isaaclab.app import AppLauncher

app = AppLauncher(headless=True, device="cpu").app

import torch  # noqa: E402
from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tron1_training import one_wheel_cfg as ow  # noqa: E402

cfg = ow.WFOneWheelEnvCfg()
cfg.scene.num_envs, cfg.sim.device = 32, "cpu"
cfg.events.push_robot.params["probability"] = 0.2
env = ManagerBasedRLEnv(cfg)
env.reset()
robot = env.scene["robot"]
print("joints", dict(zip(robot.joint_names, robot.data.default_joint_pos[0].tolist())), flush=True)


def show(name, x):
    print(f"{name}: mean {x.mean():+.4f} min {x.min():+.4f} max {x.max():+.4f}", flush=True)


show("base height", robot.data.root_pos_w[:, 2])
show("right wheel height", ow.tyre(env, "R")[0][:, 2])
show("left tyre lowest point", ow.tyre(env, "L")[0][:, 2])
show("lateral balance e", ow.fall_to_side(env))
names = env.reward_manager.active_terms
print("reward terms", dict(zip(names, [c.weight for c in env.reward_manager._term_cfgs])), flush=True)
print("terminations", env.termination_manager.active_terms, "| commands", env.command_manager.get_command("base_velocity").abs().max().item())
m = robot.root_physx_view.get_material_properties()
print("friction: same on all shapes", bool((m[..., 0] == m[:, :1, 0]).all()), "range", m[..., 0].min().item(), m[..., 0].max().item())
length, forces, alive = [], [], torch.zeros(32)
for k in range(150):
    _, _, done, out, _ = env.step(torch.zeros(32, 8))
    forces.append(robot._external_force_b[0, robot.find_bodies("base_Link")[0][0], :2].norm().item())
    if k in (0, 5):
        print(f"step {k}: reward/s", {n: round(v, 3) for n, v in zip(names, env.reward_manager._step_reward.mean(0).tolist())}, flush=True)
    alive += 1
    length += alive[done | out].tolist()
    alive[done | out] = 0
print("push on robot 0 [N]", [round(f) for f in forces[:60]])
print(f"zero action: {len(length)} episodes, mean {sum(length) / max(len(length), 1) * 0.02:.2f} s")
print("DONE", flush=True)
os._exit(0)
