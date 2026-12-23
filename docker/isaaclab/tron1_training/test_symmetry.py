"""Tests without simulator and GPU:  isaaclab.sh -p /workspace/tron1_training/test_symmetry.py"""
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rsl_rl.modules import ActorCritic, MLP_Encoder  # noqa: E402

from tron1_training.symmetry import (SymmetricPPO, mirror_action, mirror_command, mirror_history,  # noqa: E402
                                     mirror_obs, mirror_vector)


def test_mirror():
    a = torch.arange(1.0, 9.0)  # abad_L, abad_R, hip_L, hip_R, knee_L, knee_R, wheel_L, wheel_R
    assert mirror_action(a).tolist() == [-2, -1, -4, -3, -6, -5, 8, 7]
    for f, n in ((mirror_action, 8), (mirror_obs, 28), (mirror_history, 280), (mirror_command, 3), (mirror_vector, 3)):
        x = torch.randn(5, n)
        assert torch.equal(f(f(x)), x), f.__name__
    h = torch.randn(4, 10, 28)
    assert torch.equal(mirror_history(h.flatten(1)), mirror_obs(h).flatten(1))


def asymmetry(alg, obs, hist, cmd):
    def pi(o, h, c):
        return alg.actor_critic.act_inference(torch.cat((alg.encoder.encode(h), o, c), -1))
    with torch.no_grad():
        return (pi(mirror_obs(obs), mirror_history(hist), mirror_command(cmd)) - mirror_action(pi(obs, hist, cmd))).abs().mean().item()


def test_update():
    """Learn a mirror-symmetric target from samples of one side only (always yaw command > 0)."""
    torch.manual_seed(0)
    envs, steps, ncritic = 256, 24, 60
    enc = MLP_Encoder(280, 3, [256, 128], output_detach=True)
    ac = ActorCritic(28 + 3 + 3, ncritic + 3, 8, [512, 256, 128], [512, 256, 128])
    alg = SymmetricPPO(envs, enc, ac, num_learning_epochs=5, num_mini_batches=4, entropy_coef=0.0, gamma=0.99,
                       schedule="adaptive", desired_kl=0.01)
    alg.init_storage(envs, steps, [28], [ncritic + 3], [280], [3], [8])
    rewards = []
    for _ in range(60):
        total = 0.0
        with torch.inference_mode():
            for _ in range(steps):
                obs, hist, critic = torch.randn(envs, 28), torch.randn(envs, 280), torch.randn(envs, ncritic)
                cmd = torch.rand(envs, 3) * torch.tensor([1.0, 0.0, 1.0])
                act = alg.act(obs, hist, cmd, critic)
                target = torch.zeros(envs, 8)
                target[:, 6], target[:, 7] = -cmd[:, 2], cmd[:, 2]  # turn with the wheels
                r = -(act - target).square().sum(-1)
                total += r.mean().item() / steps
                alg.process_env_step(r, torch.ones(envs), {}, obs)
            alg.compute_returns(torch.zeros(envs, ncritic + 3))
        out = alg.update()
        assert all(torch.isfinite(torch.tensor(out)))
        rewards.append(total)
    obs, hist, cmd = torch.randn(512, 28), torch.randn(512, 280), torch.tensor([[0.0, 0.0, -0.8]]).repeat(512, 1)
    with torch.no_grad():
        wheels = alg.actor_critic.act_inference(torch.cat((alg.encoder.encode(hist), obs, cmd), -1))[:, 6:].mean(0)
    print(f"reward {rewards[0]:.2f} -> {rewards[-1]:.2f}, asymmetry {asymmetry(alg, obs, hist, cmd):.3f}, "
          f"wheels for the never-seen yaw -0.8: {wheels.tolist()}")
    assert rewards[-1] > rewards[0] + 2.0
    assert wheels[0] > 0.3 and wheels[1] < -0.3


if __name__ == "__main__":
    test_mirror()
    test_update()
    print("ok")
