"""Left-right mirror of the wheel-foot observations/actions, and PPO with mirrored samples.

The WF_TRON1A joint axes are such that mirroring swaps left and right and negates abad, hip and
knee, while the wheels keep their sign. Joint order is Isaac Lab's (abad_L, abad_R, hip_L, ...).
"""
import torch
import torch.nn as nn

from rsl_rl.algorithm import PPO

JOINT_ORDER = ["abad_L_Joint", "abad_R_Joint", "hip_L_Joint", "hip_R_Joint",
               "knee_L_Joint", "knee_R_Joint", "wheel_L_Joint", "wheel_R_Joint"]
OBS_DIM = 28


def _joints(v):
    """6 leg joints, optionally followed by the 2 wheels."""
    out = v.unflatten(-1, (-1, 2)).flip(-1).flatten(-2).clone()
    out[..., :6] *= -1.0
    return out


def mirror_action(a):
    return _joints(a)


def mirror_std(s):
    return s.unflatten(-1, (-1, 2)).flip(-1).flatten(-2)


def mirror_obs(o):
    """[ang_vel 3, gravity 3, leg pos 6, joint vel 8, last action 8]"""
    assert o.shape[-1] == OBS_DIM, f"expected {OBS_DIM} observations, got {o.shape[-1]}"
    w, g, q, dq, a = o.split([3, 3, 6, 8, 8], dim=-1)
    return torch.cat((w * w.new_tensor([-1.0, 1.0, -1.0]), mirror_vector(g), _joints(q), _joints(dq), _joints(a)), -1)


def mirror_history(h):
    return mirror_obs(h.unflatten(-1, (-1, OBS_DIM))).flatten(-2)


def mirror_command(c):
    """[vx, vy, yaw rate]"""
    return c * c.new_tensor([1.0, -1.0, -1.0])


def mirror_vector(v):
    return v * v.new_tensor([1.0, -1.0, 1.0])


class SymmetricPPO(PPO):
    """LimX PPO where the actor and the velocity encoder also learn from the mirrored samples.

    As in rsl_rl's symmetry augmentation, a mirrored sample keeps the advantage and the old
    log-probability of the original. The critic (whose privileged input is not mirrored) and the
    KL that drives the learning rate use the original samples only.
    """

    def update(self):
        totals = {"value": 0.0, "surrogate": 0.0, "kl": 0.0, "encoder": 0.0}
        n = 0
        for (obs, critic_obs, history, _, commands, actions, old_values, advantages, returns, old_log_prob,
             old_mu, old_sigma) in self.storage.mini_batch_generator(
                 self.num_group, self.num_mini_batches, self.num_learning_epochs):
            size = obs.shape[0]
            history = torch.cat((history, mirror_history(history)))
            actor_in = torch.cat((self.encoder.encode(history), torch.cat((obs, mirror_obs(obs))),
                                  torch.cat((commands, mirror_command(commands)))), dim=-1)
            self.actor_critic.act(actor_in)
            log_prob = self.actor_critic.get_actions_log_prob(torch.cat((actions, mirror_action(actions))))
            entropy = self.actor_critic.entropy.mean()
            mu, sigma = self.actor_critic.action_mean[:size], self.actor_critic.action_std[:size]
            value = self.actor_critic.evaluate(critic_obs)

            with torch.no_grad():
                kl = torch.sum(torch.log(sigma / old_sigma + 1.0e-5)
                               + (old_sigma.square() + (old_mu - mu).square()) / (2.0 * sigma.square()) - 0.5, dim=-1).mean()
            if self.desired_kl is not None and self.schedule == "adaptive":
                if kl > self.desired_kl * 2.0:
                    self.learning_rate = max(1e-5, self.learning_rate / 1.5)
                elif 0.0 < kl < self.desired_kl / 2.0:
                    self.learning_rate = min(1e-2, self.learning_rate * 1.5)
                for group in self.optimizer.param_groups:
                    group["lr"] = self.learning_rate

            advantages = advantages.squeeze(-1).repeat(2)
            ratio = torch.exp(log_prob - old_log_prob.squeeze(-1).repeat(2))
            surrogate = torch.max(-advantages * ratio,
                                  -advantages * ratio.clamp(1.0 - self.clip_param, 1.0 + self.clip_param)).mean()
            value_loss = (value - returns).square()
            if self.use_clipped_value_loss:
                clipped = old_values + (value - old_values).clamp(-self.clip_param, self.clip_param)
                value_loss = torch.max(value_loss, (clipped - returns).square())
            value_loss = value_loss.mean()

            loss = surrogate + self.value_loss_coef * value_loss - self.entropy_coef * entropy
            self.optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(self.actor_critic.parameters(), self.max_grad_norm)
            self.optimizer.step()
            n += 1
            totals["value"] += value_loss.item()
            totals["surrogate"] += surrogate.item()
            totals["kl"] += kl.item()

        # Encoder: regression of the base linear velocity (first 3 critic observations).
        for _, critic_obs, history in self.storage.encoder_mini_batch_generator(
                self.num_mini_batches, self.num_learning_epochs):
            target = critic_obs[:, :3]
            self.encoder.encode(torch.cat((history, mirror_history(history))))
            loss = (self.encoder.get_encoder_out()[:, :3] - torch.cat((target, mirror_vector(target)))).square().mean()
            self.extra_optimizer.zero_grad()
            loss.backward()
            self.extra_optimizer.step()
            totals["encoder"] += loss.item()

        self.storage.clear()
        return totals["value"] / n, totals["encoder"] / n, totals["surrogate"] / n, totals["kl"] / n
