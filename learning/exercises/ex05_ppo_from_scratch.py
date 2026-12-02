"""Exercise 5 — PPO from scratch, on a toy "balance" problem.

Stage: 04-reinforcement-learning

Everything microduck_rl does at scale, in one readable file:

  * many environments stepped in parallel (microduck_rl: 4096 on a GPU; here 64 in numpy)
  * a Gaussian policy (actor) and a value function (critic)
  * Generalised Advantage Estimation (GAE)
  * the PPO clipped objective, minibatches, several epochs per batch
  * DOMAIN RANDOMISATION: each episode gets a different pole mass and motor
    strength, so the policy cannot overfit one exact physics — the same idea that
    lets a policy trained in MuJoCo walk on a real duck (sim2real)

The task: an inverted pendulum (think: the duck's trunk over its ankle). The
action is a torque; reward is for staying upright with little effort.

Run:  python3 ex05_ppo_from_scratch.py          (~1-3 minutes on a laptop CPU)
"""

import numpy as np
import torch
from torch import nn

torch.manual_seed(0)
RNG = np.random.default_rng(0)

N_ENVS = 64
HORIZON = 128          # steps per env per update
DT = 0.02              # 50 Hz — same as the duck's control loop
EPISODE_STEPS = 250    # 5 seconds
OBS_DIM, ACT_DIM = 3, 1


class PendulumEnv:
    """Vectorised inverted pendulum. Angle 0 = upright."""

    def __init__(self, n, randomise=True):
        self.n = n
        self.randomise = randomise
        self.theta = np.zeros(n)
        self.omega = np.zeros(n)
        self.t = np.zeros(n, dtype=int)
        self.mass = np.ones(n)
        self.strength = np.ones(n)
        self.reset(np.ones(n, dtype=bool))

    def reset(self, mask):
        k = mask.sum()
        self.theta[mask] = RNG.uniform(-0.3, 0.3, k)
        self.omega[mask] = RNG.uniform(-0.3, 0.3, k)
        self.t[mask] = 0
        if self.randomise:
            # Domain randomisation: every new episode is a slightly different robot.
            self.mass[mask] = RNG.uniform(0.7, 1.3, k)
            self.strength[mask] = RNG.uniform(0.7, 1.3, k)

    def obs(self):
        return np.stack([np.sin(self.theta), np.cos(self.theta), 0.1 * self.omega], 1).astype(np.float32)

    def step(self, action):
        torque = np.clip(action[:, 0], -1, 1) * 6.0 * self.strength   # max torque beats gravity at small tilts
        g, length = 9.81, 1.0
        alpha = (g / length) * np.sin(self.theta) + torque / (self.mass * length**2)
        self.omega = np.clip(self.omega + alpha * DT, -8, 8)
        self.theta = self.theta + self.omega * DT
        self.t += 1

        upright = np.cos(self.theta)                       # 1 when upright
        reward = upright - 0.01 * self.omega**2 - 0.001 * torque**2
        fell = np.abs(self.theta) > 1.0
        reward = np.where(fell, -1.0, reward)              # termination penalty
        timeout = self.t >= EPISODE_STEPS
        done = fell | timeout
        self.reset(done)
        return self.obs(), reward.astype(np.float32), fell, timeout


class ActorCritic(nn.Module):
    def __init__(self):
        super().__init__()
        self.actor = nn.Sequential(nn.Linear(OBS_DIM, 64), nn.ELU(), nn.Linear(64, 64), nn.ELU(), nn.Linear(64, ACT_DIM))
        self.critic = nn.Sequential(nn.Linear(OBS_DIM, 64), nn.ELU(), nn.Linear(64, 64), nn.ELU(), nn.Linear(64, 1))
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))

    def dist(self, obs):
        return torch.distributions.Normal(self.actor(obs), self.log_std.exp())


def evaluate(model, randomise, episodes=32):
    env = PendulumEnv(episodes, randomise=randomise)
    obs = env.obs()
    alive = np.ones(episodes, dtype=bool)
    steps = np.zeros(episodes)
    for _ in range(EPISODE_STEPS):
        with torch.no_grad():
            act = model.actor(torch.from_numpy(obs)).numpy()   # deterministic: the mean
        obs, _, fell, timeout = env.step(act)
        steps += alive
        alive &= ~(fell | timeout)
        if not alive.any():
            break
    return steps.mean() / EPISODE_STEPS


def train(iterations=150, gamma=0.99, lam=0.95, clip=0.2, epochs=5, minibatches=4, lr=1e-3):
    env = PendulumEnv(N_ENVS)
    model = ActorCritic()
    opt = torch.optim.Adam(model.parameters(), lr=lr)
    obs = torch.from_numpy(env.obs())

    for it in range(iterations):
        # ---- 1. Roll out: collect HORIZON steps from every env ----------
        buf_obs, buf_act, buf_logp, buf_rew, buf_done, buf_val, buf_trunc = [], [], [], [], [], [], []
        for _ in range(HORIZON):
            with torch.no_grad():
                d = model.dist(obs)
                act = d.sample()
                logp = d.log_prob(act).sum(-1)
                val = model.critic(obs).squeeze(-1)
            next_obs, rew, fell, timeout = env.step(act.numpy())
            buf_obs.append(obs); buf_act.append(act); buf_logp.append(logp); buf_val.append(val)
            buf_rew.append(torch.from_numpy(rew))
            buf_done.append(torch.from_numpy(fell | timeout).float())
            buf_trunc.append(torch.from_numpy(timeout & ~fell).float())
            obs = torch.from_numpy(next_obs)

        with torch.no_grad():
            last_val = model.critic(obs).squeeze(-1)

        # ---- 2. GAE: how much better than expected was each action? -------
        rew = torch.stack(buf_rew); done = torch.stack(buf_done); val = torch.stack(buf_val)
        trunc = torch.stack(buf_trunc)
        raw_reward = rew.mean().item()    # for logging, before bootstrapping
        rew = rew + gamma * trunc * val   # timeouts are not failures: bootstrap them
        adv = torch.zeros_like(rew)
        gae = torch.zeros(N_ENVS)
        for t in reversed(range(HORIZON)):
            next_v = last_val if t == HORIZON - 1 else val[t + 1]
            delta = rew[t] + gamma * next_v * (1 - done[t]) - val[t]
            gae = delta + gamma * lam * (1 - done[t]) * gae
            adv[t] = gae
        ret = adv + val

        # ---- 3. PPO update: several epochs of minibatch SGD --------------
        b_obs = torch.cat(buf_obs); b_act = torch.cat(buf_act); b_logp = torch.cat(buf_logp)
        b_adv = adv.flatten(); b_ret = ret.flatten()
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)
        n = b_obs.shape[0]
        for _ in range(epochs):
            idx = torch.randperm(n)
            for mb in idx.chunk(minibatches):
                d = model.dist(b_obs[mb])
                ratio = (d.log_prob(b_act[mb]).sum(-1) - b_logp[mb]).exp()
                surr = torch.min(ratio * b_adv[mb], ratio.clamp(1 - clip, 1 + clip) * b_adv[mb])
                v_loss = (model.critic(b_obs[mb]).squeeze(-1) - b_ret[mb]).pow(2).mean()
                loss = -surr.mean() + 0.5 * v_loss - 0.001 * d.entropy().sum(-1).mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), 1.0)
                opt.step()

        if it % 10 == 0 or it == iterations - 1:
            print(f"iter {it:4d}  mean reward/step {raw_reward:+.3f}  "
                  f"std {model.log_std.exp().item():.3f}  "
                  f"survival(eval) {evaluate(model, randomise=True):.0%}")
    return model


def main():
    model = train()
    print()
    print(f"final survival, nominal physics:    {evaluate(model, randomise=False):.0%}")
    print(f"final survival, randomised physics: {evaluate(model, randomise=True):.0%}")
    print()
    print("Map to microduck_rl:  PendulumEnv -> mjlab MuJoCo-Warp env with 4096 ducks,")
    print("reward -> velocity tracking + regularisers, ActorCritic -> rsl_rl MLP,")
    print("mass/strength DR -> battery voltage, friction, command delay DR.")

    # --- Your turn -------------------------------------------------------
    # 1. Train with randomise=False, then evaluate on randomised physics.
    #    Is the policy more brittle? That gap is the sim2real gap in miniature.
    # 2. Remove the termination penalty. Does learning slow down?
    # 3. Add a 1-step action delay to PendulumEnv (like the real servo bus).
    #    Train without it, test with it. Then train with it.
    # 4. Export model.actor to ONNX (see ex04) and run it in onnxruntime.


if __name__ == "__main__":
    main()
