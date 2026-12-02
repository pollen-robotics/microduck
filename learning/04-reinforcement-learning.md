# Stage 4 — Reinforcement learning

> **New to RL?** Read [How reinforcement learning works — a beginner's explanation](04a-rl-explained.md)
> first. It covers the same ideas in plain words, tied line by line to exercise 5.

Nobody wrote the duck's walking by hand. It was **learned by trial and error in simulation**. This
stage explains how, from first principles to the exact algorithm used.

## 4.1 The core idea

```text
            observation (61 numbers)
   ┌─────────────────────────────────────────┐
   │                                         ▼
 ENVIRONMENT                               AGENT (policy π: a neural net)
 (simulated duck)                            │
   ▲                                         │
   └──────────── action (14 numbers) ────────┘
              + reward (one number: "how good was that?")
```

The agent tries actions, gets rewards, and adjusts the net to get more total reward over time.
Formally it is a **Markov Decision Process (MDP)**: states *s*, actions *a*, transitions
*P(s'|s,a)*, reward *r(s,a)*, discount γ. The goal is the policy that maximises expected
**return**, the discounted sum of future rewards.

Vocabulary you must own:

| Term | Meaning | In the duck |
|---|---|---|
| Observation | what the agent sees | the 61 floats |
| Action | what it does | 14 joint offsets |
| Reward | the per-step score | track the commanded velocity, stay upright, do not jerk the joints… |
| Episode | one try, from reset to termination | spawn, walk until fall or timeout |
| Policy π(a\|s) | the actor network | what ends up in `policy.onnx` |
| Value V(s) | expected return from s | the critic; **not** exported, only used in training |
| Advantage A(s,a) | how much better a was than average | the training signal |

## 4.2 From REINFORCE to PPO

1. **Policy gradient (REINFORCE):** increase the log-probability of actions that led to
   high return. Simple, but noisy.
2. **Actor-critic:** subtract a learned baseline V(s), and push on the *advantage* instead of raw
   return. Much less noise.
3. **GAE (Generalised Advantage Estimation):** a smooth blend between one-step and full-episode
   advantage estimates, controlled by λ.
4. **PPO (Proximal Policy Optimisation):** take several gradient steps on each batch, but *clip*
   the update so the new policy cannot move too far from the one that collected the data. Stable,
   simple, and massively parallel. The duck is trained with PPO via `rsl_rl`.

**Do:** [`exercises/ex05_ppo_from_scratch.py`](exercises/ex05_ppo_from_scratch.py). It is all
four steps in about 200 lines, with comments marking each one. Train it, then do every "Your turn"
item. **This is the single most important exercise in the course.**

**Learn from (in this order):**
1. OpenAI *Spinning Up in Deep RL*: "Key Concepts", "Kinds of RL Algorithms", "Intro to Policy
   Optimization", then the PPO page. Free, and written for exactly your situation.
2. Hugging Face *Deep RL Course*, units 1–4 and 8 (PPO). Hands-on.
3. David Silver's *RL Course* (UCL, YouTube), lectures 1–7, for the theory.
4. Sutton & Barto, *Reinforcement Learning: An Introduction* (free PDF). The reference book;
   dip in, do not read it cover to cover.
5. The PPO paper (Schulman et al., 2017) and *The 37 Implementation Details of PPO* (ICLR blog)
   once ex05 makes sense.

## 4.3 Why legged robots train with thousands of copies

PPO needs a lot of experience. A walking policy sees **billions** of simulation steps. GPU
simulators (MuJoCo Warp, Isaac) step thousands of robots in parallel: `microduck_rl` runs
**4096** ducks at once, and a usable gait takes about 1–2 hours. Read Rudin et al., *Learning to
Walk in Minutes Using Massively Parallel Deep RL* (2021). It is where `rsl_rl` and this style of
training come from.

## 4.4 Sim2real: the hard part

A policy that walks in simulation usually falls over on a real robot, because the simulator is
wrong in many small ways. The tools that close the gap, all used by `microduck_rl`:

| Technique | What it does | Microduck example |
|---|---|---|
| **Accurate actuator model** | simulate the servo, not an ideal motor | the BAM model of the XL330: voltage, back-EMF, friction |
| **Domain randomisation** | randomise physics per episode so the policy works across a range | battery voltage, voltage sag, friction, command delay |
| **Model the latency** | the real bus is late; train with that lateness | targets reach the servo 15–30 ms late in sim |
| **Model the slop** | real gears have backlash | the `-Backlash-` task variants (±1°) |
| **Observation noise** | real sensors are noisy | IMU randomisation |
| **Same pipeline both sides** | identical observation layout, filter, scale and rate | the 61/14 contract; alpha 0.7; 50 Hz |

Exercise 5 has a miniature version: train with and without randomisation, then test on
randomised physics.

**Learn from:** Tobin et al., *Domain Randomization* (2017); Hwangbo et al., *Learning Agile and
Dynamic Motor Skills for Legged Robots* (2019, actuator networks); Rhoban's BAM papers and
repository (the actuator model the duck uses).

## Checkpoint

- [ ] Explain advantage, GAE λ, PPO clipping and entropy bonus to a friend, without notes
- [ ] ex05 reaches 100% survival, and you can explain why removing the termination penalty changes learning
- [ ] Why is the critic not exported to the robot?
- [ ] Name four sim2real techniques and where microduck uses each

Next: [Stage 5 — Train a duck policy](05-training.md)
