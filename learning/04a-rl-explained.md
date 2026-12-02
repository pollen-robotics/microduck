# How reinforcement learning works — a beginner's explanation

Read this before [Stage 4](04-reinforcement-learning.md). It builds reinforcement learning (RL) up
one idea at a time, and each idea points at the line of
[`exercises/ex05_ppo_from_scratch.py`](exercises/ex05_ppo_from_scratch.py) where it happens, so you
can read the theory and then see it working.

---

## 1. The idea in one sentence

**An agent tries actions, gets a score, and slowly changes its behaviour to get higher scores.**

Think of teaching a dog a trick. You can't explain "sit" in words. You wait until it does something
close, give it a treat, and over many tries it works out what earns treats.

Nobody tells the duck how to walk either. It wiggles its 14 joints at random in simulation, gets a
score for how well it moved, and after millions of tries it walks.

## 2. The loop

```text
   ┌─────────── observation: what I see right now ───────────┐
   │                                                          ▼
ENVIRONMENT                                          AGENT (the "policy")
(the world / simulator)                                      │
   ▲                                                          │
   └──── action: what I do  ◄─────────────────────────────────┘
         + reward: one number, "how good was that?"
```

The loop repeats every step (every 20 ms for the duck):

1. **Observe.** The duck sees 61 numbers: tilt, joint angles, speeds, the command.
2. **Act.** It outputs 14 numbers: where each joint should move.
3. **Reward.** The simulator scores that step.
4. Repeat until the duck falls or time runs out. That run is one **episode**.

In ex05 the world is a pendulum (a stick balanced on a motor, like the duck's body balanced over
its ankle):

- Observation: its angle and speed.
- Action: a motor torque.
- Reward ([lines 69–72](exercises/ex05_ppo_from_scratch.py#L69-L72)):

```python
upright = np.cos(self.theta)                              # +1 when perfectly upright
reward = upright - 0.01 * omega**2 - 0.001 * torque**2    # small penalties: don't spin, don't waste effort
reward = np.where(fell, -1.0, reward)                     # falling is bad
```

**The reward is the only thing you design.** You never write "push left when tilting right". You
say what's good, and the agent works out how to get there. Most of the craft in RL is designing
good rewards.

## 3. The goal: total reward, not reward right now

The agent doesn't maximise the next reward. It maximises the sum of all future rewards, called the
**return**:

```text
return = r₀ + γ·r₁ + γ²·r₂ + γ³·r₃ + …       (γ = 0.99)
```

γ (gamma) makes rewards far in the future count a bit less. Looking ahead is what lets a duck learn
that leaning slightly now (a tiny cost) leads to a smooth step later (a big gain). A greedy agent
would never learn to walk, because every step forward starts with a small controlled fall.

## 4. The policy: the agent's brain

The **policy** is a neural network: observation in, action out. For the duck it's 61 numbers in
and 14 out. That network is what gets saved to `policy.onnx` and runs on the robot.

The trick: during training the policy doesn't output one fixed action. It outputs a **range of
likely actions** (a bell curve with a mean and a spread), and the agent picks one at random from it
([line 86](exercises/ex05_ppo_from_scratch.py#L86)):

```python
def dist(self, obs):
    return Normal(self.actor(obs), self.log_std.exp())   # mean from the network, plus a learned spread
```

The randomness is **exploration**. If the agent always did the same thing, it would never find
anything better. Early on the spread is wide (lots of experimenting); as it learns, the spread
shrinks. You can watch this in ex05's printout: `std 0.599 → 0.129`. On the real robot only the
mean is used, so the duck doesn't move randomly.

## 5. Learning: do more of what worked

The basic rule (called **policy gradient**):

> If an action led to a better result than usual, **make it more likely**. If worse, make it less
> likely.

Concretely: nudge the network's weights so that good actions get a higher probability next time in
that situation. That's ordinary gradient descent, the same thing you'd use to train an image
classifier, except the "label" is "that worked out well".

## 6. "Better than usual": the critic and the advantage

Was a return of +50 good? You can't tell without knowing what to expect. If the pendulum started
nearly upright, +50 might be poor; if it started badly tilted, +50 might be great.

So we train a **second network**, the **critic** (the value function V), which predicts: "from
this situation, how much total reward do I usually get?"

Then we can measure how much better an action did than expected. That's the **advantage**:

```text
advantage = what actually happened − what the critic expected
```

- Positive advantage: better than expected, so do it more.
- Negative advantage: worse, so do it less.

That pair is the **actor-critic** setup: the actor decides, and the critic judges. In ex05 both are
in `ActorCritic` ([line 79](exercises/ex05_ppo_from_scratch.py#L79)). Only the actor goes to the
robot; the critic is a training aid, so it's thrown away after training.

The advantage is computed one step at a time ([line 140](exercises/ex05_ppo_from_scratch.py#L140)):

```python
delta = rew[t] + gamma * next_v - val[t]
#       └ reward I got + what I expect next ┘ − what I expected before
```

Mixing these one-step "surprises" across many steps is called **GAE** (Generalised Advantage
Estimation). It's just a smoother, less noisy estimate of the same quantity.

## 7. PPO: learning without wrecking yourself

Plain policy gradient has one big problem: **one bad update can destroy the policy.** If the agent
gets lucky once and jumps too hard toward that action, it can forget everything and never recover.

**PPO** (Proximal Policy Optimisation, the method used to train the duck) adds a safety limit:
**don't change the policy by more than about 20% per update**
([lines 154–155](exercises/ex05_ppo_from_scratch.py#L154-L155)):

```python
ratio = new_probability / old_probability                 # how much has this action's likelihood changed?
surr  = min(ratio * adv, clamp(ratio, 0.8, 1.2) * adv)    # stop pushing once it's moved 20%
```

That "clipping" is the whole idea of PPO. It makes training slow and steady instead of fast and
fragile. Because updates are kept small, it's also safe to reuse each batch of experience several
times, which makes learning more efficient.

## 8. One training cycle

Every iteration of ex05, and every iteration of the duck's real training, does three things. They
are labelled in the code:

```text
1. COLLECT  (line 113)  Run the current policy in many copies of the world at once.
                        Record observation, action, reward at every step.
2. JUDGE    (line 131)  Use the critic to compute each action's advantage.
3. IMPROVE  (line 145)  Several rounds of PPO updates on the actor;
                        also train the critic to predict better.
```

Then repeat about 150 times for ex05, and thousands of times for the duck.

**Why many copies of the world at once?** RL needs huge amounts of experience. ex05 runs 64
pendulums in parallel; the duck's training runs **4096 ducks** in parallel on a GPU, which is why a
walking gait takes about 1–2 hours instead of weeks.

## 9. From simulation to the real world

A policy can learn to exploit tiny quirks of the simulator that don't exist in reality, and then
fall over on the real robot. The main fix is **domain randomisation**: give every episode slightly
different physics ([lines 55–56](exercises/ex05_ppo_from_scratch.py#L55-L56)):

```python
self.mass[mask]     = RNG.uniform(0.7, 1.3, k)   # a heavier or lighter pendulum
self.strength[mask] = RNG.uniform(0.7, 1.3, k)   # a weaker or stronger motor
```

The policy can't rely on one exact world, so it learns something robust enough to cope with any of
them, and the real robot is just one more variation. The duck's training randomises battery
voltage, friction and motor delay in the same way.

---

## How to learn it: do these in order

1. **Run it and watch it learn.** `python3 exercises/ex05_ppo_from_scratch.py`. Watch survival
   climb from about 20% to 100%.
2. **Break it on purpose.** Each change teaches one concept:
   - Delete the termination penalty (line 72): does learning get slower?
   - Set `gamma=0.5`: the agent becomes short-sighted. What happens?
   - Set `clip=10` (effectively no PPO safety limit): does training become unstable?
   - Set `randomise=False`, train, then test on randomised physics: that's the sim-to-real gap.
3. **Read OpenAI's [Spinning Up](https://spinningup.openai.com/en/latest/spinningup/rl_intro.html)**,
   parts 1–3. It's free and written for beginners, and it makes far more sense once you've seen the
   code.
4. **Do the [Hugging Face Deep RL Course](https://huggingface.co/learn/deep-rl-course)**, units 1–4
   and 8 (PPO). It's hands-on, with notebooks.
5. **Then go on to [Stage 4](04-reinforcement-learning.md) and [Stage 5](05-training.md)** and
   train the real duck.

## Self-check

If you can answer these in your own words, you've got the core:

1. Why does the policy act randomly during training but not on the robot?
2. What's the difference between the reward and the return?
3. What does the critic do, and why isn't it put on the robot?
4. What problem does PPO's clipping solve?

Write your answers in `learning/notes/` and come back to them after Stage 5. You'll be surprised
how much they change.

## Glossary

| Term | Plain meaning |
|---|---|
| Agent | the learner; for the duck, the neural network controller |
| Environment | the world it acts in; the simulator during training |
| Observation | what the agent sees each step (61 numbers for the duck) |
| Action | what it does each step (14 joint offsets) |
| Reward | one number per step saying how good that step was |
| Episode | one try, from reset until falling or timeout |
| Return | the total (discounted) reward of an episode from some point on |
| γ (gamma) | how much future reward counts; 0.99 means "look far ahead" |
| Policy (actor) | the network that picks actions; it becomes `policy.onnx` |
| Value function (critic) | the network that predicts expected return; training only |
| Advantage | how much better an action did than the critic expected |
| GAE | a smoothed way of estimating the advantage |
| Exploration | trying random variations to discover better actions |
| PPO | policy-gradient training with a limit on how far each update moves |
| Domain randomisation | varying the simulator's physics so the policy works on the real robot |
