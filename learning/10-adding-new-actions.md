# Stage 10 — Adding new actions to the duck

"A new action" can mean four different things on this robot, and they differ a lot in effort.
Pick the right one first.

| Path | What it is | Moves | Effort | Code changes |
|---|---|---|---|---|
| **A. Emotion** | a scripted animation: keyframes + a sound | head, beak, body lean/crouch (the policy keeps balance) | minutes | none: two files |
| **B. Learned skill** | a new neural policy trained in simulation (a bow, a dance, a kick) | **everything**, legs included | days | none in this repo; a new task in `microduck_rl` |
| **C. Trigger it** | put any action on a pad button, or call it from your own program | — | minutes | none |
| **D. Built-in skill** | a new move that the daemon must *drive* over time (like the ground pick) | everything | weeks | Rust, in `robotd` |

**Rule of thumb:** if it only needs the head and body language, use **A**. If the legs must do
something new, use **B**. Use **D** only when B genuinely cannot express it. That is rare.

All of them end up the same way: a **name** the robot answers to. `robotctl robot do <name>`
runs it, and `robotctl pad bind <button> <name>` puts it on a button. The daemon looks a name up
in this order (`queue_skill` in `robotd/src/main.rs`): built-ins (`ground_pick`, `sit_toggle`),
then policy skills, then emotions.

```text
                         robot.do "<name>"
                                │
           ┌────────────────────┼─────────────────────┐
           ▼                    ▼                     ▼
   built-in (D)          policy skill (B)        emotion (A)
   ground_pick,          [[policy.skill]]        emotions/<name>.json
   sit_toggle            → its own ONNX           → head/body/mouth commands
           │             runs instead of walk     fed to the walk/stand policy
           └────────────────────┼─────────────────────┘
                                ▼
                    safety.apply → servos   (always)
```

---

## Path A — A new emotion (start here)

An emotion drives the **commands** (head angles, body pose, beak) while the normal policy keeps
the duck balanced. It goes through the same policy and the same safety layer as a stick on the
gamepad (`robotd/src/emotion.rs`). That makes it safe, and it needs no training.

### A1. Generate one

```bash
cd learning/exercises
python3 ex06_make_emotion.py        # writes my_emotions/wiggle.json + wiggle.wav
```

Open [`exercises/ex06_make_emotion.py`](exercises/ex06_make_emotion.py) and edit the `keyframe(t)`
function to design your own.

### A2. The format

```json
{"keyframes": [
  {"t": 0.0, "neck": 0.0, "head_pitch": 0.0, "head_yaw": 0.0, "head_roll": 0.0,
   "body_pitch": 0.0, "body_z": 0.0, "mouth": 0.0, "skill": null},
  {"t": 0.1, "...": "..."}
]}
```

| Field | Unit | Meaning |
|---|---|---|
| `t` | seconds | time of this keyframe; the emotion ends at the last one |
| `neck`, `head_pitch`, `head_yaw`, `head_roll` | radians | the head command; `head_pitch` > 0 is beak down |
| `body_pitch`, `body_z` | rad, metres | lean and crouch; stay inside **pitch ±0.26, z −0.025…+0.010** (the trained range) |
| `mouth` | 0…1 | beak closed to fully open |
| `skill` | `null` or `"sit"` | `"sit"` sits the robot down at that keyframe |

Missing fields count as 0, and unknown fields are ignored. The `.wav` is optional, and any
normal PCM wav works (it is played with `aplay`). The shipped ones in `robotd/emotions/` are good
examples to study.

### A3. Try it in the simulator

```bash
cp learning/exercises/my_emotions/wiggle.* robotd/emotions/
scripts/duck-sim down && scripts/duck-sim       # emotions are read once, at startup
scripts/duck-sim ctl robot do wiggle
```

### A4. Put it on a robot

```bash
scp learning/exercises/my_emotions/wiggle.* microduck@<robot>:/tmp/
ssh microduck@<robot>
sudo mkdir -p /var/lib/robot/emotions && sudo cp /tmp/wiggle.* /var/lib/robot/emotions/
sudo systemctl restart robotd
robotctl robot do wiggle
sudo robotctl pad bind x wiggle                 # X ships empty: the place for your own
```

A file in `/var/lib/robot/emotions/` with a shipped name (e.g. `sad`) replaces the shipped one.

---

## Path B — A new learned skill (a policy)

This is how the kicks, the roulade and the community "polite bow" were made. **No Rust is
needed:** an *episodic* policy (one that runs for a fixed time and returns itself to a safe pose)
on an all-zero command becomes a skill the robot answers to by name.

### B1. Design it on paper first

Answer these before writing code. They become the manifest fields
([`docs/policy-manifest.md`](../docs/policy-manifest.md)):

| Question | Manifest field | Example: a bow |
|---|---|---|
| Who ends it? | `kind` | `episodic`: it stands back up by itself |
| How long does it run? | `duration_s` | `4.0` |
| Which pose does it start from? | `entry_pose` | `standing` (or `seated`) |
| What command is it fed? | `command.encoding` | `constant`, all zeros: being selected *is* the trigger |
| Repeat while the button is held? | `chain` | `false` |

What success looks like, in measurable terms (this becomes your reward): "the trunk pitches
forward ~30° by 1.5 s, both feet stay on the ground, upright again by 3.5 s, still at the end."

### B2. Create the task in `microduck_rl`

The training repo registers each task with mjlab. A new task is one config file plus one
registration. Start by **copying the closest existing episodic task**: for a trick from standing,
`src/mjlab_microduck/tasks/microduck_roulade_env_cfg.py` (or `microduck_ball_kick_env_cfg.py`).

```text
microduck_rl/src/mjlab_microduck/tasks/
  microduck_bow_env_cfg.py     ← new: copy of the roulade cfg, renamed and edited
  mdp.py                       ← add your new reward functions here, in a "bow" section
  __init__.py                  ← register the new task
```

**The config file.** The roulade's structure is: start from mjlab's velocity template, swap the
robot, set the episode length, then delete the walking rewards and add the skill's own. A
sketch of the parts you edit (names follow the roulade file; **check them against the current
code**, which wins over this page):

```python
# microduck_bow_env_cfg.py  (sketch — adapt from microduck_roulade_env_cfg.py)
EPISODE_LENGTH_S = 4.0                    # = duration_s in the manifest
ENABLE_MASS_INERTIA_RANDOMIZATION = True  # keep the DR switches the template has on
# ... other ENABLE_* flags copied from the template ...

def make_microduck_bow_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
    cfg = make_velocity_env_cfg()
    cfg.scene.entities = {"robot": MICRODUCK_ROBOT_CFG}   # whichever robot cfg your template uses
    cfg.episode_length_s = EPISODE_LENGTH_S

    # Not a walking task: remove the walking rewards the template brings.
    for name in ["track_linear_velocity", "track_angular_velocity", "air_time",
                 "foot_clearance", "foot_swing_height", "foot_slip"]:
        cfg.rewards.pop(name, None)

    # The task: follow a pitch-vs-time profile, keep both feet down, end upright.
    cfg.rewards["bow_pitch_profile"] = RewardTermCfg(
        func=microduck_mdp.bow_pitch_profile, weight=4.0,
        params={"peak_rad": 0.5, "down_s": 1.5, "up_s": 3.5})
    cfg.rewards["bow_feet_planted"] = RewardTermCfg(
        func=microduck_mdp.bow_feet_planted, weight=1.0, params={})
    cfg.rewards["action_rate_l2"] = RewardTermCfg(
        func=..., weight=-0.1)            # copy the term from the template: smoothness
    return cfg

MicroduckBowRlCfg = RslRlOnPolicyRunnerCfg(...)   # copy the roulade's; set experiment_name="microduck_bow"
```

**The reward functions** go in `mdp.py`. Each takes the environment and returns one number per
simulated duck (a tensor of shape `[num_envs]`). Copy the way an existing function reads the
robot's state (trunk orientation, foot contacts, episode time) rather than guessing the API:

```python
# mdp.py — bow section (sketch: use the state-access pattern of the existing functions)
def bow_pitch_profile(env, peak_rad, down_s, up_s):
    t = <episode time per env>                              # seconds since reset
    target = <smooth curve: 0 → peak_rad by down_s → 0 by up_s>
    pitch = <trunk pitch per env>
    return torch.exp(-((pitch - target) / 0.1) ** 2)        # 1 when on profile, → 0 when off
```

**Register it** in `tasks/__init__.py`, next to the others:

```python
from .microduck_bow_env_cfg import make_microduck_bow_env_cfg, MicroduckBowRlCfg

register_mjlab_task(
    task_id="Mjlab-Bow-Flat-MicroDuck",
    env_cfg=make_microduck_bow_env_cfg(),
    play_env_cfg=make_microduck_bow_env_cfg(play=True),
    rl_cfg=MicroduckBowRlCfg,
    runner_cls=MicroduckOnPolicyRunner,
)
```

**Must not change:** the actor's observation stays the shared **61-D layout**, with the head and
body command blocks zero-padded, as the roulade does. The robot refuses anything else.

**Reward rules from `microduck_rl`'s AGENTS.md** (read the whole section there):
- Penalties from `mdp.py` that already return ≤ 0 take a **positive** weight; mjlab's base cost
  functions take a negative one. Check that every `Episode_Reward/<penalty>` is ≤ 0 in wandb.
- No "jackpot" rewards; never gate a positive reward on a bad state.
- Add smoothness penalties late, by curriculum, not from step one.
- Check a target pose is a **stable equilibrium in sim** (hold it 3 s) before training toward it.

### B3. Train, watch, export, check

```bash
uv run train Mjlab-Bow-Flat-MicroDuck --env.scene.num-envs 64 --agent.max_iterations 5   # smoke test
uv run train Mjlab-Bow-Flat-MicroDuck --env.scene.num-envs 4096                          # ~1000 iterations for a simple trick
uv run play  Mjlab-Bow-Flat-MicroDuck --wandb-run-path <entity/project/run_id>
uv run scripts/export.py Mjlab-Bow-Flat-MicroDuck --wandb-run-path <entity/project/run_id>
```

Then check the ONNX with `validate_like_robotd` from
[`exercises/ex04_onnx_policy.py`](exercises/ex04_onnx_policy.py) (`obs [1,61] → actions [1,14]`).

If it doesn't learn: watch each reward term separately in wandb. The term that never rises is
usually the problem. Make the task reward denser (partial credit for getting closer) before
adding more terms.

### B4. Try it on the simulated duck

`robotctl policy add` accepts **a file path or a Hub repo**:

```bash
scripts/duck-sim
scripts/duck-sim ctl policy add bow /absolute/path/to/policy.onnx --hold 4
scripts/duck-sim ctl robot do bow
scripts/duck-sim ctl policy list          # your skill appears in the SKILL table
```

The robot must be **driving** for a skill to run (Start on the pad, or the policy enabled);
otherwise the request is refused and says so.

### B5. Put it on a robot

```bash
scp policy.onnx microduck@<robot>:/tmp/bow.onnx
ssh microduck@<robot>
sudo mkdir -p /var/lib/robot/policies && sudo cp /tmp/bow.onnx /var/lib/robot/policies/
sudo robotctl policy add bow /var/lib/robot/policies/bow.onnx --hold 4
robotctl robot do bow                     # first time: on a stand, or held!
sudo robotctl pad bind x bow
```

Useful options of `policy add`: `--hold <s>` (how long it runs), `--entry-pose seated`,
`--command a,b,c` (the twist it is fed, if it was trained on a non-zero one).
`sudo robotctl policy remove bow` takes it out again.

### B6. Share it

```bash
uv run publish --onnx policy.onnx --repo <you>/microduck-bow --kind episodic --duration-s 4.0
```

This creates a Hugging Face repo with `policy.onnx`, a `manifest.json` and a README. Add a
`media/preview.mp4` clip and anyone can install it with
`sudo robotctl policy add bow <you>/microduck-bow`.

---

## Path C — Triggering an action

**A pad button.** `a, b, x, y, lb, rb` are bindable. X ships empty and re-sends while held,
which suits chaining skills:

```bash
robotctl pad bindings
sudo robotctl pad bind x bow
sudo robotctl pad reset x
```

**From your own program.** Every client speaks JSON-RPC 2.0, one JSON object per line (NDJSON),
on robotd's Unix socket `/run/robotd.sock`. From a laptop, forward it over ssh first:
`ssh -L /tmp/robotd.sock:/run/robotd.sock microduck@<robot>`.

```python
import json, socket

s = socket.socket(socket.AF_UNIX)
s.connect("/tmp/robotd.sock")                 # or /run/robotd.sock on the robot
s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1,
                       "method": "robot.do", "params": {"skill": "bow"}}) + "\n").encode())
print(s.makefile().readline())                # the answer: queued, or refused with the reason
```

The request format is defined in `duck-ipc-proto/src/lib.rs` (`DoParams { skill }`). An unknown
name is refused with the list of names the robot does know. If the socket refuses you, check its
permissions (robotd authorises clients by their Unix user).

---

## Path D — A new built-in skill (Rust, advanced)

Needed only when the daemon itself must **drive the policy's command over time**, like the
ground pick (it feeds a phase `[cos 2πφ, sin 2πφ, 0]`) or sit↔stand (a posture flag). A policy
that just runs on a fixed command is Path B, with no Rust.

Learn the plumbing by following an existing built-in end to end:

```bash
grep -rn "ground_pick\|GroundPick" robotd/src robotd-params/src duck-ipc-proto/src | less
```

| Layer | File | What you add |
|---|---|---|
| Config: where its ONNX is, its timings | `robotd-params/src/lib.rs` | a slot and its tunables, with defaults and validation |
| The request | `robotd/src/intents.rs` | a `request_…` the loop picks up next tick |
| The name | `robotd/src/main.rs` | `do_names` and `queue_skill`, so `robot.do` and the pad know it |
| The behaviour | `robotd/src/control.rs` | a `Net` variant, its place in the priority chain, the command it is fed each tick, its window/phase |
| The wire contract | `duck-ipc-proto/src/lib.rs` | only if clients need new fields; bump `API_VERSION` |
| Docs | `docs/design/robotd-design.md` §2.3, `docs/robot/cheatsheet.md` | the doc that owns the mechanism |

Rules from [`robotd-design.md`](../docs/design/robotd-design.md) §2.3 your skill must respect:
- **One move at a time.** It is refused while another move is in flight.
- **Only from its entry pose** (`control::pose_blocks`).
- Validate the ONNX **at load**, never mid-stride.
- Targets still go through `safety.apply`. You cannot and should not bypass it.

Test it with `FakeIo` (`cargo test -p robotd`), then in the simulator, then on a stand.

---

## Safety checklist for any new action

- [ ] Tried in the simulator first (`scripts/duck-sim`)
- [ ] First run on hardware with the duck **on a stand or held**
- [ ] Battery charged (weak battery = weak servos = a different robot from training)
- [ ] You know the stop: Start toggles the policy; held Select cuts torque
- [ ] Body pose values stay in the trained range (emotions)
- [ ] The skill starts from the pose it was trained in (`entry_pose`)

## Checkpoint

- [ ] Made and played your own emotion, in sim and (if you have one) on the robot
- [ ] Explain why an emotion cannot move the legs directly, but a skill can
- [ ] Added a skill from a local `.onnx` with `policy add` and bound it to X
- [ ] Sketched the reward terms for a skill of your own design
