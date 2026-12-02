"""Exercise 3 — Build the 61-float observation exactly like robotd does.

Stage: 06-codebase-tour

This is a line-by-line Python mirror of `Observation::build` and
`Observation::scatter_action` in `duck-control/src/obs.rs`. The comments in that
file call it "the highest-risk code in the crate": a wrong index does not crash,
it gives you a duck that falls over for no visible reason.

Run:  python3 ex03_observation.py
"""

import numpy as np

# duck-ipc-proto/src/lib.rs — JOINT_NAMES (the wire order)
JOINT_NAMES = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
]
NUM_JOINTS = 15
MOUTH_INDEX = 9          # duck-control/src/model.rs — no policy controls the mouth
OBS_LEN = 61
ACTION_LEN = 14

# duck-control/src/model.rs — DEFAULT_POSITION (must equal HOME_FRAME in training)
DEFAULT_POSITION = np.array([
    0.0, -0.0873, -0.4579, -0.0049, 0.4530,
    0.3491, 0.3491, 0.0, 0.0, 0.0,
    0.0, 0.0873, 0.4579, 0.0049, -0.4530,
])

ACTION_SCALE = 0.9       # robotd-params: walking default


def policy_joints(values):
    """Drop the mouth: 15 -> 14, in order."""
    return np.delete(np.asarray(values), MOUTH_INDEX)


def scatter_action(action):
    """14 policy outputs -> 15 joint slots, mouth left at 0."""
    return np.insert(np.asarray(action, dtype=float), MOUTH_INDEX, 0.0)


def build_observation(gyro, gravity, joint_pos, joint_vel, last_action,
                      twist=(0, 0, 0), head=(0, 0, 0, 0), body_z_roll_pitch=(0, 0, 0)):
    obs = np.concatenate([
        gyro,                                                  # 0..3
        gravity,                                               # 3..6
        policy_joints(joint_pos) - policy_joints(DEFAULT_POSITION),  # 6..20
        policy_joints(joint_vel),                              # 20..34
        last_action,                                           # 34..48
        twist,                                                 # 48..51  vx, vy, vyaw
        head,                                                  # 51..55  neck_pitch, head_pitch, head_yaw, head_roll
        [0.0, 0.0],                                            # 55..57  body x, y (unbound)
        body_z_roll_pitch,                                     # 57..60  z, ROLL, PITCH (in that order!)
        [0.0],                                                 # 60      body yaw (unbound)
    ]).astype(np.float32)
    assert obs.shape == (OBS_LEN,), obs.shape
    return obs


def main():
    rng = np.random.default_rng(1)

    # A duck standing at home pose, slightly wobbling, asked to walk forward at 0.15 m/s.
    joint_pos = DEFAULT_POSITION + 0.02 * rng.standard_normal(NUM_JOINTS)
    joint_vel = 0.1 * rng.standard_normal(NUM_JOINTS)
    last_action = np.zeros(ACTION_LEN, dtype=np.float32)
    obs = build_observation(
        gyro=[0.01, -0.02, 0.0],
        gravity=[0.0, 0.0, -1.0],
        joint_pos=joint_pos,
        joint_vel=joint_vel,
        last_action=last_action,
        twist=[0.15, 0.0, 0.0],
    )

    print("index  block              value")
    labels = (["gyro"] * 3 + ["gravity"] * 3 + ["joint_pos-home"] * 14 +
              ["joint_vel"] * 14 + ["last_action"] * 14 + ["command"] * 13)
    for i, (label, v) in enumerate(zip(labels, obs)):
        print(f"{i:5d}  {label:17s} {v:+.4f}")

    # Pretend the network answered with these 14 numbers:
    action = rng.uniform(-0.3, 0.3, ACTION_LEN).astype(np.float32)
    targets = DEFAULT_POSITION + ACTION_SCALE * scatter_action(action)
    print("\njoint             target (rad)")
    for name, tgt in zip(JOINT_NAMES, targets):
        print(f"{name:17s} {tgt:+.4f}")

    # --- Your turn -------------------------------------------------------
    # 1. Introduce the classic bug: forget to skip the mouth in scatter_action
    #    (use np.append instead of np.insert). Which joints get the wrong value?
    # 2. Swap roll and pitch in the body block. Read the warning in
    #    duck-control/src/obs.rs about exactly that mistake.
    # 3. Run `cargo test -p duck-control obs` and read the Rust tests that pin
    #    this layout. Write one more test of your own.


if __name__ == "__main__":
    main()
