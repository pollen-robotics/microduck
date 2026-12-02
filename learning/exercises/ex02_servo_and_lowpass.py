"""Exercise 2 — A servo, a 50 Hz loop, and the low-pass filter.

Stage: 03-control

The policy does not output torques. It outputs 14 numbers once every 20 ms; the
loop turns them into joint *position targets*, and each Dynamixel servo runs its
own fast PD loop to chase its target. Between the two sits a first-order low-pass
filter (`robotd/src/control.rs`):

    target = DEFAULT_POSITION + action_scale * action        # action_scale 0.9 walking
    target = alpha * target + (1 - alpha) * previous_target  # legs 0.7, head 0.5

This script simulates ONE joint: a small inertia driven by a PD servo at 1 kHz,
fed by a noisy 50 Hz "policy". Compare what different alphas do.

Run:  python3 ex02_servo_and_lowpass.py
"""

import numpy as np

PHYSICS_HZ = 1000
POLICY_HZ = 50
SUBSTEPS = PHYSICS_HZ // POLICY_HZ
DT = 1.0 / PHYSICS_HZ

INERTIA = 2e-4      # kg m^2 — a leg segment, roughly
KP = 0.6            # N m / rad — servo stiffness
KD = 0.01           # N m s / rad — servo damping
MAX_TORQUE = 0.5    # N m — an XL330 is weak; torque saturates


def simulate(alpha, seconds=2.0, seed=0):
    rng = np.random.default_rng(seed)
    q, qd = 0.0, 0.0
    previous_target = 0.0
    log_t, log_q, log_target = [], [], []
    steps = int(seconds * POLICY_HZ)
    for k in range(steps):
        t = k / POLICY_HZ
        # The "policy": a 1.5 Hz stepping motion plus noise, like a raw network output.
        desired = 0.4 * np.sign(np.sin(2 * np.pi * 1.5 * t)) + 0.08 * rng.standard_normal()
        target = alpha * desired + (1 - alpha) * previous_target
        previous_target = target
        for _ in range(SUBSTEPS):
            torque = np.clip(KP * (target - q) - KD * qd, -MAX_TORQUE, MAX_TORQUE)
            qd += torque / INERTIA * DT
            q += qd * DT
        log_t.append(t)
        log_q.append(q)
        log_target.append(desired)
    return np.array(log_t), np.array(log_q), np.array(log_target)


def main():
    print(f"{'alpha':>6s} {'tracking err (rad)':>20s} {'jerk (rad/s^2 rms)':>20s}")
    results = {}
    for alpha in [1.0, 0.7, 0.5, 0.2]:
        t, q, desired = simulate(alpha)
        err = np.sqrt(np.mean((q - desired) ** 2))
        vel = np.diff(q) * POLICY_HZ
        jerk = np.sqrt(np.mean((np.diff(vel) * POLICY_HZ) ** 2))
        results[alpha] = (t, q, desired)
        print(f"{alpha:6.1f} {err:20.4f} {jerk:20.1f}")

    print()
    print("Lower alpha = smoother joint (less jerk) but more lag (more error).")
    print("The shipped value is 0.7 for legs because the policies were TRAINED")
    print("with that filter in the loop. Change it on the robot and the policy")
    print("is acting in a world it has never seen — see docs/design/robotd-design.md §2.3.")

    try:
        import matplotlib

        matplotlib.use("Agg")  # write a PNG, never open a window
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(9, 4))
        t, _, desired = results[1.0]
        ax.step(t, desired, where="post", color="0.7", label="raw policy output")
        for alpha, (t, q, _) in results.items():
            ax.plot(t, q, label=f"joint, alpha={alpha}")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("joint angle (rad)")
        ax.legend()
        fig.tight_layout()
        fig.savefig("ex02_lowpass.png", dpi=120)
        print("\nSaved plot to ex02_lowpass.png")
    except ImportError:
        print("\n(pip install matplotlib to get a plot)")

    # --- Your turn -------------------------------------------------------
    # 1. Halve KP. What happens to tracking error? This is roughly what a low
    #    battery does — robotd scales actions with voltage for this reason.
    # 2. Add a 20 ms command delay (apply target one policy step late).
    #    microduck_rl trains with a 15-30 ms delay. Why must training include it?
    # 3. Lower MAX_TORQUE to 0.2. When does saturation dominate?


if __name__ == "__main__":
    main()
