"""Exercise 1 — From an IMU quaternion to "projected gravity".

Stage: 01-foundations / 02-the-robot

The policy never sees roll/pitch angles. It sees gravity expressed in the trunk's
own frame: a unit vector that is [0, 0, -1] when the duck is upright and swings
toward x or y as it tilts. That is observation slots 3..6.

The real code is `duck-control/src/imu.rs`, `SflpDecoder::decode`:

    let gravity = normalise(rotate_inverse(self.last_quat, [0.0, 0.0, -1.0]));

Run:  python3 ex01_gravity.py
"""

import math

import numpy as np


def quat_mul(a, b):
    """Hamilton product of two quaternions in (w, x, y, z) order."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_conj(q):
    w, x, y, z = q
    return np.array([w, -x, -y, -z])


def rotate(q, v):
    """Rotate vector v from body frame to world frame: q * v * q^-1."""
    p = np.array([0.0, *v])
    return quat_mul(quat_mul(q, p), quat_conj(q))[1:]


def rotate_inverse(q, v):
    """Rotate vector v from world frame into body frame: q^-1 * v * q."""
    p = np.array([0.0, *v])
    return quat_mul(quat_mul(quat_conj(q), p), q)[1:]


def quat_from_axis_angle(axis, angle_rad):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    s = math.sin(angle_rad / 2)
    return np.array([math.cos(angle_rad / 2), *(axis * s)])


def projected_gravity(q):
    g = rotate_inverse(q, [0.0, 0.0, -1.0])
    return g / np.linalg.norm(g)


def main():
    cases = [
        ("upright", quat_from_axis_angle([0, 0, 1], 0.0)),
        ("pitched 20 deg (about y)", quat_from_axis_angle([0, 1, 0], math.radians(20))),
        ("rolled 30 deg (about x)", quat_from_axis_angle([1, 0, 0], math.radians(30))),
        ("spun 90 deg in yaw", quat_from_axis_angle([0, 0, 1], math.radians(90))),
        ("lying on its back", quat_from_axis_angle([0, 1, 0], math.radians(180))),
    ]
    print(f"{'orientation':28s} projected gravity (x, y, z)")
    for name, q in cases:
        g = projected_gravity(q)
        print(f"{name:28s} [{g[0]:+.3f}, {g[1]:+.3f}, {g[2]:+.3f}]")

    # The fall detector in duck-control/src/safety.rs uses exactly this vector:
    # when gravity's z component is no longer strongly negative, the trunk is tilted.
    print()
    print("Notice: yaw does not change projected gravity at all. Why is that a")
    print("good thing for a walking policy? (Hint: the duck should walk the same")
    print("way whichever direction of the room it faces.)")

    # --- Your turn -------------------------------------------------------
    # 1. Find the tilt angle at which g_z crosses -0.5. What angle is that?
    # 2. Open duck-control/src/safety.rs, find `fall_gravity_z`, and compare.
    # 3. Rotate the duck 90 deg in yaw *then* pitch 20 deg (quat_mul the two).
    #    Does the order matter? Try it both ways.


if __name__ == "__main__":
    main()
