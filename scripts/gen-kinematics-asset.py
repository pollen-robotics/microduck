#!/usr/bin/env python3
"""Strip the training MJCF to what `kinematics/` parses, and generate its FK fixture.

Rerun when the robot's model changes, from `microduck_rl`'s venv (it has `mujoco`):

    python scripts/gen-kinematics-asset.py \
        ~/Pollen/microduck_rl/src/mjlab_microduck/robot/microduck/robot_walk.xml \
        kinematics/assets/alpha/robot_walk.xml kinematics/tests/fixtures/fk_alpha.json dvt

A dev-machine tool, like `bake-duck-mesh.py`; nothing here runs on the board.

The stripped file is written from MuJoCo's *compiled* model, so every default class, frame and
orientation shorthand is already resolved into plain body/joint/site pos+quat. The fixture is
MuJoCo's own mj_kinematics on the full model: every site in the trunk frame, 64 random poses.
"""
import json, sys
import numpy as np
import mujoco

full, out_xml, out_fix, version = sys.argv[1:5]
m = mujoco.MjModel.from_xml_path(full)
f = lambda v: " ".join(repr(float(x)) for x in v)

def name(kind, i):
    return mujoco.mj_id2name(m, kind, i)

lines = ["<?xml version='1.0' encoding='utf-8'?>",
         f"<!-- Generated from the training MJCF ({version}) by stripping it to bodies, hinge joints, sites",
         "     and inertials, from MuJoCo's compiled model. Regenerate, do not edit. -->",
         '<mujoco model="microduck">', '  <compiler angle="radian" autolimits="true" />', "  <worldbody>"]

def body(b, depth):
    ind = "  " * depth
    lines.append(f'{ind}<body name="{name(mujoco.mjtObj.mjOBJ_BODY, b)}" pos="{f(m.body_pos[b])}" quat="{f(m.body_quat[b])}">')
    for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
        jn = name(mujoco.mjtObj.mjOBJ_JOINT, j)
        if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            lines.append(f'{ind}  <freejoint name="{jn}" />')
        elif m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
            assert np.allclose(m.jnt_pos[j], 0), f"{jn}: a hinge off its body origin is not supported"
            rng = f' range="{f(m.jnt_range[j])}"' if m.jnt_limited[j] else ""
            lines.append(f'{ind}  <joint axis="{f(m.jnt_axis[j])}" name="{jn}" type="hinge"{rng} />')
        else:
            raise SystemExit(f"{jn}: only hinge and free joints")
    lines.append(f'{ind}  <inertial pos="{f(m.body_ipos[b])}" quat="{f(m.body_iquat[b])}" mass="{float(m.body_mass[b])!r}" diaginertia="{f(m.body_inertia[b])}" />')
    for s in range(m.nsite):
        if m.site_bodyid[s] == b:
            lines.append(f'{ind}  <site group="3" name="{name(mujoco.mjtObj.mjOBJ_SITE, s)}" pos="{f(m.site_pos[s])}" quat="{f(m.site_quat[s])}" />')
    for c in range(m.nbody):
        if c != b and m.body_parentid[c] == b:
            body(c, depth + 1)
    lines.append(f"{ind}</body>")

for b in range(1, m.nbody):
    if m.body_parentid[b] == 0:
        body(b, 2)
lines += ["  </worldbody>", "</mujoco>", ""]
open(out_xml, "w").write("\n".join(lines))

# Fixture: hinge joints in MJCF order, random within their ranges, sites in the trunk frame.
hinges = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
jnames = [name(mujoco.mjtObj.mjOBJ_JOINT, j) for j in hinges]
snames = [name(mujoco.mjtObj.mjOBJ_SITE, s) for s in range(m.nsite)]
trunk = m.body("trunk_base").id
rng = np.random.default_rng(0)
d = mujoco.MjData(m)
samples = []
for _ in range(64):
    d.qpos[:] = m.qpos0
    joints = {}
    for j, n in zip(hinges, jnames):
        lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-np.pi, np.pi)
        a = float(rng.uniform(lo, hi))
        d.qpos[m.jnt_qposadr[j]] = a
        joints[n] = a
    mujoco.mj_kinematics(m, d)
    Rt, pt = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
    sites = {}
    for s, n in enumerate(snames):
        R = Rt.T @ d.site_xmat[s].reshape(3, 3)
        q = np.zeros(4); mujoco.mju_mat2Quat(q, R.flatten())
        sites[n] = {"pos": (Rt.T @ (d.site_xpos[s] - pt)).tolist(), "quat": q.tolist()}
    samples.append({"joints": joints, "sites": sites})
json.dump({"version": version, "n_samples": len(samples), "joint_names": jnames, "site_names": snames,
           "samples": samples}, open(out_fix, "w"), indent=2)
print(f"{m.nbody - 1} bodies, {len(hinges)} hinges, {m.nsite} sites -> {out_xml}, {out_fix}")
