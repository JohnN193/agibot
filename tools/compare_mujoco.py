#!/usr/bin/env python3
"""Compare the module's G2 kinematics with AgiBot's G2 MuJoCo model.

Usage: compare_mujoco.py G2_mujoco/g2.xml [FRAGMENT.json]

Prints joint limits that differ, the worst pose error of each chain over random joint values (body,
head, and both arms out to the gripper base), and, given a fragment, its camera frames next to the
MuJoCo cameras. Needs ``mujoco`` (pip).
"""

import json
import math
import os
import random
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from agibot_g2.kinematics import Chain, _axis_angle, _origin  # noqa: E402

# Our arm end is MuJoCo's gripper base turned back about z and 5.1 mm closer to the wrist.
END_TO_GRIPPER_BASE = np.array(_origin((0, 0, 0.0051), (0, 0, math.pi / 2)))
ARM_BASE_IN_BODY5 = np.array(_origin((0, 0, 0.3085), (-math.pi / 2, 0, 0)))
# (fragment component, MuJoCo camera, parent link of the component's frame)
CAMERAS = [
    ("camera-forehead", "head_front_depth", None),
    ("camera-mouth", "head_left_stereo", None),
    ("camera-left-hand", "hand_left_rgb", "g2_left_arm.urdf"),
    ("camera-right-hand", "hand_right_rgb", "g2_right_arm.urdf"),
]


def rot_err(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2))))


def main(xml, fragment=None):
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    chains = {n: Chain.load(f"g2_{n}.urdf") for n in ("body", "head", "left_arm", "right_arm")}

    def jid(name):
        return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)

    def pose(body):
        b, i = (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("base_link", body))
        r0 = d.xmat[b].reshape(3, 3)
        t = np.eye(4)
        t[:3, :3] = r0.T @ d.xmat[i].reshape(3, 3)
        t[:3, 3] = r0.T @ (d.xpos[i] - d.xpos[b])
        return t

    print("joint limits (rad) that differ:")
    for c in chains.values():
        for j in c.movable:
            lo, hi = m.jnt_range[jid(j.name)]
            if abs(lo - j.lower) > 1e-3 or abs(hi - j.upper) > 1e-3:
                print(f"  {j.name:22s} ours [{j.lower:+.4f}, {j.upper:+.4f}]  mujoco [{lo:+.4f}, {hi:+.4f}]")

    worst = {}
    for _ in range(500):
        mujoco.mj_resetData(m, d)
        q = {}
        for n, c in chains.items():
            q[n] = [random.uniform(j.lower, j.upper) for j in c.movable]
            for j, v in zip(c.movable, q[n]):
                d.qpos[m.jnt_qposadr[jid(j.name)]] = v
        mujoco.mj_kinematics(m, d)
        arm_base = np.array(chains["body"].forward(q["body"]))
        body5 = arm_base @ np.linalg.inv(ARM_BASE_IN_BODY5)
        ours = {
            "body_link5": body5,
            "head_link3": body5 @ np.array(chains["head"].forward(q["head"])),
            "gripper_l_base_link": arm_base @ np.array(chains["left_arm"].forward(q["left_arm"])) @ END_TO_GRIPPER_BASE,
            "gripper_r_base_link": arm_base @ np.array(chains["right_arm"].forward(q["right_arm"])) @ END_TO_GRIPPER_BASE,
        }
        for body, t in ours.items():
            ref = pose(body)
            e = (np.linalg.norm(t[:3, 3] - ref[:3, 3]) * 1000, rot_err(t, ref))
            w = worst.get(body, (0.0, 0.0))
            worst[body] = (max(w[0], e[0]), max(w[1], e[1]))
    print("worst pose error over 500 random joint values:")
    for body, (p, r) in worst.items():
        print(f"  {body:20s} {p:.3f} mm  {r:.3f} deg")

    if fragment:
        comps = {c["name"]: c for c in json.load(open(fragment))["components"]}
        print("camera frames, fragment vs MuJoCo (MuJoCo cameras look down -z; Viam's down +z):")
        for comp, cam, parent in CAMERAS:
            if comp not in comps:
                continue
            c = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cam)
            r = np.zeros(9)
            mujoco.mju_quat2Mat(r, m.cam_quat[c])
            t = np.eye(4)
            t[:3, :3] = r.reshape(3, 3) @ np.diag([1, -1, -1])
            t[:3, 3] = m.cam_pos[c]
            if parent:  # MuJoCo hangs hand cameras off link7; ours hang off the arm's end
                end = [j for j in Chain.load(parent).joints if j.name.endswith("_end_joint")][0]
                t = np.linalg.inv(np.array(_origin(end.xyz, end.rpy))) @ t
            f = comps[comp]["frame"]
            o = f["orientation"]["value"]
            ours = np.eye(4)
            ours[:3, :3] = ov_matrix(o["x"], o["y"], o["z"], o["th"])
            ours[:3, 3] = [f["translation"][k] / 1000 for k in "xyz"]
            dp = np.linalg.norm(ours[:3, 3] - t[:3, 3]) * 1000
            print(f"  {comp:18s} {cam:17s} {dp:6.1f} mm {rot_err(ours, t):6.2f} deg  mujoco xyz {np.round(t[:3, 3] * 1000, 1)}")


def ov_matrix(ox, oy, oz, th):
    n = math.sqrt(ox * ox + oy * oy + oz * oz)
    lat = math.acos(max(-1.0, min(1.0, oz / n)))
    lon = math.atan2(oy, ox) if math.hypot(ox, oy) > 1e-9 else 0.0
    rz = lambda a: np.array(_axis_angle((0, 0, 1), a))[:3, :3]  # noqa: E731
    ry = lambda a: np.array(_axis_angle((0, 1, 0), a))[:3, :3]  # noqa: E731
    return rz(lon) @ ry(lat) @ rz(math.radians(th))


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        raise SystemExit(__doc__)
    main(*sys.argv[1:])
