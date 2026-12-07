#!/usr/bin/env python3
"""Build the G2's per-link GLB models from AgiBot's G2 MuJoCo model.

Usage: build_g2_meshes.py G2_mujoco/g2.xml OUT_DIR

Needs ``mujoco``, ``trimesh`` and ``fast-simplification`` (pip). Run it after regenerating
``src/agibot_g2/urdf/``, since each model is written in its link's collision box frame.

Viam's viewer draws a link's model in place of the link's collider, at the collider's pose, so each
GLB holds the link's visual meshes in meters, in the frame of that link's first collision box in our
URDFs. A link with no box gets no model. MuJoCo bodies with no link of their own here are folded into
the link that carries them (wheels into base_link, the gripper into arm_*_link7, posed at q = 0), and
large meshes are decimated to keep the module small.
"""

import os
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh

URDF_DIR = os.path.join(os.path.dirname(__file__), "..", "src", "agibot_g2", "urdf")
CHAINS = ["g2_body.urdf", "g2_head.urdf", "g2_left_arm.urdf", "g2_right_arm.urdf"]
MAX_FACES = 4000  # per mesh; the source meshes run to ~100k
MAX_GRIPPER_FACES = 1500  # per gripper part; the gripper has ten
LIGHT, MID, DARK = (0.86, 0.86, 0.86, 1.0), (0.62, 0.62, 0.64, 1.0), (0.25, 0.25, 0.27, 1.0)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def collision_frames():
    """Each link's first collision box pose in its link frame, from our URDFs."""
    frames = {}
    for name in CHAINS:
        for link in ET.parse(os.path.join(URDF_DIR, name)).getroot().findall("link"):
            o = link.find("collision/origin")
            if o is None or link.get("name") in frames:
                continue
            t = np.eye(4)
            t[:3, :3] = _rpy(*(float(v) for v in o.get("rpy", "0 0 0").split()))
            t[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
            frames[link.get("name")] = t
    return frames


def owner(m, body, links):
    """The nearest ancestor of a MuJoCo body (itself included) that is one of our links."""
    while body > 0:
        if m.body(body).name in links:
            return m.body(body).name
        body = m.body_parentid[body]
    return None


def decimate(mesh, budget):
    """Decimate each connected piece by the same ratio, so small pieces aren't collapsed away."""
    if len(mesh.faces) <= budget:
        return mesh
    ratio = budget / len(mesh.faces)
    faces = np.arange(len(mesh.faces))
    pieces = trimesh.graph.connected_components(mesh.face_adjacency, nodes=faces, engine="scipy")
    out = []
    for piece in pieces:
        sub = mesh.submesh([piece], append=True)
        target = max(int(len(piece) * ratio), min(len(piece), 16))
        out.append(sub.simplify_quadric_decimation(face_count=target) if target < len(piece) else sub)
    return trimesh.util.concatenate(out)


def color(link, body_name):
    if body_name.startswith("gripper_"):
        return DARK
    if link.startswith("arm_"):
        return LIGHT if int(link[-1]) % 2 else MID
    if body_name.startswith("chassis_") and body_name.endswith("2"):
        return DARK
    return LIGHT if link != "base_link" else MID


def main(xml, out):
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    frames = collision_frames()
    scenes = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] == 3:  # group 3: collision hulls
            continue
        body = m.geom_bodyid[g]
        link = owner(m, body, frames)
        if link is None:
            continue
        lb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, link)
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid] : m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float)
        f = m.mesh_face[m.mesh_faceadr[mid] : m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        mesh = trimesh.Trimesh(v, f, process=True)
        budget = MAX_GRIPPER_FACES if m.body(body).name.startswith("gripper_") else MAX_FACES
        mesh = decimate(mesh, budget)
        # geom -> world -> link -> collision box
        tg = np.eye(4)
        tg[:3, :3] = d.geom_xmat[g].reshape(3, 3)
        tg[:3, 3] = d.geom_xpos[g]
        tl = np.eye(4)
        tl[:3, :3] = d.xmat[lb].reshape(3, 3)
        tl[:3, 3] = d.xpos[lb]
        mesh.apply_transform(np.linalg.inv(frames[link]) @ np.linalg.inv(tl) @ tg)
        rgba = color(link, m.body(body).name)
        mesh.visual = trimesh.visual.TextureVisuals(
            material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=[int(c * 255) for c in rgba], metallicFactor=0.1, roughnessFactor=0.6
            )
        )
        scenes.setdefault(link, trimesh.Scene()).add_geometry(mesh, geom_name=f"{m.body(body).name}_{g}")
    os.makedirs(out, exist_ok=True)
    for link, scene in sorted(scenes.items()):
        path = os.path.join(out, f"{link}.glb")
        with open(path, "wb") as fh:
            fh.write(scene.export(file_type="glb"))
        print(f"{path}: {sum(len(g.faces) for g in scene.geometry.values())} faces, {os.path.getsize(path)} bytes")
    missing = sorted(set(frames) - set(scenes))
    if missing:
        print("links with a box but no mesh:", ", ".join(missing))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
