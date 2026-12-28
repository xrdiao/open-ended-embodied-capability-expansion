"""Conservative horizontal fingertip reach bounds from the unchanged ALOHA 2 model."""
from __future__ import annotations

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from plant import Plant, write_json
from scenes import practice_row


def geoms_in_arm(model, arm):
    # Finger contacts include the collision meshes and the small pad spheres.
    for g in range(model.ngeom):
        body = model.body(model.geom_bodyid[g])
        if body.name in (f"{arm}/left_finger_link",f"{arm}/right_finger_link") and model.geom_contype[g]:
            yield g


def geom_furthest(model,data,geom,origin):
    loc = data.geom_xpos[geom]-origin
    mesh = model.geom_dataid[geom]
    if model.geom_type[geom]==mj.mjtGeom.mjGEOM_MESH:
        start = model.mesh_vertadr[mesh]
        verts = model.mesh_vert[start:start+model.mesh_vertnum[mesh]]
        points = verts@data.geom_xmat[geom].reshape(3,3).T+loc
        return float(np.linalg.norm(points,axis=1).max())
    return float(np.linalg.norm(loc)+model.geom_rbound[geom])


def bound(plant,arm):
    model = plant.model
    data = mj.MjData(model)
    data.qpos[:]=plant.data.qpos
    names = ["upper_forearm_link","lower_forearm_link","wrist_link","gripper_link"]
    links = [float(np.linalg.norm(model.body(f"{arm}/{n}").pos)) for n in names]
    offset = 0.
    for finger in ("left","right"):
        joint = model.joint(f"{arm}/{finger}_finger")
        for extreme in joint.range:
            data.qpos[joint.qposadr] = extreme
            mj.mj_kinematics(model,data)
            origin = data.body(f"{arm}/gripper_link").xpos
            offset = max(offset,max(geom_furthest(model,data,g,origin) for g in geoms_in_arm(model,arm)))
    base_x = float(plant.data.body(f"{arm}/base_link").xpos[0])
    radius = sum(links)+offset
    return {"base_x":base_x,"link_lengths":links,"finger_geometry_max_offset":offset,
            "radius_upper_bound":radius,"min_x":base_x-radius,"max_x":base_x+radius}


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("out",type=Path)
    args=ap.parse_args()
    row=practice_row("A05",901)
    plant=Plant(row,args.out,capture=False)
    try:
        left=bound(plant,"left")
        right=bound(plant,"right")
        sample = plant.data.body("sample")
        half = np.asarray(plant.meta["targets"][0]["half"])
        max_x=float(sample.xpos[0]+np.abs(sample.xmat.reshape(3,3)[0])@half)
        tray=plant.meta["targets"][0]["tray"]
        min_x = tray[0]-tray[3]
        write_json(plant.output/"reach.json",{
            "seed":901,"left":left,"right":right,
            "right_direct_pick_excluded_by_upper_bound":right["min_x"]>max_x,
            "left_direct_contact_inside_tray_excluded_by_upper_bound":left["max_x"]<min_x,
            "pickup_body_max_x":max_x,"tray_inner_min_x":min_x,
            "middle_contact_table":"none in x ∈ (-.372,.372); original frame is visual-only; floor at z=-.75",
            "limits":"Triangle inequality and finger endpoints only exclude direct fingertip contact when the interval is disjoint. They do not prove that no one-arm delivery strategy exists.",
        })
    finally:
        plant.close()
