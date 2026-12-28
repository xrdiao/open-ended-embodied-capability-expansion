"""Probe a physical edge pinch on a practice receipt."""
from __future__ import annotations
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from expert import Controller
from plant import Plant
from scenes import practice_row


def probe(sim,row,height,offset):
    ctrl = Controller(sim)
    yaw = np.radians(row["ticket_yaw"])
    rot = Rotation.from_euler("z",yaw).as_matrix() @ np.diag([1.,-1.,-1.])
    x,y = sim.data.geom("paper_panel_5").xpos[:2] if offset else sim.data.geom("paper_panel_3").xpos[:2]
    site = "panda_tcp"
    ctrl.grip(7,255.,25)
    ctrl.waypoint(site,0,(x,y,.13),rot,42)
    ctrl.straight(site,0,(x,y,height),rot,count=4,duration=12)
    ctrl.grip(7,0.,28)
    ctrl.hold(65)
    ctrl.note("closed","receipt")
    ctrl.straight(site,0,(x,y,.12),rot,count=4,duration=12)
    ctrl.note("lifted","receipt")
    low_point = min(sim.data.geom(f"paper_panel_{i}").xpos[2] for i in range(7))
    if low_point<.045:
        raise RuntimeError(f"pinch did not lift paper, lowest panel z={low_point:.5f} m")
    x,y,z,_,_ = sim.meta["targets"][0]["tray"]
    held = sim.data.geom("paper_panel_3").xpos-sim.data.site(site).xpos
    ctrl.straight(site,0,np.array([x,y,.19])-held,rot,count=5,duration=15)
    ctrl.straight(site,0,np.array([x,y,z+.035])-held,rot,count=4,duration=14)
    ctrl.grip(7,255.,30)
    ctrl.straight(site,0,(x,y,.19),rot,count=4,duration=12)
    ctrl.hold(25)
    sim.finish("independent_expert")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("seed",type=int)
    p.add_argument("output",type=Path)
    p.add_argument("--height",type=float,default=.012)
    p.add_argument("--edge",action="store_true")
    args = p.parse_args()
    row = practice_row("P08",args.seed)
    sim = Plant(row,args.output,capture=False)
    try:
        probe(sim,row,args.height,args.edge)
    except RuntimeError:
        sim.finish("development_script_interrupted")
        raise
    finally:
        sim.close()
