"""Development-only attempt to slide the receipt to the bench edge, then pinch it."""
from __future__ import annotations
import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from expert import Controller
from plant import Plant
from scenes import practice_row


def centers(sim):
    return np.stack([sim.data.geom(f"paper_panel_{i}").xpos for i in range(7)])


def try_edge(sim):
    ctrl = Controller(sim)
    site = "panda_tcp"
    top = np.diag([1.,-1.,-1.])
    ctrl.grip(7,255.,22)
    for turn in range(7):
        ctr = centers(sim)[3]
        xy = ctr[:2] + [0,.038]
        ctrl.waypoint(site,0,[*xy,.10],top,30)
        ctrl.straight(site,0,[*xy,.004],top,count=4,duration=15)
        ctrl.hold(18)
        ctrl.note(f"surface_contact_{turn}","receipt")
        move = .088 if turn==0 else .025
        ctrl.straight(site,0,(xy[0]-move,xy[1],.004),top,count=5,duration=18)
        ctrl.note(f"slide_{turn}","receipt")
        if centers(sim)[:,0].min() < .255:
            break
    xyz = centers(sim)
    nearest = xyz[np.argmin(xyz[:,0])]
    if nearest[0]>.255:
        raise RuntimeError(f"no usable overhang after drag: minimum panel centre x={nearest[0]:.6f}")
    ctrl.waypoint(site,0,(xy[0]-move,xy[1],.085),top,35)
    horizontal = Rotation.from_euler("y",25,degrees=True).as_matrix() @ np.array([[0,0,1],[1,0,0],[0,1,0]],dtype=float)
    ctrl.waypoint(site,0,(.214,nearest[1],.028),horizontal,55)
    ctrl.straight(site,0,(min(.247,nearest[0]-.006),nearest[1],max(.002,nearest[2])),horizontal,count=5,duration=18)
    ctrl.grip(7,0,35)
    ctrl.hold(26)
    ctrl.note("horizontal_closes","receipt")
    ctrl.straight(site,0,(nearest[0]-.025,nearest[1],.10),horizontal,count=5,duration=15)
    ctrl.note("lift","receipt")
    if float(centers(sim)[:,2].min())<.04:
        raise RuntimeError("no full-paper lift from the bench edge")
    x,y,z,*_ = sim.meta["targets"][0]["tray"]
    site_world=sim.data.site(site).xpos.copy()
    offset=centers(sim)[3]-site_world
    ctrl.straight(site,0,np.array([x,y,.17])-offset,horizontal,count=7,duration=16)
    ctrl.straight(site,0,np.array([x,y,z+.055])-offset,horizontal,count=4,duration=16)
    ctrl.grip(7,255,30)
    ctrl.straight(site,0,(x,y,.16),horizontal,count=3,duration=16)
    ctrl.hold(30)
    sim.finish("independent_expert")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("seed",type=int)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    plant=Plant(practice_row("P08",args.seed),args.out,capture=False)
    try:
        try_edge(plant)
    except RuntimeError:
        plant.finish("development_script_interrupted")
        raise
    finally:
        plant.close()
