"""Move a practice receipt to the actual bench edge, then execute planned Panda pinch."""
from argparse import ArgumentParser
import json
from pathlib import Path
import socket
import time

import numpy as np
from scipy.spatial.transform import Rotation

from edge_grasp_v10 import (Planner, SITE, PANEL, close_and_lift, deliver, go, grasp_plan, transition)
from plant import Plant
from scenes import practice_row


def distal_tip(sim):
    geom = sim.data.geom(PANEL)
    return geom.xpos + geom.xmat.reshape(3,3)[:,0]*.00654


def move_to_edge(pl, trial):
    sim = pl.sim
    # The wrist stays further out over the tabletop than the single low contact pad.
    align = np.diag([1.,-1.,-1.])
    for swipe in range(4):
        if distal_tip(sim)[0] < .243:
            return True
        panel = sim.data.geom("paper_panel_3")
        tilt = (12,17,21,23)[swipe]
        rot = Rotation.from_euler("y",tilt,degrees=True).as_matrix()@align
        xyz = panel.xpos.copy()
        xyz[:2] += np.array([.009,.033])
        xyz[2] = .082
        transition(sim,jaw=.037,steps=16)
        go(pl,xyz,rot,32)
        low=xyz.copy()
        low[2]=(.0030,.0023,.0015,.0013)[swipe] + trial
        go(pl,low,rot,24)
        pl.observe(f"edge_pad_contact_{swipe}")
        n=0
        for dx in np.linspace(xyz[0]-.006,max(xyz[0]-.090,.250),12):
            go(pl,np.array([dx,xyz[1],low[2]]),rot,9)
            n+=1
            if distal_tip(sim)[0] < .238:
                break
        pl.observe(f"edge_pad_sweep_{swipe}")
        high=sim.data.site(SITE).xpos.copy()
        high[2]=.083
        go(pl,high,rot,28)
        pl.observe(f"edge_pad_released_{swipe}")
        print(json.dumps(dict(stage="end_of_stroke",number_of_waypoints=n, sweep=swipe,
                              step=sim.tick, distal_tip=distal_tip(sim).tolist())),flush=True)
    return distal_tip(sim)[0] < .243


def main():
    parser=ArgumentParser()
    parser.add_argument("seed",type=int)
    parser.add_argument("out",type=Path)
    parser.add_argument("--bias",type=float,default=0.)
    parser.add_argument("--candidate",type=int,default=0)
    parser.add_argument("--release",type=float,nargs=3,default=[.021,-.014,.084])
    args=parser.parse_args()
    if args.seed < 1500:
        parser.error("Use the independent training seed range 1500 and up.")
    wall=time.monotonic(); cpu=time.process_time()
    sim=Plant(practice_row("P08",args.seed),args.out,capture=True)
    pl=Planner(sim)
    pl.release_target=args.release
    reason="usable_overhang_not_created"
    try:
        pl.observe("initial")
        if move_to_edge(pl,args.bias):
            plans=grasp_plan(pl,"edge","after_physical_sweep")
            (args.out/"plans.json").write_text(json.dumps(dict(ik_calls=pl.n_ik,rejected=dict(pl.screened),
                                                              plans=plans),indent=2)+"\n")
            print(json.dumps(dict(stage="edge_sweep_ik",ik_calls=pl.n_ik,found_plans=len(plans))),flush=True)
            reason="edge_pose_or_path_not_feasible"
            if plans:
                if close_and_lift(pl,plans[args.candidate]):
                    deliver(pl,plans[args.candidate])
                    reason="independent_training_demonstration"
                else:
                    reason="paper_not_fully_lifted"
    except (RuntimeError,ValueError,IndexError) as exc:
        reason="exploration_interrupted"
        (args.out/"exception.txt").write_text(str(exc)+"\n")
        print(str(exc),flush=True)
    finally:
        sim.finish(reason)
        result=json.loads((args.out/"result.json").read_text())
        if sim.renderer:
            for camera in ("overhead","overview","wrist"):
                (args.out/f"final-{camera}.png").write_bytes(sim.capture(camera))
        sim.close()
        (args.out/"cost.json").write_text(json.dumps(dict(host=socket.gethostname(),
            wall_s=time.monotonic()-wall,process_cpu_s=time.process_time()-cpu,control_steps=sim.tick,
            ik_calls=pl.n_ik,seed=args.seed,candidate=args.candidate,style="bench_edge",
            target_bias_m=args.bias,release_target=args.release,result=result),indent=2,ensure_ascii=False)+"\n")


if __name__=="__main__":
    main()
