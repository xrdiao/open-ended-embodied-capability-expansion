from pathlib import Path
import json
import mujoco as mj
import numpy as np
from plant import Plant
from scenes import practice_row

def details(m,d):
    for i in range(7):
        g=d.geom(f"paper_panel_{i}")
        r=g.xmat.reshape(3,3)
        edge=g.xpos+r[:,0]*m.geom(f"paper_panel_{i}").size[0]
        print(i, np.round(g.xpos,5), np.round(edge,5), np.round(r[:,0],4))
    print("TCP",d.site("panda_tcp").xpos,d.site("panda_tcp").xmat.reshape(3,3))
    print("arm",d.qpos[:9].round(5))
    print("grip",m.actuator_gainprm[7,:3],m.actuator_biasprm[7,:3])
    print("limits",m.jnt_range[:9].round(5))

for seed in (1501,1502):
    r=practice_row("P08",seed)
    p=Plant(r,Path("kinematics")/f"seed-{seed}",capture=True)
    print("fresh",r)
    details(p.model,p.data)
    p.finish("kinematic_snapshot")
    p.close()
dev=Path("../manip/dev/P08-edge-v5-901")
m=mj.MjModel.from_xml_path(str(dev/"model.xml"))
state=mj.MjData(m)
for line in (dev/"trajectory.jsonl").open():
    record=json.loads(line)
    if record["step"] in (0,220,310):
        state.qpos[:]=record["qpos"]
        mj.mj_forward(m,state)
        print("archived practice step",record["step"])
        details(m,state)
