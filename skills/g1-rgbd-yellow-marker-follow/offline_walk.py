"""Exercise the policy on the public, empty MuJoCo model."""
import argparse
import json
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from walker import Walker

parser = argparse.ArgumentParser()
parser.add_argument('--pitch', type=float, default=-0.28)
parser.add_argument('--initial', choices=['straight', 'home'], default='straight')
parser.add_argument('--yaw', type=float, default=0.45)
args = parser.parse_args()
walker = Walker('artifact-cache')
model = mujoco.MjModel.from_xml_path('robot/scene.xml')
model.opt.timestep = 0.002
data = mujoco.MjData(model)
if args.initial == 'home':
    data.qpos[7+walker.order] = walker.home
mujoco.mj_forward(model, data)
for step in range(12500):
    t = step * 0.002
    if step % 10 == 0:
        command = [0., 0., 0.]
        if 3 <= t < 10:
            command[0] = 0.32
        elif 10 <= t < 17:
            command[2] = args.yaw
        elif 17 <= t < 22:
            command[0] = 0.26
        target = walker.step(data.qpos[7:], data.qvel[6:], data.qvel[3:6],
                             data.qpos[3:7], command, args.pitch)
    data.ctrl[:] = np.clip(walker.kp*(target-data.qpos[7:])-walker.kd*data.qvel[6:],
                           model.actuator_ctrlrange[:,0], model.actuator_ctrlrange[:,1])
    mujoco.mj_step(model, data)
    if step % 500 == 0 or data.qpos[2] < .42:
        print(json.dumps({'t':t,'xyz':data.qpos[:3].round(3).tolist(),
                          'rpy':Rotation.from_quat(data.qpos[3:7], scalar_first=True)
                          .as_euler('xyz').round(3).tolist(), 'waist_pitch':round(data.qpos[21],3)}))
    if data.qpos[2] < .42:
        raise SystemExit('fell')

