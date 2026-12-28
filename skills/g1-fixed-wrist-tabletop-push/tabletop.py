"""Observe a tabletop and control the fixed-hand G1 over public ROS/SDK2."""
from collections import OrderedDict
from pathlib import Path
import argparse
import json
import sys
import threading
import time
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from PIL import Image as Png
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[2]
for folder in ('g1-sdk2-onnx-rgbd-lidar-tracking', 'g1-position-velocity-locomotion',
               'g1-decoupled-position-balance'):
    sys.path.insert(0, str(ROOT / 'skills' / folder))
from lowlevel import default_io, read_state
from onnx_gait import BODY_JOINTS, VelocityGait
from g1_gr00t_position import DecoupledPosition


def stamp(m):
    return m.header.stamp.sec * 1000 + m.header.stamp.nanosec // 1_000_000


def rigid(t, q):
    return (np.array([t.x, t.y, t.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]))


class Sensors(Node):
    def __init__(self):
        super().__init__('tabletop_observation')
        self.cache = {n: OrderedDict() for n in ('rgb', 'depth', 'tf')}
        self.odom = None
        self.feet = None
        self.K = None
        for cls, topic, fn in (
            (Odometry, '/odom', self.on_odom),
            (CameraInfo, '/camera/camera_info', lambda m: setattr(self, 'K', np.reshape(m.k, (3, 3)))),
            (Image, '/camera/color/image_raw', lambda m: self.put('rgb', stamp(m), m)),
            (Image, '/camera/depth/image_raw', lambda m: self.put('depth', stamp(m), m)),
            (TFMessage, '/tf', self.on_tf),
            (JointState, '/foot/contact_force', lambda m: setattr(self, 'feet', (stamp(m), m.effort))),
        ):
            self.create_subscription(cls, topic, fn, qos_profile_sensor_data)

    def put(self, group, tick, value):
        cache = self.cache[group]
        cache[tick] = value
        while len(cache) > 45:
            cache.popitem(last=False)

    def on_tf(self, m):
        wanted = ('base_link', 'torso_link', 'camera_optical')
        ts = {t.child_frame_id: t for t in m.transforms}
        if any(n not in ts for n in wanted):
            return
        p = np.zeros(3)
        R = Rotation.identity()
        for n in wanted:
            msg = ts[n]
            v, r = rigid(msg.transform.translation, msg.transform.rotation)
            p = p + R.apply(v)
            R = R * r
        self.put('tf', stamp(ts['base_link']), (p, R))

    def on_odom(self, m):
        p, R = rigid(m.pose.pose.position, m.pose.pose.orientation)
        v = m.twist.twist.linear
        self.odom = stamp(m), p, R, np.array([v.x, v.y, v.z])

    def frame(self):
        rgb, depth, tf = (d.copy() for d in self.cache.values())
        common = rgb.keys() & depth.keys()
        if not common or not tf or self.K is None:
            return None
        tick = max(common)
        near = min(tf, key=lambda t: abs(t - tick))
        if abs(near - tick) > 25:
            return None
        c, d = rgb[tick], depth[tick]
        if c.encoding != 'rgb8' or d.encoding != '32FC1':
            raise ValueError('unexpected image encoding')
        color = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.step)
        color = color[:, :c.width * 3].reshape(c.height, c.width, 3)
        z = np.frombuffer(bytes(d.data), '>f4' if d.is_bigendian else '<f4')
        z = z.reshape(d.height, d.step // 4)[:, :d.width]
        y, x = np.indices(z.shape)
        K = self.K
        local = np.stack(((x - K[0, 2]) * z / K[0, 0],
                          (y - K[1, 2]) * z / K[1, 1], z), -1)
        p, R = tf[near]
        points = local @ R.as_matrix().T + p
        return tick, color, points, p


def component(mask, minimum=12):
    labels, n = ndimage.label(mask)
    counts = np.bincount(labels.ravel(), minlength=n+1)
    counts[0] = 0
    return labels == counts.argmax() if counts.max() >= minimum else None


def tabletop(frame):
    tick, color, points, cam = frame
    r, g, b = color.astype(float).transpose(2, 0, 1)
    valid = np.isfinite(points[..., 2])
    red = component(valid & (r > 55) & (r > 1.65*g) & (r > 1.6*b))
    elevated = points[..., 2] > cam[2] - .69
    blue = component(valid & elevated & (b > 65) & (b > 1.5*r) & (b > 1.30*g))
    result = {'tick': tick}
    if blue is not None:
        pts = points[blue]
        z = float(np.median(pts[:, 2]))
        flat = pts[np.abs(pts[:, 2]-z) < .012]
        if len(flat) >= 12:
            bounds = np.quantile(flat[:, :2], [.015, .985], axis=0)
            result.update(blue=(bounds[0]+bounds[1])/2, blue_bounds=bounds, table=z,
                          bpx=int(len(flat)))
    if red is not None:
        pts = points[red]
        z = float(np.quantile(pts[:, 2], .90))
        top = pts[pts[:, 2] >= z-.010]
        bounds = np.quantile(top[:, :2], [.03, .97], axis=0)
        rows, cols = np.nonzero(red)
        result["red_clipped"] = bool(rows.min()<2 or cols.min()<2 or rows.max()>=red.shape[0]-2 or cols.max()>=red.shape[1]-2)
        result.update(red=np.r_[(bounds[0]+bounds[1])/2, z], red_bounds=bounds,
                      rpx=int(len(pts)))
    if 'table' in result:
        brown = valid & (r > b*1.17) & (g > b*1.04) & (r < g*1.55)
        table = points[brown & (np.abs(points[..., 2]-result['table']) < .010)]
        if len(table) > 100:
            result['table_bounds'] = np.quantile(table[:, :2], [.003, .997], axis=0)
    return result


def write_record(folder, label, frame, obs):
    Png.fromarray(frame[1]).save(folder / (label + '.png'))
    np.savez_compressed(folder / (label + '.npz'), points=frame[2], tick=frame[0], cam=frame[3])
    (folder / (label + '.json')).write_text(json.dumps(obs, default=lambda x: x.tolist(), indent=2))


class Body:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / 'robot/g1_29dof.xml'))
        self.d = mj.MjData(self.model)
        self.a = np.array([self.model.joint(n).qposadr[0] for n in BODY_JOINTS])
        self.v = np.array([self.model.joint(n).dofadr[0] for n in BODY_JOINTS])
        self.limits = np.array([self.model.joint(n).range for n in BODY_JOINTS])
        self.force = np.array([self.model.actuator(n.removesuffix("_joint")).ctrlrange for n in BODY_JOINTS])
        self.jacp = np.zeros((3, self.model.nv))
        self.jacr = np.zeros_like(self.jacp)

    def fk(self, q, p, R):
        self.d.qpos[:3] = p
        self.d.qpos[3:7] = R.as_quat()[[3, 0, 1, 2]]
        self.d.qpos[self.a] = q
        mj.mj_forward(self.model, self.d)


class Control:
    def __init__(self, sensors, body, engine):
        self.s = sensors
        self.b = body
        self.io = default_io()
        self.engine = engine
        cache = ROOT / 'artifact-cache'
        cfg = cache / 'unitree-rl-lab-g1-29-deploy.yaml'
        y = yaml.safe_load(cfg.read_text())
        self.init = np.empty(29)
        self.init[y['joint_ids_map']] = y['default_joint_pos']
        self.p = np.asarray(y['stiffness'])
        self.d = np.asarray(y['damping'])
        actuators = [
            dict(name=n, kp=kp, kv=kd, command_range=lim, actuator_force_range=force)
            for n, kp, kd, lim, force in zip(BODY_JOINTS, self.p, self.d, body.limits, body.force)
        ]
        if engine == 'unitree':
            self.gait = VelocityGait(cache / 'unitree-rl-lab-g1-29-velocity.onnx', cfg,
                                     actuators, self.init, style='direct')
        else:
            self.gait = DecoupledPosition(actuators, cache / 'gr00t')
            self.p = np.r_[np.minimum(self.gait.kp, 200), np.full(14, 70.)]
            self.d = np.r_[self.gait.kd, np.full(14, 3.5)]
            self.gait.servo_p[:] = self.p[:15]
            self.gait.servo_d[:] = self.d[:15]
        self.last = None
        self.tick = 0
        self.log_time = -1000

    def step(self, choose):
        rx, msg = self.io.state
        if time.monotonic() - rx > .45:
            raise RuntimeError('LowState stale')
        tick = msg.tick
        if self.last is not None and tick - self.last < 20:
            time.sleep(.001)
            return
        q, dq, R, omega = read_state(msg)
        if R.as_matrix()[2, 2] < .85:
            raise RuntimeError(f'excessive body tilt at {tick} ms')
        odom = self.s.odom
        if odom is None or tick - odom[0] > 160:
            raise RuntimeError('odometry stale')
        state = SimpleNamespace(stamp_ns=tick*1_000_000, q=q, dq=dq, omega=omega,
                                rotation=R.as_matrix())
        vel, upper, height, rpy = choose(tick/1000., q, R, odom)
        if self.engine == 'unitree':
            goal = self.gait.command(q, dq, R.as_matrix()[2], omega, vel, tick/1000.,
                                     min(1., tick/220))
        else:
            if self.last is not None and tick-self.last > 40:
                self.gait.reset()
            goal = self.gait.command(state, vel, upper, self.init, min(1., tick/220),
                                     height=height, rpy=rpy)
        self.io.send(goal, self.p, self.d)
        self.last = self.tick = tick
        if tick - self.log_time >= 500:
            self.log_time = tick
            print(f't={tick/1000.:.2f} p={odom[1].round(3)} rpy={R.as_euler("xyz").round(3)} '
                  f'feet={list(self.s.feet[1]) if self.s.feet else None} '
                  f'vel={np.asarray(vel).round(3)}', flush=True)

    def wait_frame(self):
        self.io.wait_state()
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            frame = self.s.frame()
            if frame is not None and self.s.odom is not None:
                return frame
            time.sleep(.015)
        raise TimeoutError('No aligned ROS image/TF frame')


def diagnostic(control, folder, args):
    frame = control.wait_frame()
    obs = tabletop(frame)
    print('initial', obs, flush=True)
    write_record(folder, 'initial', frame, obs)
    if args.observe:
        return
    arrived = False
    def choose(t, q, R, odom):
        nonlocal arrived
        alpha = np.clip((t-2.0)/2, 0, 1)
        if args.walk:
            arrived = arrived or odom[1][0] >= args.walk
            vx = .24 if 1.0 <= t < 4.5 and not arrived else 0.
            alpha = np.clip((t-4.3)/2, 0, 1)
            return [vx, 0., 0.], control.init, .77+alpha*args.lower, [0., alpha*args.pitch, 0.]
        return [0., 0., 0.], control.init, .77+alpha*args.lower, [0., alpha*args.pitch, 0.]
    end = time.monotonic()+55
    while control.tick < 7500 and time.monotonic() < end:
        control.step(choose)
    frame = control.s.frame()
    obs = tabletop(frame)
    q, _, r, _ = read_state(control.io.state[1])
    _, p, _, _ = control.s.odom
    control.b.fk(q,p,r)
    for n in ('torso_link','left_shoulder_pitch_link','right_shoulder_pitch_link'):
        link=control.b.d.body(n)
        print(n, link.xpos.round(4), Rotation.from_matrix(link.xmat.reshape(3,3)).as_euler('xyz').round(3))
    print('after', obs, flush=True)
    write_record(folder, 'after', frame, obs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('label')
    ap.add_argument('--observe', action='store_true')
    ap.add_argument('--engine', choices=('unitree', 'gr00t'), default='gr00t')
    ap.add_argument('--walk', type=float, default=0)
    ap.add_argument('--lower', type=float, default=-.075)
    ap.add_argument('--pitch', type=float, default=.36)
    ap.add_argument('--push', action='store_true')
    ap.add_argument('--survey-approach', action='store_true')
    ap.add_argument('--verify-backoff', action='store_true')
    ap.add_argument('--standoff', type=float, default=.158)
    ap.add_argument('--wrist-height', type=float, default=.066)
    args = ap.parse_args()
    if args.push and (args.observe or args.engine != "gr00t"):
        ap.error("--push requires GR00T and an active control session")
    folder = ROOT / 'evidence' / args.label
    folder.mkdir(exist_ok=False)
    rclpy.init()
    sensors = Sensors()
    if args.survey_approach:
        from perception import Sensors as Radar
        args.radar = Radar(sensors)
    thread = threading.Thread(target=rclpy.spin, args=(sensors,), daemon=True)
    thread.start()
    control = None
    try:
        control = Control(sensors, Body(), args.engine)
        if args.push:
            from push import push_mission
            push_mission(control, folder, args)
        else:
            diagnostic(control, folder, args)
    finally:
        if control is not None:
            control.io.close()
        rclpy.shutdown()
        thread.join()
        sensors.destroy_node()


if __name__ == '__main__':
    main()
