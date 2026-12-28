"""Teleoperate Go2 over the public SDK2 loopback interface."""
import io
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.go2.video.video_client import VideoClient
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def atomic_json(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, indent=2) + '\n')
    temp.replace(path)


class Robot:
    def __init__(self, domain):
        ChannelFactoryInitialize(domain, 'lo')
        self.sample = None
        self.cloud = None
        self.state_sub = ChannelSubscriber('rt/sportmodestate', SportModeState_)
        self.state_sub.Init(self.on_state, 2)
        self.cloud_sub = ChannelSubscriber('rt/utlidar/cloud', PointCloud2_)
        self.cloud_sub.Init(self.on_cloud, 1)
        self.sport = SportClient()
        self.sport.SetTimeout(1.0)
        self.sport.Init()
        self.video = VideoClient()
        self.video.SetTimeout(1.0)
        self.video.Init()

    def on_state(self, msg):
        self.sample = (time.monotonic(), msg)

    def on_cloud(self, msg):
        self.cloud = (self.sample, msg)

    def state(self):
        stamp, msg = self.sample
        if time.monotonic() - stamp > 0.8:
            raise RuntimeError('sport state is stale')
        return dict(pos=list(msg.position), rpy=list(msg.imu_state.rpy),
                    vel=list(msg.velocity), yaw_speed=msg.yaw_speed,
                    height=msg.body_height, mode=msg.mode, error=msg.error_code,
                    feet=list(msg.foot_force))

    def drive(self, x, y, yaw=None, speed=0.40, rotate_only=False):
        initial = self.state()
        end = time.monotonic() + 19.0 + math.dist(initial['pos'][:2], (x, y)) / max(0.12, speed) * 2
        position_reached = rotate_only
        try:
            while time.monotonic() < end:
                state = self.state()
                px, py = state['pos'][:2]
                roll, pitch, heading = state['rpy']
                if max(abs(roll), abs(pitch)) > .58 or state['height'] < .14:
                    raise RuntimeError(f'unstable pose: {state}')
                dx, dy = x - px, y - py
                distance = math.hypot(dx, dy)
                position_reached = position_reached or distance <= .12
                target_yaw = yaw if position_reached else math.atan2(dy, dx)
                error = angle(target_yaw - heading) if target_yaw is not None else 0
                if position_reached and abs(error) < .065:
                    return
                turn = math.copysign(min(.75, max(.15, 2.3 * abs(error))), error) if abs(error) >= .055 else 0.
                forward = min(speed, max(.11, 1.4 * distance)) if distance > .08 and abs(error) < .35 else 0
                self.sport.Move(forward, 0., turn)
                time.sleep(.055)
            raise RuntimeError(f'waypoint timeout: {self.state()}')
        finally:
            self.sport.StopMove()
            time.sleep(.40)

    def capture(self, base):
        before = self.state()
        code, data = self.video.GetImageSample()
        if code or not data:
            raise RuntimeError(f'GetImageSample: {code}')
        jpg = bytes(data)
        with Image.open(io.BytesIO(jpg)) as frame:
            frame.verify()
        base.with_suffix('.jpg').write_bytes(jpg)
        meta = {'camera_state_before': before, 'camera_state_after': self.state()}
        if self.cloud:
            sample, msg = self.cloud
            dtype = np.dtype({'names': ['x','y','z'],
                              'formats': ['>f4' if msg.is_bigendian else '<f4'] * 3,
                              'offsets': [next(f.offset for f in msg.fields if f.name == name)
                                          for name in ('x','y','z')],
                              'itemsize': msg.point_step})
            view = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data),
                              strides=(msg.row_step, msg.point_step))
            xyz = np.stack([view[name].ravel() for name in ('x','y','z')], axis=1)
            np.save(base.with_suffix('.npy'), xyz[np.isfinite(xyz).all(axis=1)])
            if sample:
                meta['cloud_pose'] = dict(pos=list(sample[1].position), rpy=list(sample[1].imu_state.rpy))
            meta['cloud_frame'] = msg.header.frame_id
        atomic_json(base.with_suffix('.json'), meta)

    def handle(self, request, output, name):
        action = request['action']
        if action == 'stand':
            code = self.sport.StandUp()
            if code:
                raise RuntimeError(f'StandUp: {code}')
            time.sleep(2.0)
            self.sport.SpeedLevel(0)
        elif action == 'down':
            self.sport.StopMove()
            code = self.sport.StandDown()
            if code:
                raise RuntimeError(f'StandDown: {code}')
            time.sleep(2.5)
        elif action == 'path':
            for i, point in enumerate(request['points']):
                self.drive(*point, speed=request.get('speed', .40))
                self.capture(output / f'{name}-{i:02d}')
        elif action == 'scan':
            x, y = self.state()['pos'][:2]
            for i, yaw in enumerate(request['yaws']):
                self.drive(x, y, float(yaw), rotate_only=True)
                self.capture(output / f'{name}-{i:02d}')
        elif action != 'snap':
            raise ValueError(action)
        self.capture(output / name)


def main():
    robot = Robot(int(sys.argv[1]))
    bus, output = map(Path, sys.argv[2:])
    bus.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)
    end = time.monotonic() + 12
    while robot.sample is None and time.monotonic() < end:
        time.sleep(.1)
    atomic_json(bus / 'ready.json', robot.state())
    try:
        while not (bus / 'quit').exists():
            for request in sorted(bus.glob('*.request')):
                name = request.stem
                request.rename(bus / f'{name}.active')
                try:
                    robot.handle(json.loads((bus / f'{name}.active').read_text()), output, name)
                    result = {'ok': True, 'state': robot.state()}
                except Exception as exc:
                    result = {'ok': False, 'error': repr(exc)}
                    try:
                        robot.sport.StopMove()
                    except Exception:
                        pass
                atomic_json(bus / f'{name}.reply', result)
            time.sleep(.09)
    finally:
        robot.sport.StopMove()


if __name__ == '__main__':
    main()
