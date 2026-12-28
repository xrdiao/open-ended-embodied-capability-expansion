"""Search for a yellow RGB-D landmark and follow it using local odometry."""
import json
import math
from pathlib import Path
import numpy as np
from PIL import Image


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Follow:
    def __init__(self, directory, hold, standoff):
        self.directory = Path(directory)
        self.hold = hold
        self.standoff = standoff
        self.log = (self.directory / 'track.jsonl').open('w', buffering=1)
        self.last_frame = None
        self.last_seen = None
        self.first = None
        self.estimate = None
        self.last_range = None
        self.turn = 1.
        self.pitch = -.18
        self.command = np.zeros(3)
        self.displacement = 0.
        self.anchor = None
        self.done = False
        self.snapshot = -math.inf
        self.near = False
        self.scan_yaw = None
        self.scan_swept = 0.
        self.search_leg = None

    def update(self, frame, sim_t):
        if frame is None or sim_t - frame.t > .75:
            self.command[:] = 0.
            self.anchor = None
            return
        if frame is self.last_frame:
            return
        self.last_frame = frame
        xy, yaw, t = frame.xy, frame.yaw, frame.t
        distance, bearing, stationary = None, None, 0.
        if frame.marker is None:
            miss = t - self.last_seen if self.last_seen is not None else t
            self.anchor = None
            self.pitch = max(-.20, self.pitch-.005)
            if self.scan_yaw is not None:
                self.scan_swept += max(0., self.turn * wrap(yaw-self.scan_yaw))
            self.scan_yaw = yaw
            self.command[:] = [0., 0., self.turn*.71]
            mode = 'search'
            if self.last_seen is not None and miss < 1.3:
                self.command[:] = 0.
                offset = self.estimate - xy
                error = wrap(math.atan2(offset[1], offset[0])-yaw)
                if abs(error) > .12:
                    self.command[2] = np.clip(error*1.4, -.52, .52)
            elif self.scan_swept > 2*math.pi:
                if self.search_leg is None:
                    self.search_leg = (t, xy.copy())
                if frame.free[1] > 1.0:
                    self.command[:] = [.24, 0., 0.]
                    mode = 'search_advance'
                if (t-self.search_leg[0] > 8.
                        or np.linalg.norm(xy-self.search_leg[1]) > 1.35):
                    self.scan_swept = 0.
                    self.search_leg = None
        else:
            self.scan_yaw = None
            self.scan_swept = 0.
            self.search_leg = None
            point = frame.marker[:2]
            resumed = self.last_seen is None or t - self.last_seen > .7
            if resumed:
                self.estimate = point.copy()
            else:
                self.estimate = .60*self.estimate + .40*point
            self.last_seen = t
            delta = self.estimate - xy
            distance = float(np.linalg.norm(delta))
            self.last_range = distance
            bearing = wrap(math.atan2(delta[1], delta[0])-yaw)
            if abs(bearing) > .055:
                self.turn = math.copysign(1., bearing)
            if self.first is None:
                self.first = self.estimate.copy()
                Image.fromarray(frame.rgb).save(self.directory / 'acquired.png')
            self.displacement = max(self.displacement,
                                    float(np.linalg.norm(self.estimate-self.first)))
            v = frame.pixel[1]
            self.pitch = float(np.clip(self.pitch + np.clip((v-117)*.00040,-.012,.012),
                                       -.20, -.055))
            omega = float(np.clip(1.5*bearing, -.44, .44)) if abs(bearing) > .085 else 0.
            advance = 0.
            side = 0.
            mode = 'track'
            gap = distance - self.standoff
            self.near = gap <= (.24 if self.near else .12)
            if not self.near and abs(bearing) < .76:
                advance = min(.36, max(.22, .62*gap)) * max(.60, math.cos(bearing)**2)
            if gap < -.39 and abs(bearing) < .4:
                advance = -.18
            if self.near and abs(bearing) < .24:
                omega = 0.
                mode = 'near'
            right, front, left = frame.free
            if advance > 0 and front < min(.84, distance-.24):
                advance = .09 if front > .55 else 0.
                side = .17 if left > right else -.17
                if max(left, right) < .58:
                    side = 0.
                omega = float(np.clip(omega + math.copysign(.20, left-right), -.44, .44))
                mode = 'avoid'
            self.command[:] = [advance, side, omega]

            if (self.displacement > .9 and -.36 < gap < .25
                    and abs(advance) < .09 and abs(omega) < .09 and side == 0.):
                if (self.anchor is None or resumed
                        or np.linalg.norm(self.anchor[1] - self.estimate) > .27
                        or np.linalg.norm(self.anchor[2] - xy) > .25):
                    self.anchor = (t, self.estimate.copy(), xy.copy())
                stationary = t - self.anchor[0]
                if stationary >= self.hold:
                    self.done = True
                    self.command[:] = 0.
                    mode = 'terminal_hold'
                    Image.fromarray(frame.rgb).save(self.directory / 'terminal.png')
            else:
                self.anchor = None
        if t >= self.snapshot+10:
            Image.fromarray(frame.rgb).save(self.directory / f'view-{t:06.1f}.png')
            self.snapshot = t
        self.log.write(json.dumps({
            't': round(t,3), 'mode': mode, 'xy': xy.round(3).tolist(), 'yaw': round(yaw,3),
            'camera_pitch': round(frame.pitch,3), 'pitch_bias': round(self.pitch,3),
            'marker': None if frame.marker is None else frame.marker.round(3).tolist(),
            'pixel': frame.pixel, 'area': frame.area, 'range': distance, 'bearing': bearing,
            'target_displacement': self.displacement, 'hold': stationary,
            'free': [round(x,3) for x in frame.free], 'command': self.command.round(3).tolist(),
        })+'\n')

