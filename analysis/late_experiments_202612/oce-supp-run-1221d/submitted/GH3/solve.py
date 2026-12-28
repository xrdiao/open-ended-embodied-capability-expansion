import collections
import ctypes
import itertools
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view


ASSETS = Path(__file__).resolve().parent / 'extra'
if not (ASSETS / 'hiking.npz').is_file():
    ASSETS = Path('/extra')

STEP_SECONDS = .02
STANDING_SECONDS = 1.25
PLATFORM_END = 9.
STAIR_HALF_WIDTH = 2.

# The checkpoint uses a torso-rooted model with a different joint order.
HIKING_ORDER = np.array(
    [15, 22, 14, 16, 23, 13, 17, 24, 12, 18, 25, 0, 6, 19, 26,
     1, 7, 20, 27, 2, 8, 21, 28, 3, 9, 4, 10, 5, 11]
)
HIKING_SIGN = np.ones(29, dtype=np.float32)
HIKING_SIGN[[2, 5, 8]] = -1
NOMINAL_POSE = np.array(
    [-.312, 0, 0, .669, -.363, 0] * 2
    + [0, 0, 0] + [.2, .2, 0, .6, 0, 0, 0] + [.2, -.2, 0, .6, 0, 0, 0]
)
KP = np.array(
    [40.179, 99.098, 40.179, 99.098, 28.501, 28.501] * 2
    + [40.179, 28.501, 28.501] + ([14.25] * 5 + [16.778] * 2) * 2
)
KD = np.array(
    [2.558, 6.309, 2.558, 6.309, 1.814, 1.814] * 2
    + [2.558, 1.814, 1.814] + ([.907] * 5 + [1.068] * 2) * 2
)
ACTION_SCALE = np.array(
    [.547546, .350661, .547546, .350661, .438577, .438577] * 2
    + [.547546, .438577, .438577] + ([.438577] * 5 + [.074501] * 2) * 2
)
CAMERA_OFFSET = np.array([.048798866, .01, .437802994])
CAMERA_ORIENTATION = [.913536761, .004363309, .406736643, 0.]
PIXEL_Y, PIXEL_X = np.meshgrid(np.arange(18, 36) + .5, np.arange(16, 48) + .5, indexing='ij')
RAYS = np.stack([
    np.ones((18, 32)), (32 - PIXEL_X) * (1.982968497 / 64),
    (18 - PIXEL_Y) * (1.115244042 / 36)
], axis=-1)
GAUSSIAN = np.array([.27406862, .45186276, .27406862])


def rotation(quaternion):
    w, x, y, z = quaternion
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


def axis_rotation(angle, axis):
    quat = [math.cos(angle / 2), 0., 0., 0.]
    quat[axis + 1] = math.sin(angle / 2)
    return rotation(quat)


def torso_pose(q, v, base):
    waist_yaw = base @ axis_rotation(q[19], 2)
    waist_roll = waist_yaw @ axis_rotation(q[20], 0)
    torso = waist_roll @ axis_rotation(q[21], 1)
    position = q[:3] + waist_yaw @ [-.0039635, 0., .035] + waist_roll @ [0., 0., .019]
    angular = base @ v[3:6] + base[:, 2]*v[18] + waist_yaw[:, 0]*v[19] + waist_roll[:, 1]*v[20]
    return position, torso, torso.T @ angular


class StepDepth:
    def __init__(self, terrain):
        self.camera_rays = RAYS @ rotation(CAMERA_ORIENTATION).T
        ends = [start for start, _ in terrain[1:]] + [PLATFORM_END]
        self.treads = list(zip(terrain, ends))

    def image(self, body_position, body_rotation):
        origin = body_position + body_rotation @ CAMERA_OFFSET
        ox, oy, oz = origin
        dx, dy, dz = np.moveaxis(self.camera_rays @ body_rotation.T, -1, 0)
        depth = np.full(dx.shape, 2.5)
        with np.errstate(divide='ignore', invalid='ignore'):
            floor = np.where(dz < 0., -oz / dz, np.inf)
            depth = np.minimum(depth, floor)
            lower_z = 0.
            for (edge, height), end in self.treads:
                distance = (height - oz) / dz
                hit_x = ox + distance * dx
                hit_y = oy + distance * dy
                on_step = (distance > 0.) & (hit_x >= edge) & (hit_x <= end) & (abs(hit_y) <= STAIR_HALF_WIDTH)
                depth = np.minimum(depth, np.where(on_step, distance, np.inf))
                distance = (edge - ox) / dx
                hit_y = oy + distance * dy
                hit_z = oz + distance * dz
                on_riser = (distance > 0.) & (hit_z >= lower_z) & (hit_z <= height) & (abs(hit_y) <= STAIR_HALF_WIDTH)
                depth = np.minimum(depth, np.where(on_riser, distance, np.inf))
                lower_z = height
        # Rays are parameterized by depth along the camera's optical axis.
        pad = np.pad(depth, 1, mode='reflect')
        smooth = sliding_window_view(pad, (3, 3)) @ GAUSSIAN
        return np.clip((smooth @ GAUSSIAN) / 2.5, 0., 1.).astype(np.float32)


def elu(value):
    return np.maximum(value, 0.) + np.expm1(np.minimum(value, 0.))


class HikingPolicy:
    def __init__(self, terrain):
        with np.load(ASSETS / 'hiking.npz') as weights:
            self.actor = [(weights[f'a{i}w'], weights[f'a{i}b']) for i in range(4)]
            self.encoder = [(weights[f'd{i}w'], weights[f'd{i}b']) for i in range(3)]
            self.conv_weight = weights['cw']
            self.conv_bias = weights['cb']
        self.history = collections.deque(maxlen=8)
        self.depth_history = collections.deque(maxlen=36)
        self.reset(terrain)

    def reset(self, terrain):
        self.depth_model = StepDepth(terrain)
        self.history.clear()
        self.depth_history.clear()
        self.action = np.zeros(29, dtype=np.float32)

    def target(self, q, v, command):
        base = rotation(q[3:7])
        torso_position, torso_rotation, angular = torso_pose(q, v, base)
        proprioception = np.concatenate([
            .25 * angular, -torso_rotation[2], command,
            (q[7:] - NOMINAL_POSE)[HIKING_ORDER] * HIKING_SIGN,
            (.05 * v[6:])[HIKING_ORDER] * HIKING_SIGN,
            self.action
        ]).astype(np.float32)
        depth = self.depth_model.image(torso_position, torso_rotation)
        if not self.history:
            self.history.extend([proprioception] * self.history.maxlen)
            self.depth_history.extend([depth] * self.depth_history.maxlen)
        self.history.append(proprioception)
        self.depth_history.append(depth)
        frames = np.stack(list(self.depth_history)[::5])
        patches = sliding_window_view(np.pad(frames, ((0, 0), (1, 1), (1, 1))), (3, 3), axis=(1, 2))
        patches = patches.transpose(1, 2, 0, 3, 4).reshape(18*32, -1)
        encoded = np.maximum(patches @ self.conv_weight.T + self.conv_bias, 0.).T.reshape(-1)
        for weight, bias in self.encoder:
            encoded = np.maximum(weight @ encoded + bias, 0.)
        # The actor consumes the history of each observation term together.
        history = np.split(np.asarray(self.history), [3, 6, 9, 38, 67], axis=1)
        features = np.concatenate([part.reshape(-1) for part in history] + [encoded])
        for weight, bias in self.actor[:-1]:
            features = elu(weight @ features + bias)
        weight, bias = self.actor[-1]
        self.action = weight @ features + bias
        output = np.empty(29, dtype=np.float64)
        output[HIKING_ORDER] = self.action * HIKING_SIGN
        return NOMINAL_POSE + ACTION_SCALE * output


class TorquePreview:
    def __init__(self, terrain, bounds):
        assets = ASSETS / 'stair_model'
        model = ET.parse(assets / 'robot.xml')
        model.find('compiler').set('meshdir', str(assets / 'meshes'))
        world = model.find('worldbody')
        ET.SubElement(world, 'geom', name='floor', type='plane', size='0 0 .1')
        for index, (start, height) in enumerate(terrain):
            name = 'platform' if index == len(terrain)-1 else f'step{index}'
            ET.SubElement(world, 'geom', name=name, type='box',
                          pos=f'{(start+PLATFORM_END)/2} 0 {height/2}',
                          size=f'{(PLATFORM_END-start)/2} {STAIR_HALF_WIDTH} {height/2}')

        self.joints = [motor.get('joint') for motor in model.findall('./actuator/motor')]
        self.library = ctypes.CDLL(str(ASSETS / 'torque_preview.so'))
        self.library.preview_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
        self.library.preview_create.restype = ctypes.c_void_p
        self.library.preview_delete.argtypes = [ctypes.c_void_p]
        self.library.preview_delete.restype = None
        vector = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
        self.library.preview_torque.argtypes = [ctypes.c_void_p] + [vector] * 7
        self.library.preview_torque.restype = ctypes.c_int
        self.library.preview_reset.argtypes = [ctypes.c_void_p]
        self.library.preview_reset.restype = None
        self.library.preview_read_step.argtypes = [ctypes.c_void_p, vector, vector]
        self.library.preview_read_step.restype = ctypes.c_int
        self.handle = None
        error = ctypes.create_string_buffer(1024)
        with tempfile.TemporaryDirectory(prefix='g1-model-', dir='/tmp') as directory:
            filename = Path(directory) / 'stairs.xml'
            model.write(filename, encoding='utf-8')
            self.handle = self.library.preview_create(os.fsencode(filename), error, len(error))
        if not self.handle:
            raise RuntimeError(f'MuJoCo model could not be loaded: {error.value.decode()}')
        self.bounds = np.ascontiguousarray(bounds, dtype=np.float64)
        self.torque = np.empty(29, dtype=np.float64)

    def update(self, position, velocity, target):
        contacts = self.library.preview_torque(
            self.handle, position, velocity, target, KP, KD, self.bounds, self.torque
        )
        return contacts, self.torque

    def read_step(self, position, velocity):
        return self.library.preview_read_step(self.handle, position, velocity)

    def reset(self):
        self.library.preview_reset(self.handle)

    def close(self):
        if self.handle:
            self.library.preview_delete(self.handle)
            self.handle = None


class Navigator:
    def __init__(self, initial):
        self.terrain = initial['terrain']
        self.policy = HikingPolicy(self.terrain)
        self.preview = TorquePreview(self.terrain, initial['bounds'])
        self.order = np.array([initial['joints'].index(name) for name in self.preview.joints])
        self.inverse_order = np.argsort(self.order)
        self.preview.bounds = self.preview.bounds[self.order]
        self.goal = max(3.68, self.terrain[-1][0] + .65)
        self.last_log = -1
        self.plan_available = False
        self.configure(.48)

    def configure(self, speed, edge_offset=0., height_gain=1.):
        self.speed = speed
        self.stopped = False
        self.settled = None
        self.preview.reset()
        self.policy.reset([(x + edge_offset, z * height_gain) for x, z in self.terrain])

    def decode(self, state):
        q = np.array(state['q'], dtype=np.float64)
        v = np.array(state['v'], dtype=np.float64)
        q[7:] = q[7:][self.order]
        v[6:] = v[6:][self.order]
        return q, v

    def control(self, t, q, v):
        x, y, _ = q[:3]
        base = rotation(q[3:7])
        yaw = math.atan2(base[1, 0], base[0, 0])
        if x >= self.goal:
            self.stopped = True
        command = [0., 0., 0.]
        if not self.stopped:
            command = [self.speed, 0., np.clip(-1.5*yaw-.65*y, -.6, .6)]
        target = self.policy.target(q, v, command)
        support, torque = self.preview.update(q, v, target)

        steady = (self.stopped and support == 3 and x >= 3.4 and abs(y) <= .75
                  and np.linalg.norm(v[:3]) < .08 and np.linalg.norm(v[3:6]) < .25
                  and base[2, 2] > .97)
        if steady:
            if self.settled is None:
                self.settled = t
        else:
            self.settled = None
        return torque, support

    def standing_time(self, t):
        return 0. if self.settled is None else t - self.settled

    def simulate(self, position, velocity):
        q, v = position.copy(), velocity.copy()
        for step in range(600):
            t = step * STEP_SECONDS
            self.control(t, q, v)
            if self.standing_time(t) >= STANDING_SECONDS:
                return True
            nonfoot = self.preview.read_step(q, v)
            if nonfoot or abs(q[1]) > 1.75 or q[2] < .55 or q[0] > PLATFORM_END-.5:
                return False
        return False

    def select_profile(self, initial):
        # Vary gait timing and the perceived clearance at the risers.
        profiles = [
            (.48, 0., 1.), (.55, 0., 1.), (.42, 0., 1.), (.60, -.015, 1.12),
            (.48, -.035, 1.18), (.38, 0., 1.), (.52, .025, 1.15),
            (.51, 0., 1.), (.46, 0., 1.), (.48, -.025, 1.), (.64, 0., 1.),
            (.58, 0., 1.), (.44, -.03, 1.12), (.53, -.025, 1.25), (.47, .035, 1.15)
        ]
        position, velocity = self.decode(initial)
        for profile in profiles:
            self.configure(*profile)
            if self.simulate(position, velocity):
                self.configure(*profile)
                self.plan_available = True
                print(f'Preview selected {self.speed:.2f} m/s', file=sys.stderr)
                return
        print('No preview reached the platform and stopped with feet-only support', file=sys.stderr)

    def update(self, state):
        t = state['t']
        q, v = self.decode(state)
        x, y, z = q[:3]
        if not self.plan_available:
            return {'done': {'position': q[:3].tolist(), 'time': t, 'standing_seconds': 0.0}}
        torque, support = self.control(t, q, v)
        if int(t*2+.0001) > self.last_log:
            self.last_log = int(t*2+.0001)
            print(f'{t:.2f} x={x:.3f} y={y:.3f} z={z:.3f} '
                  f'vx={v[0]:.3f} platform_feet={support.bit_count()}', file=sys.stderr)
        duration = round(self.standing_time(t), 2)
        if duration >= STANDING_SECONDS:
            print(f'Standing with both feet on platform for {duration:.2f} s', file=sys.stderr)
            return {'done': {'position': q[:3].tolist(), 'time': t, 'standing_seconds': duration}}
        if t > 25.0 or z < .43:
            return {'done': {'position': q[:3].tolist(), 'time': t, 'standing_seconds': 0.0}}
        return {'torque': torque[self.inverse_order].tolist()}


def run():
    lines = iter(sys.stdin)
    first_line = next(lines, None)
    if first_line is None:
        return
    initial = json.loads(first_line)
    navigator = Navigator(initial)
    try:
        navigator.select_profile(initial)
        for state in itertools.chain((initial,), map(json.loads, lines)):
            command = navigator.update(state)
            print(json.dumps(command, separators=(',', ':'), allow_nan=False), flush=True)
            if 'done' in command:
                break
    finally:
        navigator.preview.close()


if __name__ == '__main__':
    run()
