from collections import deque
import threading

import mujoco as mj
import numpy as np
from scipy import ndimage
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

CAMERAS = ('front_rgbd', 'down_rgbd', 'left_wrist_rgbd', 'right_wrist_rgbd')
OPTICAL = np.diag([1., -1., -1.])


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class G1RgbdObservation:
    """Read only public observations and place them in the contact-odometry frame."""
    def __init__(self, workspace, io, *, front_camera='front_rgbd'):
        from pathlib import Path
        workspace = Path(workspace)
        self.io = io
        self.model = mj.MjModel.from_xml_path(str(workspace / 'robot/scene.xml'))
        self.data = mj.MjData(self.model)
        self.qa = [int(self.model.joint(a['joint']).qposadr[0]) for a in io.actuators]
        self.pads = [[self.model.geom(f'{side}_foot_pad_{i}').id for i in range(4)]
                     for side in ('left', 'right')]
        self.pelvis = self.model.body('pelvis').id
        self.history = deque(maxlen=180)
        self.images = {k: {} for k in CAMERAS}
        self.info = {}
        self.pair = {}
        self.lidar = None
        self.feet = None
        self.ros_context = Context()
        rclpy.init(context=self.ros_context)
        self.node = Node('g1_mobile_public_vision', context=self.ros_context)
        self.subs = {}
        self.active = (front_camera,)
        self.subscribe(front_camera)
        self.node.create_subscription(PointCloud2, '/lidar/points', self.scan, qos_profile_sensor_data)
        self.node.create_subscription(JointState, '/foot/contact_force',
                                      self.foot, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor(context=self.ros_context)
        self.executor.add_node(self.node)
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.spin, daemon=True)
        io.add_observer(self.remember)
        self.thread.start()

    def subscribe(self, name):
        if name in self.subs:
            return
        base = '/camera/' + name
        self.subs[name] = [
            self.node.create_subscription(CameraInfo, base + '/camera_info',
                                          lambda msg: self.info.update({name: tuple(msg.k)}),
                                          qos_profile_sensor_data),
            self.node.create_subscription(Image, base + '/image_raw',
                                          lambda msg: self.image(name, 'rgb', msg),
                                          qos_profile_sensor_data),
            self.node.create_subscription(Image, base + '/depth/image_raw',
                                          lambda msg: self.image(name, 'depth', msg),
                                          qos_profile_sensor_data),
        ]

    def spin(self):
        while not self.done.is_set():
            self.executor.spin_once(timeout_sec=.05)

    def close(self):
        self.done.set()
        self.thread.join(1.)
        self.executor.shutdown(timeout_sec=1.)
        self.node.destroy_node()
        self.ros_context.shutdown()

    def remember(self, snapshot):
        s = snapshot['state']
        if s is not None and snapshot['fresh']:
            self.history.append(s)

    def foot(self, msg):
        values = dict(zip(msg.name, msg.effort or msg.position))
        if 'left' in values and 'right' in values:
            self.feet = ns(msg.header.stamp), [values['left'], values['right']]

    def image(self, name, kind, msg):
        stamp = ns(msg.header.stamp)
        slots = self.images[name]
        slots.setdefault(stamp, {})[kind] = msg
        if len(slots[stamp]) == 2:
            self.pair[name] = stamp, slots[stamp]['rgb'], slots[stamp]['depth']
        if len(slots) > 12:
            slots.pop(min(slots))

    def scan(self, msg):
        self.lidar = msg

    def matching(self, stamp):
        history = self.history.copy()
        if not history:
            return None
        state = min(history, key=lambda s: abs(s.stamp_ns - stamp))
        return state if abs(state.stamp_ns - stamp) <= 35_000_000 else None

    def pose(self, state):
        self.data.qpos[:] = self.model.key('stand').qpos
        self.data.qpos[:3] = [0., 0., 0.]
        self.data.qpos[3:7] = [1., 0., 0., 0.]
        self.data.qpos[self.qa] = state.q
        mj.mj_kinematics(self.model, self.data)
        sole_z = np.mean(self.data.geom_xpos[self.pads], axis=1) @ state.rotation[2]
        radii = self.model.geom_size[np.asarray(self.pads), 0].mean(axis=1)
        if state.support_count == 2:
            height = -float(np.mean(sole_z - radii))
        else:
            height = -float(np.min(sole_z - radii))
        return np.r_[state.xy, height]

    def frame(self, name):
        if name not in self.pair or name not in self.info:
            return None
        stamp, rgb_msg, depth_msg = self.pair[name]
        if rgb_msg.encoding != 'rgb8' or depth_msg.encoding != '32FC1':
            raise ValueError(f'Unexpected image encoding for {name}')
        state = self.matching(stamp)
        if state is None:
            return None
        xyz = self.pose(state)
        mj.mj_camlight(self.model, self.data)
        cam = self.model.camera(name).id
        rotation = state.rotation @ self.data.cam_xmat[cam].reshape(3, 3) @ OPTICAL
        origin = xyz + state.rotation @ self.data.cam_xpos[cam]
        rgb = np.frombuffer(rgb_msg.data, dtype='u1').reshape(rgb_msg.height, rgb_msg.step)
        rgb = rgb[:, :rgb_msg.width*3].reshape(rgb_msg.height, rgb_msg.width, 3)
        depth = np.frombuffer(depth_msg.data, dtype='<f4').reshape(depth_msg.height, depth_msg.step//4)
        return stamp, rgb, depth[:, :depth_msg.width], self.info[name], rotation, origin

    @staticmethod
    def cloud(frame, y, x):
        _, _, depth, k, rotation, origin = frame
        d = depth[y, x]
        opt = np.column_stack(((x-k[2])*d/k[0], (y-k[5])*d/k[4], d))
        return opt @ rotation.T + origin

    def scan_cloud(self, now_ns):
        msg = self.lidar
        if msg is None:
            return None
        stamp = ns(msg.header.stamp)
        if not 0 <= now_ns - stamp <= 600_000_000:
            return None
        state = self.matching(stamp)
        if state is None:
            return None
        fields = {f.name: f.offset for f in msg.fields}
        if not all(k in fields for k in 'xyz'):
            return None
        dt = np.dtype({'names': list('xyz'), 'formats': ['<f4']*3,
                       'offsets': [fields[k] for k in 'xyz'], 'itemsize': msg.point_step})
        packed = np.frombuffer(msg.data, dtype=dt)
        points = np.column_stack([packed[k] for k in 'xyz'])
        points = points[np.isfinite(points).all(axis=1)]
        root = self.pose(state)
        origin = root + state.rotation @ self.data.site('lidar_mount').xpos
        return stamp, origin, points @ state.rotation.T + origin

    def detect(self, frame, color, near=None):
        _, rgb, depth, _, _, _ = frame
        r, g, b = rgb.astype(np.float32).transpose(2, 0, 1)
        if color == 'red':
            mask = (r > 60) & (r > 1.6*g) & (r > 1.45*b)
        else:
            mask = (b > 55) & (b > 1.55*r) & (b > 1.18*g)
        mask &= np.isfinite(depth) & (depth > .045) & (depth < 8.)
        labels, _ = ndimage.label(mask)
        counts = np.bincount(labels.ravel())
        counts[0] = 0
        proposals = []
        for index in np.argsort(counts)[-5:][::-1]:
            if counts[index] < (14 if color == 'red' else 22):
                break
            y, x = np.where(labels == index)
            cloud = self.cloud(frame, y, x)
            midpoint = np.median(cloud, axis=0)
            if midpoint[2] < .15 and near is None:
                continue
            if near is not None and np.linalg.norm(midpoint - near) > .18:
                continue
            proposals.append((cloud, midpoint, (y, x)))
        if not proposals:
            return None
        if near is not None:
            return min(proposals, key=lambda rec: np.linalg.norm(rec[1] - near))
        return proposals[0]

    def tabletop(self, frame, object_xy, z_cap):
        depth = frame[2]
        y, x = np.mgrid[0:depth.shape[0]:3, 0:depth.shape[1]:3]
        good = np.isfinite(depth[y, x]) & (depth[y, x] > .05)
        points = self.cloud(frame, y[good], x[good])
        near = np.linalg.norm(points[:, :2] - object_xy, axis=1) < .60
        points = points[near & (points[:, 2] > .27) & (points[:, 2] < z_cap + .025)]
        if len(points) < 35:
            return None
        hist, edges = np.histogram(points[:, 2], bins=np.arange(.25, 1.41, .012))
        i = int(np.argmax(hist))
        if hist[i] < 18:
            return None
        z = (edges[i] + edges[i+1])/2
        surface = points[np.abs(points[:, 2] - z) < .025]
        return float(np.median(surface[:, 2])), surface


def fit_cylinder(cloud, support):
    """Infer dimensions from visible top and the independently observed source plane."""
    z = float(np.quantile(cloud[:,2], .96))
    top = cloud[cloud[:,2] > z - .012,:2]
    if len(top) < 14:
        return None
    extrema = np.quantile(top,[.04,.96],axis=0)
    radius = float(np.max(extrema[1]-extrema[0])*.55)
    height = z - support
    if not .012 <= radius <= .075 or not .044 <= height <= .195:
        return None
    return np.r_[extrema.mean(axis=0),support+height/2], radius, height
