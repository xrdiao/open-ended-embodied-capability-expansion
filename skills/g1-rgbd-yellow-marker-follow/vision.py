"""Synchronized ROS RGB-D marker localization in the local odometry frame."""
from collections import OrderedDict
from dataclasses import dataclass
import math
import time

import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1000000000 + stamp.nanosec


def xyz(vector):
    return np.array([vector.x, vector.y, vector.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def image_array(msg, dtype, channels):
    return np.ndarray((msg.height, msg.width, channels), dtype=dtype, buffer=msg.data,
                      strides=(msg.step, dtype.itemsize*channels, dtype.itemsize))


@dataclass
class Frame:
    t: float
    xy: np.ndarray
    yaw: float
    pitch: float
    marker: object
    area: int
    pixel: object
    rgb: np.ndarray
    free: list


class Vision(Node):
    def __init__(self):
        super().__init__('g1_marker_follower')
        self.images = [OrderedDict(), OrderedDict()]
        self.info = None
        self.odom = None
        self.frame = None
        self.used = None
        self.previous_pixel = None
        self.previous_time = -math.inf
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        for slot, name in enumerate(('color', 'depth')):
            self.create_subscription(Image, f'/camera/{name}/image_raw',
                                     lambda msg, i=slot: self.cache(i, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        self.odom = msg

    def on_info(self, msg):
        self.info = msg

    def cache(self, slot, msg):
        samples = self.images[slot]
        key = stamp_ns(msg)
        samples[key] = msg
        while len(samples) > 6:
            samples.popitem(last=False)

    def transform(self, child, stamp):
        try:
            return self.tf.lookup_transform(self.odom.header.frame_id, child, stamp).transform
        except TransformException:
            return None

    def update(self):
        if self.info is None or self.odom is None:
            return
        keys = self.images[0].keys() & self.images[1].keys()
        if not keys:
            return
        key = max(keys)
        if key == self.used:
            return
        color, depth = (images[key] for images in self.images)
        stamp = Time.from_msg(color.header.stamp)
        camera = self.transform(color.header.frame_id, stamp)
        base = self.transform(self.odom.child_frame_id, stamp)
        if camera is None or base is None:
            return
        cr = rotation(camera.rotation)
        center = xyz(camera.translation)
        origin = xyz(base.translation)
        yaw = rotation(base.rotation).as_euler('zyx')[0]
        axis = cr.apply([0, 0, 1])
        pitch = math.atan2(-axis[2], math.hypot(*axis[:2]))
        rgb = image_array(color, np.dtype('u1'), 3)
        z = image_array(depth, np.dtype('>f4' if depth.is_bigendian else '<f4'), 1)[..., 0]
        fx, fy, cx, cy = self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5]

        # Subsample depth, reject the floor and robot, and check three swept corridors.
        v, u = np.mgrid[2:z.shape[0]:5, 2:z.shape[1]:5]
        d = z[v, u]
        good = np.isfinite(d) & (d > .38) & (d < 3.2)
        points = cr.apply(np.column_stack(((u[good]-cx)*d[good]/fx,
                                          (v[good]-cy)*d[good]/fy, d[good]))) + center - origin
        points = points[(points[:,2] > -.60) & (points[:,2] < .55)]
        free = []
        for offset in (-.55, 0., .55):
            c, s = math.cos(yaw+offset), math.sin(yaw+offset)
            x = points[:,0]*c + points[:,1]*s
            y = -points[:,0]*s + points[:,1]*c
            lane = x[(x > .32) & (np.abs(y) < .32)]
            free.append(float(np.partition(lane, 3)[3]) if len(lane) >= 4 else 3.2)

        red, green, blue = rgb.astype(np.int16).transpose(2, 0, 1)
        yellow = ((red >= 77) & (green >= 61) & (red-blue >= 33) & (green-blue >= 25)
                  & (green*100 >= red*51) & (green*100 <= red*118))
        labels, count = ndimage.label(yellow)
        areas = np.bincount(labels.ravel(), minlength=count+1)
        areas[0] = 0
        candidates = np.flatnonzero(areas >= 18)
        marker, pixel, area = None, None, 0
        t = key * 1e-9
        best = -1.
        for i in candidates:
            ys, xs = np.nonzero(labels == i)
            depths = z[ys, xs]
            valid = np.isfinite(depths)
            if np.count_nonzero(valid) < 10:
                continue
            d = float(np.median(depths[valid]))
            use = valid & (np.abs(depths-d) < .22)
            if np.count_nonzero(use) < 10:
                continue
            u0, v0 = float(np.median(xs[use])), float(np.median(ys[use]))
            world = cr.apply([(u0-cx)*d/fx, (v0-cy)*d/fy, d]) + center
            score = math.sqrt(areas[i])
            if self.previous_pixel is not None and t-self.previous_time < .55:
                score /= 1. + math.dist((u0, v0), self.previous_pixel)/100.
            if score > best:
                marker, pixel, area, best = world, (u0, v0), int(areas[i]), score
        if pixel is not None:
            self.previous_pixel, self.previous_time = pixel, t
        self.used = key
        self.frame = Frame(t, origin[:2], yaw, pitch, marker, area, pixel, rgb.copy(), free)

    def spin(self, executor, stop):
        while not stop.is_set():
            executor.spin_once(timeout_sec=.025)
            self.update()

