"""Local ALOHA ROS 2 joint control and registered RGB-D capture."""
from collections import deque
from dataclasses import dataclass
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def image_array(msg, dtype, channels=1):
    dtype = np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<")
    return np.ndarray(
        (msg.height, msg.width, channels), dtype=dtype, buffer=bytes(msg.data),
        strides=(msg.step, channels * dtype.itemsize, dtype.itemsize),
    ).copy()


@dataclass
class Frame:
    rgb: np.ndarray
    depth: np.ndarray
    k: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray
    stamps: np.ndarray

    def cloud(self):
        v, u = np.indices(self.depth.shape)
        x = (u - self.k[0, 2]) / self.k[0, 0]
        y = (v - self.k[1, 2]) / self.k[1, 1]
        xyz = np.stack((x, y, np.ones_like(x)), axis=-1) * self.depth[..., None]
        return xyz @ self.rotation.T + self.translation

    def save(self, path):
        np.savez_compressed(path, **vars(self))

    @classmethod
    def load(cls, path):
        with np.load(path) as data:
            return cls(**data)


class Aloha(Node):
    def __init__(self):
        super().__init__("aloha_rgbd_tabletop")
        self.joints = {}
        self.joint_time = 0
        self.tf = {}
        self.cameras = {}
        self.last_stamp = 0
        self.pub = self.create_publisher(String, "command", 10)
        self.create_subscription(JointState, "joint_states", self._joints, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "tf", self._tf, qos_profile_sensor_data)
        self.control_clients = {
            mode: self.create_client(Trigger, "control/" + mode)
            for mode in ("status", "position", "hold")
        }

    def _joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joint_time = stamp(msg.header)

    def _tf(self, msg):
        for transform in msg.transforms:
            if transform.header.frame_id.lstrip("/") == "mount":
                history = self.tf.setdefault(transform.child_frame_id.lstrip("/"), deque(maxlen=80))
                history.append(transform)

    def camera(self, name):
        if name in self.cameras:
            return
        rgb, depth = deque(maxlen=12), deque(maxlen=12)
        holder = {"rgb": rgb, "depth": depth}
        self.cameras[name] = holder
        self.create_subscription(Image, f"camera/{name}/image_raw", rgb.append, qos_profile_sensor_data)
        self.create_subscription(Image, f"camera/{name}_depth/image_raw", depth.append, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, f"camera/{name}/camera_info",
            lambda msg: holder.update(info=msg), qos_profile_sensor_data,
        )

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(0.015, max(0, deadline - time.monotonic())))

    def call(self, mode, timeout=5):
        client = self.control_clients[mode]
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError("Service unavailable: " + mode)
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f"Service {mode} failed: {result}")
        return result.message

    def frame(self, name="overhead_cam", after=0, timeout=8):
        self.camera(name)
        holder = self.cameras[name]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin(0.025)
            if "info" not in holder:
                continue
            for depth in reversed(holder["depth"]):
                t_depth = stamp(depth.header)
                if t_depth <= after or not holder["rgb"]:
                    break
                rgb = min(holder["rgb"], key=lambda msg: abs(stamp(msg.header) - t_depth))
                history = self.tf.get(depth.header.frame_id.lstrip("/"))
                if abs(stamp(rgb.header) - t_depth) > 15_000_000 or not history:
                    continue
                tf = min(history, key=lambda msg: abs(stamp(msg.header) - t_depth))
                if abs(stamp(tf.header) - t_depth) > 50_000_000:
                    continue
                if rgb.encoding != "rgb8" or depth.encoding != "32FC1":
                    raise ValueError(f"Unexpected encodings: {rgb.encoding}, {depth.encoding}")
                p, q = tf.transform.translation, tf.transform.rotation
                return Frame(
                    image_array(rgb, "u1", 3), image_array(depth, "f4")[..., 0],
                    np.array(holder["info"].k).reshape(3, 3),
                    Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                    np.array([p.x, p.y, p.z]),
                    np.array([stamp(rgb.header), t_depth, stamp(tf.header)]),
                )
        timing = {key: len(holder[key]) for key in ("rgb", "depth")}
        raise TimeoutError(f"No registered frame from {name}, counts {timing}, TF {list(self.tf)}")

    def send(self, op, **fields):
        self.last_stamp = max(self.last_stamp + 1, time.time_ns())
        self.pub.publish(String(data=json.dumps(dict(op=op, stamp_ns=self.last_stamp, **fields))))
