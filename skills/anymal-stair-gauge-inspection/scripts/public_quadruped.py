"""Direct client for public ROS quadruped command, odometry and RGB-D."""
import base64
import json
import os
from pathlib import Path
import time

from control_msgs.msg import DynamicJointState
from nav_msgs.msg import Odometry
import numpy as np
from PIL import Image as PILImage
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parent
EVIDENCE = Path(os.environ.get("ROBOT_EVIDENCE_DIR", ROOT / "evidence"))
JOINTS = [f"{leg}_{axis}" for axis in ("HAA", "HFE", "KFE") for leg in ("LF", "LH", "RF", "RH")]


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def rigid(tf):
    v, q = tf.translation, tf.rotation
    return np.array([v.x, v.y, v.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


class Robot:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("quadruped_public_skill")
        self.messages = {}
        self.frames = {}
        self.cameras = set()
        self.armed = False
        self.command_log = None
        self.subscribe(Clock, "/clock", "clock")
        self.subscribe(JointState, "/joint_states", "joints")
        self.subscribe(DynamicJointState, "/actuator_states", "actuators")
        self.subscribe(TFMessage, "/tf", "tf")
        self.subscribe(Odometry, "/base/odometry", "odom")
        self.pub = self.node.create_publisher(JointState, "/actuator_command", 1)

    def subscribe(self, cls, topic, key, qos=10):
        self.node.create_subscription(cls, topic, lambda msg: self.messages.__setitem__(key, msg), qos)

    def watch_camera(self, camera):
        if camera not in self.cameras:
            self.cameras.add(camera)
            prefix = f"/camera/{camera}"
            for cls, suffix, key in [(Image, "/image_raw", "rgb"),
                                      (Image, "/depth/image_raw", "depth"),
                                      (CameraInfo, "/camera_info", "info")]:
                def receive(msg, key=key):
                    stamp = ns(msg.header.stamp)
                    frames = self.frames.setdefault(camera, {})
                    if len(frames) > 12:
                        frames.pop(next(iter(frames)))
                    frames.setdefault(stamp, {})[key] = msg
                self.node.create_subscription(cls, prefix + suffix, receive, qos_profile_sensor_data)

    def wait(self, pred, timeout=5):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            val = pred()
            if val is not None:
                return val
            rclpy.spin_once(self.node, timeout_sec=0.025)
        raise TimeoutError("Timed out receiving public ROS feedback")

    def update(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=max(0.0, min(0.012, end - time.monotonic())))

    def ready(self):
        self.wait(lambda: True if {"clock", "joints", "actuators", "tf", "odom"} <= self.messages.keys() else None)

    def q(self):
        msg = self.messages["joints"]
        by_name = dict(zip(msg.name, msg.position))
        return np.array([by_name[name] for name in JOINTS])

    def state(self, after=-1):
        def match():
            j = self.messages.get("joints")
            o = self.messages.get("odom")
            if j and o and ns(j.header.stamp) > after and ns(j.header.stamp) == ns(o.header.stamp):
                p, r = o.pose.pose.position, o.pose.pose.orientation
                v, w = o.twist.twist.linear, o.twist.twist.angular
                return dict(stamp=ns(j.header.stamp), pos=np.array([p.x,p.y,p.z]),
                            rot=Rotation.from_quat([r.x,r.y,r.z,r.w]).as_matrix(),
                            v=np.array([v.x,v.y,v.z]), omega=np.array([w.x,w.y,w.z]),
                            q=self.q(), dq=np.array([j.velocity[j.name.index(n)] for n in JOINTS]))
        return self.wait(match, timeout=1.0)

    def actuator(self, name):
        msg = self.messages["actuators"]
        value = msg.interface_values[msg.joint_names.index(name)]
        return dict(zip(value.interface_names, value.values))

    def tf(self, child):
        return next(rigid(t.transform) for t in self.messages["tf"].transforms if t.child_frame_id == child)

    def service(self, action):
        client = self.node.create_client(Trigger, f"/control/{action}")
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise TimeoutError(action)
            result = client.call_async(Trigger.Request())
            self.wait(lambda: result.result() if result.done() else None)
            if not result.result().success:
                raise RuntimeError(result.result().message)
            self.armed = action == "enable"
            print(f"control {action}: {result.result().message}", flush=True)
            self.update(0.09)
        finally:
            self.node.destroy_client(client)

    def send(self, names, values):
        stamp = self.messages["clock"].clock
        msg = JointState(name=list(names), position=list(values))
        msg.header.stamp = stamp
        self.pub.publish(msg)
        if self.command_log:
            self.command_log.write(json.dumps([ns(stamp), names, list(values)]) + "\n")

    def snapshot(self, label, camera="scene_overview", save=True):
        self.watch_camera(camera)
        after = ns(self.messages["clock"].clock)
        def complete():
            for stamp, frames in reversed(self.frames.get(camera, {}).items()):
                if stamp >= after and frames.keys() >= {"rgb", "depth", "info"}:
                    return stamp, frames
        stamp, messages = self.wait(complete, timeout=8)
        info = messages["info"]
        rgb = np.frombuffer(messages["rgb"].data, np.uint8).reshape(info.height, info.width, 3)
        depth = np.frombuffer(messages["depth"].data, dtype="<f4").reshape(info.height, info.width)
        cam_p, cam_r = self.tf(info.header.frame_id)
        base_p, base_r = self.tf("base")
        result = dict(rgb=rgb, depth=depth, k=np.array(info.k).reshape(3, 3),
                      cam_p=cam_p, cam_r=cam_r, base_p=base_p, base_r=base_r, q=self.q(),
                      stamp=stamp)
        if save:
            key = EVIDENCE / f"{label}_{camera}"
            np.savez_compressed(key.with_suffix(".npz"), **result)
            photo = key.with_suffix(".jpg")
            PILImage.fromarray(rgb).save(photo, quality=84)
            key.with_suffix(".b64").write_bytes(base64.b64encode(photo.read_bytes()))
        return result

    def close(self):
        try:
            if self.armed:
                self.service("stop")
        finally:
            self.node.destroy_node()
            rclpy.shutdown()


def cloud(data):
    depth = data["depth"]
    y, x = np.mgrid[:depth.shape[0], :depth.shape[1]]
    k = data["k"]
    xyz = np.stack([(x - k[0, 2]) * depth / k[0, 0],
                    (y - k[1, 2]) * depth / k[1, 1], depth], axis=-1)
    return xyz @ data["cam_r"].T + data["cam_p"]


if __name__ == "__main__":
    import sys
    robot = Robot()
    try:
        robot.ready()
        if sys.argv[1] == "stop":
            robot.service("stop")
        else:
            data = robot.snapshot(sys.argv[1], sys.argv[2] if len(sys.argv)>2 else "scene_overview")
            print("camera", data["cam_p"], "base", data["base_p"], "range", np.nanmin(data["depth"]), np.nanmax(data["depth"]))
            print(robot.state())
    finally:
        robot.close()
