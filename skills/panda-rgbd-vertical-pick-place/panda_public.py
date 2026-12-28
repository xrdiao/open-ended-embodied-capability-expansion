"""Use the public Panda ROS interfaces and the standalone robot model."""
import json
import time
from collections import deque
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

ROOT = Path.cwd()
JOINTS = [f"joint{i}" for i in range(1, 8)]
CAMERAS = ("overhead", "oblique")

def stamp(message):
    t = message.header.stamp
    return t.sec * 10**9 + t.nanosec

def xyz(v):
    return np.array([v.x, v.y, v.z])

def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()

def image_array(message, dtype, channels=1):
    rows = np.frombuffer(message.data, dtype=dtype).reshape(message.height, -1)
    return rows[:, :message.width * channels].reshape(message.height, message.width, channels).copy()

class GripLost(RuntimeError):
    """Feedback indicates that a carried object has slipped."""


class PandaNode(Node):
    def __init__(self, cameras=CAMERAS):
        super().__init__("tidy_public_client")
        self.q = self.dq = self.hand = self.gripper = None
        self.joint_ns = 0
        self.cam_tf = {name: deque(maxlen=256) for name in cameras}
        self.cameras = cameras
        self.rgb = {}
        self.depth = {}
        self.info = {}
        self.frames = {}
        self.last_command = 0
        self.pub = self.create_publisher(String, "/command", 10)
        self.control_clients = {name: self.create_client(Trigger, f"/control/{name}")
                         for name in ("position", "status", "hold")}
        self.subscribe(JointState, "/joint_states", self.on_joint)
        self.subscribe(JointState, "/gripper_state", self.on_gripper)
        self.subscribe(TFMessage, "/tf", self.on_tf)
        for name in cameras:
            self.subscribe(Image, f"/camera/{name}/image_raw",
                           lambda msg, key=name: self.on_image(key, msg, True))
            self.subscribe(Image, f"/camera/{name}_depth/image_raw",
                           lambda msg, key=name: self.on_image(key, msg, False))
            self.subscribe(CameraInfo, f"/camera/{name}/camera_info",
                           lambda msg, key=name: self.info.update({key: np.array(msg.k).reshape(3, 3)}))

    def subscribe(self, message_type, topic, callback):
        self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)

    def on_joint(self, msg):
        indices = {name: i for i, name in enumerate(msg.name)}
        ii = [indices[name] for name in JOINTS]
        self.q = np.array(msg.position)[ii]
        self.dq = np.array(msg.velocity)[ii]
        self.joint_ns = stamp(msg)

    def on_gripper(self, msg):
        self.gripper = [float(msg.position[0]), float(msg.effort[0]) if msg.effort else None]

    def on_tf(self, msg):
        for transform in msg.transforms:
            name = transform.child_frame_id
            t = transform.transform
            if name == "hand":
                self.hand = xyz(t.translation), rotation(t.rotation)
            elif name.endswith("_optical") and name[:-8] in self.cam_tf:
                self.cam_tf[name[:-8]].append((stamp(transform), xyz(t.translation), rotation(t.rotation)))

    def on_image(self, name, msg, is_rgb):
        queue = self.rgb if is_rgb else self.depth
        queue[name] = msg
        a, b = self.rgb.get(name), self.depth.get(name)
        if a is not None and b is not None and stamp(a) == stamp(b):
            self.frames[name] = stamp(a), a, b

    def wait(self, predicate, seconds=12):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError("Public feedback timeout")
            rclpy.spin_once(self, timeout_sec=0.04)

    def service(self, name):
        client = self.control_clients[name]
        if not client.wait_for_service(timeout_sec=5):
            raise TimeoutError(f"Missing /control/{name}")
        future = client.call_async(Trigger.Request())
        self.wait(future.done)
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        return response.message

    def send(self, op, **fields):
        now = max(time.time_ns(), self.last_command + 1)
        self.last_command = now
        self.pub.publish(String(data=json.dumps(dict(stamp_ns=now, op=op, **fields))))

    def snapshot(self, prefix=None, after_ns=0, *, joint_target=None, carrying=None):
        """Capture source-paired frames, optionally streaming a checked hold target.

        In position mode, supplying the current joint target keeps the command
        watchdog fed while ROS frames arrive. Save returned frames after the
        critical motion phase to keep disk latency out of the control window.
        """
        if joint_target is not None and prefix is not None:
            raise ValueError("Save snapshots outside the position tracking window")
        if carrying is not None and joint_target is None:
            raise ValueError("A carrying threshold requires a joint target")
        target = None if joint_target is None else np.asarray(joint_target).tolist()
        next_send = 0.

        def ready():
            nonlocal next_send
            if target is not None:
                now = time.monotonic()
                if now >= next_send:
                    self.send("joint", q=target)
                    next_send = now + 0.05
                self.check_feedback(carrying)
            minimum = max(after_ns, time.time_ns() - 2_000_000_000)
            return all(name in self.frames and self.frames[name][0] > minimum
                       and name in self.info
                       and any(abs(t[0] - self.frames[name][0]) <= 300_000_000
                               for t in self.cam_tf[name]) for name in self.cameras)
        self.wait(ready)
        output = {}
        for name in self.cameras:
            ns, rgb, depth = self.frames[name]
            tf_ns, origin, orient = min(self.cam_tf[name], key=lambda x: abs(x[0] - ns))
            if abs(tf_ns - ns) > 300_000_000:
                raise RuntimeError(f"No nearby {name} camera TF")
            color = image_array(rgb, np.uint8, 3)
            z = image_array(depth, ">f4" if depth.is_bigendian else "<f4")[..., 0]
            frame = dict(rgb=color, depth=z, k=self.info[name], origin=origin, orient=orient,
                         stamp_ns=ns, tf_stamp_ns=tf_ns)
            output[name] = frame
        if prefix is not None:
            save_snapshot(prefix, output)
        return output

    def check_feedback(self, carrying):
        if time.time_ns() - self.joint_ns > 450_000_000:
            raise TimeoutError("Joint feedback is stale")
        if carrying is not None and self.gripper[0] < carrying:
            raise GripLost(f"Grip width fell to {self.gripper[0]:.4f} m")

    def stream(self, target, seconds, width=None, carrying=None):
        start = time.monotonic()
        next_send = start
        while time.monotonic() - start < seconds:
            now = time.monotonic()
            if now >= next_send:
                self.send("joint", q=np.asarray(target).tolist())
                if width is not None:
                    self.send("gripper_width", width_m=float(width))
                next_send = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.009)
            self.check_feedback(carrying)

    def move(self, targets, settle=0.48, carrying=None, step_seconds=0.12, interpolation=1,
             joint_rate=None):
        """Stream checked samples, optionally timing by the largest joint increment."""
        previous = self.q.copy()
        for target in targets:
            duration = step_seconds
            if joint_rate is not None:
                duration = max(.048, float(np.max(np.abs(target - previous))) / joint_rate)
            for command in np.linspace(previous, target, interpolation + 1)[1:]:
                self.stream(command, duration / interpolation, carrying=carrying)
            previous = target
            if np.max(np.abs(target - self.q)) > 0.15:
                self.stream(target, 0.55, carrying=carrying)
                if np.max(np.abs(target - self.q)) > 0.13:
                    raise RuntimeError(f"Joint tracking error {np.max(np.abs(target-self.q)):.3f} rad")
        self.stream(targets[-1], settle, carrying=carrying)
        if np.max(np.abs(targets[-1] - self.q)) > 0.035:
            self.stream(targets[-1], 0.8, carrying=carrying)
        error = float(np.max(np.abs(targets[-1] - self.q)))
        if error > 0.035:
            raise RuntimeError(f"Final joint tracking error {error:.3f} rad")

def save_snapshot(prefix, frames):
    """Persist public RGB-D frames after acquisition."""
    for name, frame in frames.items():
        np.savez_compressed(f"{prefix}_{name}.npz", **frame)
        PILImage.fromarray(frame["rgb"]).save(f"{prefix}_{name}.jpg", quality=91)


def cloud(frame):
    v, u = np.indices(frame["depth"].shape)
    d = frame["depth"]
    k = frame["k"]
    rays = np.stack(((u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1],
                     np.ones_like(d)), axis=-1)
    return (rays * d[..., None]) @ frame["orient"].T + frame["origin"]

class PandaGeometry:
    PAD_Z = 0.1029

    def __init__(self):
        m = mujoco.MjModel.from_xml_path(str(ROOT / "robot/panda.xml"))
        self.model = m
        self.data = mujoco.MjData(m)
        self.hand = m.body("hand").id
        self.lower = m.jnt_range[:7, 0] + 0.004
        self.upper = m.jnt_range[:7, 1] - 0.004
        self.vertices = {}
        for i in range(m.ngeom):
            if m.geom_group[i] != 3 or m.geom_bodyid[i] <= 2:
                continue
            if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = m.geom_dataid[i]
                start = m.mesh_vertadr[mesh]
                self.vertices[i] = m.mesh_vert[start:start + m.mesh_vertnum[mesh]].copy()
            else:
                signs = np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1).T
                self.vertices[i] = signs * m.geom_size[i]

    def fk(self, q, width=0.08):
        self.data.qpos[:7] = q
        self.data.qpos[7:9] = width / 2
        mujoco.mj_kinematics(self.model, self.data)
        return self.data.xpos[self.hand].copy(), self.data.xmat[self.hand].reshape(3, 3).copy()

    def pad(self, q):
        center, orient = self.fk(q)
        return center + orient[:, 2] * self.PAD_Z

    def bottom(self, q, width):
        self.fk(q, width)
        return min(float(np.min(v @ self.data.geom_xmat[i].reshape(3, 3)[2]
                                + self.data.geom_xpos[i, 2])) for i, v in self.vertices.items())

    def pose(self, pad, opening_angle, seed):
        y = np.array([np.cos(opening_angle), np.sin(opening_angle), 0.0])
        z = np.array([0.0, 0.0, -1.0])
        orient = np.column_stack((np.cross(y, z), y, z))
        return self.oriented_pose(pad, orient, seed)

    def oriented_pose(self, pad, orient, seed):
        """Solve for a fingertip centre and a proper hand rotation in mount."""
        wrist = np.asarray(pad) - orient[:, 2] * self.PAD_Z
        seed = np.clip(seed, self.lower, self.upper)

        def residual(q):
            pos, rot = self.fk(q)
            angular = Rotation.from_matrix(orient @ rot.T).as_rotvec()
            return np.r_[4 * (pos - wrist), angular, 0.009 * (q - seed)]

        result = least_squares(residual, seed, bounds=(self.lower, self.upper),
                               max_nfev=85, ftol=2e-6, xtol=2e-6, gtol=2e-6)
        err = residual(result.x)
        if np.linalg.norm(err[:3]) > 0.005 or np.linalg.norm(err[3:6]) > 0.015:
            raise ValueError(f"Unreachable pad {np.round(pad, 4)}: residual {np.round(err[:6], 4)}")
        return result.x

    def direct(self, start, end, min_z=0.002, width=0.08, step=0.04):
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / step)))
        path = np.linspace(start, end, steps + 1)[1:]
        for q in path:
            clearance = self.bottom(q, width)
            if clearance < min_z:
                raise ValueError(f"Model link/table clearance {clearance:.4f} < {min_z:.4f}")
        return path

    def linear(self, start, goal, angle, min_z, width=0.08):
        y = np.array([np.cos(angle), np.sin(angle), 0.0])
        z = np.array([0.0, 0.0, -1.0])
        orient = np.column_stack((np.cross(y, z), y, z))
        return self.oriented_linear(start, goal, orient, min_z, width)

    def oriented_linear(self, start, goal, orient, min_z, width=0.08):
        """Solve and sample a line with a constant supplied hand orientation."""
        initial = self.pad(start)
        n = max(1, int(np.ceil(np.linalg.norm(np.asarray(goal) - initial) / 0.018)))
        path = []
        q = start
        for point in np.linspace(initial, goal, n + 1)[1:]:
            next_q = self.oriented_pose(point, orient, q)
            path.extend(self.direct(q, next_q, min_z, width))
            q = next_q
        return np.asarray(path)

def capture(prefix):
    rclpy.init()
    node = PandaNode()
    try:
        node.wait(lambda: node.q is not None and node.hand is not None and node.gripper is not None)
        print(node.service("status"))
        geometry = PandaGeometry()
        print(json.dumps(dict(joints=node.q.tolist(), gripper=node.gripper,
                              hand=node.hand[0].tolist(), fk=geometry.fk(node.q)[0].tolist(),
                              pad=geometry.pad(node.q).tolist(), clearance=geometry.bottom(node.q, 0.08))))
        for name, frame in node.snapshot(prefix).items():
            print(name, frame["stamp_ns"], frame["tf_stamp_ns"], frame["origin"], frame["k"])
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    import sys
    capture(sys.argv[1])
