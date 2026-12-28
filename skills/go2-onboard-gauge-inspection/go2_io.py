"""Source-aligned ROS client for the public Go2 effort contract."""
from collections import defaultdict
from pathlib import Path
from time import monotonic
import json
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as SENSOR
from rosgraph_msgs.msg import Clock
from control_msgs.msg import DynamicJointState
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from contact_odometry import ContactOdometry, Go2FootKinematics
from policy import AXES, LEGS, NAMES, leg_major_effort

AXIS_MAJOR = [f"{leg}_{axis}" for axis in AXES for leg in LEGS]


def stamp(value):
    return value.sec * 1_000_000_000 + value.nanosec


def xyz(value):
    return np.array([value.x, value.y, value.z])


def named(message, names, field):
    pairs = dict(zip(message.name, getattr(message, field), strict=True))
    result = np.array([pairs[name] for name in names])
    if not np.all(np.isfinite(result)):
        raise ValueError(f"Nonfinite {field}")
    return result


def actuator_feedback(message):
    return {name: dict(zip(value.interface_names, value.values, strict=True))
            for name, value in zip(message.joint_names, message.interface_values, strict=True)}


def zero_effort_audit(messages, after_ns):
    """Inspect fresh DynamicJointState samples independently of the odometry epoch."""
    rows = []
    for ns, message in sorted(messages.items()):
        if ns <= after_ns:
            continue
        feedback = actuator_feedback(message)
        if not all(name in feedback and {"command", "effort"} <= feedback[name].keys()
                   for name in NAMES):
            continue
        command = np.asarray([feedback[name]["command"] for name in NAMES])
        effort = np.asarray([feedback[name]["effort"] for name in NAMES])
        if np.isfinite(command).all() and np.isfinite(effort).all():
            rows.append({"stamp_ns": ns, "max_abs_command": float(np.max(np.abs(command))),
                         "max_abs_effort": float(np.max(np.abs(effort)))})
    confirmed = len(rows) >= 3 and all(max(r["max_abs_command"], r["max_abs_effort"]) < 1e-6
                                       for r in rows[-3:])
    return confirmed, rows


class Go2IO(Node):
    def __init__(self, workspace, evidence, *, max_gap_s=.125, state_queue_depth=12, sensor_queue_depth=5, recover_idle_gap=False):
        super().__init__("public_go2_inspection")
        self.workspace, self.evidence = Path(workspace), Path(evidence)
        self.epoch = uuid.uuid4().hex
        self.clock, self.last_command = 0, 0
        self.tf, self.sensors = {}, defaultdict(dict)
        self.arrived, self.latest = float("-inf"), None
        self.enabled, self.enabled_seq, self.owned = None, 0, False
        self.stop_report = None
        self.buffers = defaultdict(dict)
        self.lidar = None
        self.transforms = {}
        self.pub = self.create_publisher(JointState, "/actuator_command", 10)
        self.enable_client = self.create_client(Trigger, "/control/enable")
        self.stop_client = self.create_client(Trigger, "/control/stop")
        self.capture_clients = {}
        interface = json.loads((self.workspace / "interface.json").read_text())
        for target, service in interface.get("capture_services", {}).items():
            self.capture_clients[target] = self.create_client(Trigger, service)
        info = {a["name"]: a for a in interface["actuators"]}
        self.joint_names = [info[n]["joint"] for n in AXIS_MAJOR]
        self.kin = Go2FootKinematics(self.workspace / "robot/go2.xml",
                                    [info[n]["joint"] for n in AXIS_MAJOR], list(LEGS))
        self.bounds = np.array([info[n]["command_range"] for n in NAMES])
        self.odom_options = dict(force_on_n=6., force_off_n=3., max_gap_s=max_gap_s)
        self.recover_idle_gap = recover_idle_gap
        self.odom = ContactOdometry(**self.odom_options)
        self.create_subscription(Clock, "/clock", self._receive_clock, state_queue_depth)
        self.create_subscription(Bool, "/control/enabled", self._enabled, 10)
        high_rate_sensor = QoSProfile(depth=sensor_queue_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
        for key, topic, cls, qos in [
            ("joint", "/joint_states", JointState, state_queue_depth),
            ("act", "/actuator_states", DynamicJointState, state_queue_depth),
            ("imu", "/imu/data_raw", Imu, high_rate_sensor),
            ("feet", "/foot/contact_force", JointState, high_rate_sensor),
        ]:
            self.create_subscription(cls, topic, lambda msg, k=key: self._sample(k,msg), qos)
        self.create_subscription(TFMessage, "/tf", self._poses, 10)
        self.create_subscription(TFMessage, "/tf_static", self._poses, 10)
        self.create_subscription(PointCloud2, "/lidar/points", self._lidar, SENSOR)
        for cam in ("front", "down"):
            for key, cls, suffix in (
                ("rgb", Image, "image_raw"), ("depth", Image, "depth/image_raw"),
                ("info", CameraInfo, "camera_info"),
            ):
                self.create_subscription(cls, f"/camera/{cam}_rgbd/{suffix}",
                    lambda msg,c=cam,k=key: self._image(c,k,msg), SENSOR)
        self.pose_history = {}
        self.fault = None
        self.steps = 0

    def _receive_clock(self, msg):
        ns = stamp(msg.clock)
        if ns < self.clock and self.clock - ns > 100_000_000:
            self.fault = "simulation clock reset"
        self.clock = max(self.clock, ns)

    def _enabled(self, msg):
        self.enabled = msg.data
        self.enabled_seq += 1

    def _sample(self, key, msg):
        buffer = self.sensors[key]
        buffer[stamp(msg.header.stamp)] = msg
        while len(buffer) > 35:
            buffer.pop(next(iter(buffer)))

    def _poses(self, msg):
        for item in msg.transforms:
            if item.header.frame_id != "base_link":
                continue
            p, r = item.transform.translation, item.transform.rotation
            self.transforms[item.child_frame_id] = (
                xyz(p), Rotation.from_quat([r.x,r.y,r.z,r.w]).as_matrix())

    def _image(self, cam, key, msg):
        frames = self.buffers[cam]
        ns = stamp(msg.header.stamp)
        frames.setdefault(ns, {})[key] = msg
        while len(frames) > 12:
            frames.pop(next(iter(frames)))

    def _lidar(self, msg):
        self.lidar = msg

    def spin(self, duration=.008):
        rclpy.spin_once(self, timeout_sec=duration)

    def update(self):
        shared = set.intersection(*(set(self.sensors[k]) for k in ("joint","imu","feet","act")))
        if self.latest is not None:
            shared = {ns for ns in shared if ns > self.latest["stamp_ns"]}
        if not shared:
            return None
        for ns in sorted(shared):
            joint, imu, feet, act = (self.sensors[k][ns] for k in ("joint","imu","feet","act"))
            q = named(joint, self.joint_names, "position")
            dq = named(joint, self.joint_names, "velocity")
            force = named(feet, LEGS, "effort")
            frame = self.transforms.get(imu.header.frame_id)
            if frame is None:
                return None
            omega = frame[1] @ xyz(imu.angular_velocity)
            accel = frame[1] @ xyz(imu.linear_acceleration)
            if (self.recover_idle_gap and self.enabled is False and not self.owned
                    and self.latest is not None
                    and (ns-self.latest["stamp_ns"])/1e9 > self.odom.max_gap):
                self.odom = ContactOdometry(**self.odom_options)
                self.pose_history.clear()
                self.latest = None
            try:
                odom = self.odom.update(ns/1e9, feet_body=self.kin.feet_body(q),
                    foot_radii_m=self.kin.radii_m, force_n=force, omega_body=omega,
                    accel_body=accel, joint_velocity=dq)
            except ValueError as exc:
                if self.latest is not None:
                    self.fault = f"{exc} (source gap {(ns-self.latest['stamp_ns'])/1e9:.3f} s)"
                continue
            feedback = actuator_feedback(act)
            cmd = np.array([feedback[n]["command"] for n in AXIS_MAJOR])
            self.act_layout = feedback
            self.latest = dict(stamp_ns=ns, epoch=self.epoch, q=q, dq=dq,
                force=force, command_feedback=cmd, pos=odom.position, rot=odom.rotation,
                v=odom.velocity_body, omega=omega, odom=odom, accel=accel)
            self.arrived = monotonic()
            self.pose_history[ns] = (odom.position, odom.rotation)
            while len(self.pose_history) > 200:
                self.pose_history.pop(next(iter(self.pose_history)))
        return self.latest

    def snapshot(self):
        if self.latest is None:
            return None
        state = self.latest
        fresh = self.fault is None and monotonic() - self.arrived < .8
        return dict(epoch=self.epoch, stamp_ns=state["stamp_ns"], clock_stamp_ns=self.clock,
                    fresh=fresh, health="ok" if fresh else "feedback_unavailable",
                    enabled=self.enabled, force=state["force"].tolist(),
                    velocity=state["v"].tolist(), omega=state["omega"].tolist())

    def pose_at(self, ns):
        if not self.pose_history:
            return None
        key = min(self.pose_history, key=lambda t: abs(t-ns))
        return self.pose_history[key] if abs(key-ns) <= 35_000_000 else None

    def call(self, client, seconds=3):
        until = monotonic() + seconds
        if not client.wait_for_service(timeout_sec=min(seconds,.8)):
            raise TimeoutError("Public ROS service not available")
        future = client.call_async(Trigger.Request())
        while not future.done() and monotonic() < until:
            self.spin()
            self.update()
        if not future.done():
            raise TimeoutError("Public ROS service did not return")
        return future.result()

    def enable(self):
        if self.enabled is not False:
            raise RuntimeError("Control ownership requires observed disabled state")
        self.owned = True
        reply = self.call(self.enable_client)
        if not reply.success:
            raise RuntimeError(reply.message)

    def publish(self, target, state, *, kp=38., kd=.55, limit=23.5):
        now = self.clock
        if now <= self.last_command:
            return
        if self.fault or not 0 <= now - state["stamp_ns"] < 160_000_000:
            raise RuntimeError("Public state/clock ordering or freshness fault")
        names, torques = leg_major_effort(target,state,kp=kp,kd=kd,limit=limit)
        if not (np.all(torques >= self.bounds[:,0]) and np.all(torques <= self.bounds[:,1])):
            raise ValueError("Effort limit violation")
        command = JointState()
        command.header.stamp.sec, command.header.stamp.nanosec = divmod(now,1_000_000_000)
        command.name, command.effort = names, torques.tolist()
        self.pub.publish(command)
        self.last_command = now
        self.steps += 1

    def stop(self):
        if self.stop_report is not None:
            return self.stop_report
        old = self.latest["stamp_ns"] if self.latest else 0
        old_seq = self.enabled_seq
        reply = self.call(self.stop_client)
        after_ack = max(old, self.clock)
        until = monotonic()+3.
        samples = []
        seen = old
        while monotonic() < until:
            self.spin()
            state = self.update()
            if state and state["stamp_ns"] > seen:
                seen = state["stamp_ns"]
                samples.append({"stamp_ns":seen,
                    "max_abs_effort":float(np.max(np.abs(state["command_feedback"]))),
                    "forces": state["force"].tolist(),
                    "tilt_deg": float(np.degrees(np.arccos(np.clip(state["rot"][2,2],-1,1)))),
                    "speed": float(np.linalg.norm(state["v"])),
                    "gyro": float(np.linalg.norm(state["omega"]))})
            independent, _ = zero_effort_audit(self.sensors["act"], after_ack)
            if (independent and self.enabled_seq > old_seq and self.enabled is False
                    and (self.fault or self.clock >= after_ack + 1_000_000_000)):
                break
        off = self.enabled is False and self.enabled_seq > old_seq
        zero, actuators = zero_effort_audit(self.sensors["act"], after_ack)
        tail = samples[-5:]
        stable = (len(tail) >= 5 and max(s["speed"] for s in tail) < .12
                  and max(s["gyro"] for s in tail) < .25 and max(s["tilt_deg"] for s in tail) < 20)
        self.stop_report = dict(ack=reply.success, message=reply.message, control_disabled=off,
            hold_confirmed=zero, zero_effort_confirmed=zero, stable=stable, samples=samples,
            independent_actuator_samples=actuators, minimum_actuator_stamp_ns=after_ack,
            status="stopped" if reply.success and off and zero else "stop_unconfirmed")
        (self.evidence/"stop.json").write_text(json.dumps(self.stop_report,indent=2)+"\n")
        return self.stop_report

    def close(self):
        result = self.stop() if self.owned else self.stop_report
        self.destroy_node()
        return result
