"""Native position topics for the project's public simulated G1 interface."""
from collections import defaultdict
from pathlib import Path
import sys
import time

from control_msgs.msg import DynamicJointState
import mujoco as mj
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from locomotion import ControlUnavailable, State

# Reuse the public sibling estimator; it has no dependency on a Go2 model.
sys.path.append(str(Path(__file__).resolve().parent.parent / "go2-rough-effort-locomotion"))
from contact_odometry import ContactOdometry


def _ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _named(names, values, order):
    if len(names) != len(values) or len(set(names)) != len(names):
        raise ValueError("Malformed named robot feedback")
    named = dict(zip(names, values))
    if not all(key in named for key in order):
        raise ValueError("Missing named robot feedback")
    result = np.asarray([named[key] for key in order], dtype=float)
    if not np.isfinite(result).all():
        raise ValueError("Non-finite robot feedback")
    return result


def actuator_hold_sample(message, names):
    """Read measured position and commanded position by actuator and interface name."""
    if len(message.joint_names) != len(message.interface_values):
        raise ValueError("Malformed DynamicJointState")
    fields = [dict(zip(v.interface_names, v.values, strict=True)) for v in message.interface_values]
    if any("position" not in v or "command" not in v for v in fields):
        raise ValueError("Actuator feedback lacks position or command")
    position = _named(message.joint_names, [v["position"] for v in fields], names)
    command = _named(message.joint_names, [v["command"] for v in fields], names)
    return position, command


class G1Ros(Node):
    """Own one G1 ROS session and one contact-odometry epoch. Caller initializes rclpy."""

    def __init__(self, model_path, interface):
        self.actuators = interface["actuators"]
        self.names = [a["name"] for a in self.actuators]
        self.joints = [a.get("joint", a["name"]) for a in self.actuators]
        if interface["control_mode"] != "position" or interface["control_hz"] != 50:
            raise ValueError("Expected the published 50 Hz position bridge")
        self.model = mj.MjModel.from_xml_path(str(model_path))
        self.data = mj.MjData(self.model)
        self.qa = [int(self.model.joint(j).qposadr[0]) for j in self.joints]
        self.stand = self.model.key("stand").qpos[self.qa].copy()
        self.pads = np.array([[self.model.geom(f"{side}_foot_pad_{i}").id for i in range(4)]
                              for side in ("left", "right")])
        self.radius = self.model.geom_size[self.pads, 0].mean(axis=1)
        self.pelvis = self.model.body(interface.get("base_body", "pelvis")).id
        self.odom = ContactOdometry(max_gap_s=.08)
        self.last_read = self.last_command = -1
        self.clock = self.actuator = self.enabled = None
        self.enabled_samples = 0
        self.frames = defaultdict(dict)
        self.limits = np.asarray([a["command_range"] for a in self.actuators], dtype=float)
        super().__init__("g1_position_skill")
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "clock", m.clock),
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/control/enabled", self._enabled, 10)
        self.create_subscription(DynamicJointState, "/actuator_states",
                                 lambda m: setattr(self, "actuator", m), 10)
        for key, cls, topic, qos in (
            ("joint", JointState, "/joint_states", 10),
            ("imu", Imu, "/imu/data_raw", qos_profile_sensor_data),
            ("foot", JointState, interface["foot_contact"]["topic"], qos_profile_sensor_data),
        ):
            self.create_subscription(cls, topic, lambda m, k=key: self._remember(k, m), qos)
        self.publisher = self.create_publisher(JointState, "/actuator_command", 1)
        self.enable_client = self.create_client(Trigger, "/control/enable")
        self.stop_client = self.create_client(Trigger, "/control/stop")

    def _enabled(self, message):
        self.enabled = message.data
        self.enabled_samples += 1

    def _remember(self, key, message):
        frame = self.frames[key]
        frame[_ns(message.header.stamp)] = message
        if len(frame) > 32:
            del frame[next(iter(frame))]

    def _state(self, stamp):
        joint, imu, foot = (self.frames[k][stamp] for k in ("joint", "imu", "foot"))
        q = _named(joint.name, joint.position, self.joints)
        dq = _named(joint.name, joint.velocity, self.joints)
        force = _named(foot.name, foot.effort or foot.position, ("left", "right"))
        self.data.qpos[self.qa] = q
        mj.mj_kinematics(self.model, self.data)
        pelvis = self.data.xpos[self.pelvis]
        rotation = self.data.xmat[self.pelvis].reshape(3, 3)
        feet = (self.data.geom_xpos[self.pads].mean(axis=1) - pelvis) @ rotation
        v = imu.angular_velocity
        a = imu.linear_acceleration
        omega = np.array([v.x, v.y, v.z])
        odom = self.odom.update(stamp * 1e-9, feet_body=feet, foot_radii_m=self.radius,
                                force_n=force, omega_body=omega, accel_body=[a.x, a.y, a.z],
                                joint_velocity=dq)
        return State(stamp, q, dq, odom.position[:2], odom.rotation, omega,
                     float(np.linalg.norm(odom.velocity_world[:2])), int(np.count_nonzero(odom.loaded)))

    def read(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(.02, max(0., deadline - time.monotonic())))
            if self.clock is None:
                continue
            now = _ns(self.clock)
            stamps = self.frames["joint"].keys() & self.frames["imu"].keys() & self.frames["foot"].keys()
            # Process every complete sample to preserve the estimator's time base.
            pending = None
            for stamp in sorted(t for t in stamps if t > self.last_read and 0 <= now - t <= 80_000_000):
                self.last_read = stamp
                try:
                    pending = self._state(stamp)
                except ValueError:
                    if self.odom.last is not None:
                        raise
                    continue
            if pending is not None:
                return pending
        return None

    def _trigger(self, client, unavailable=RuntimeError):
        if not client.wait_for_service(timeout_sec=1.):
            raise unavailable("Control service unavailable")
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.)
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError("Control service did not acknowledge request")

    def enable(self):
        if self.enabled is not False:
            raise ControlUnavailable("Control is enabled or idle state is unconfirmed")
        before = self.enabled_samples
        self._trigger(self.enable_client, unavailable=ControlUnavailable)
        deadline = time.monotonic() + .25
        while time.monotonic() < deadline:
            if self.enabled_samples > before and self.enabled:
                self.last_command = -1
                return
            rclpy.spin_once(self, timeout_sec=.02)
        raise RuntimeError("No fresh enabled feedback after activation")

    def publish(self, state, target):
        if self.clock is None or self.enabled is not True:
            raise RuntimeError("Missing command clock or control is no longer enabled")
        stamp = _ns(self.clock)
        if not 0 <= stamp - state.stamp_ns <= 80_000_000 or stamp <= self.last_command:
            raise RuntimeError("Stale or nonmonotonic command clock")
        msg = JointState()
        msg.header.stamp = self.clock
        msg.name = self.names
        msg.position = target.tolist()
        self.publisher.publish(msg)
        self.last_command = stamp

    def stop(self):
        self._trigger(self.stop_client)
        after = self.enabled_samples
        last = -1 if self.actuator is None else _ns(self.actuator.header.stamp)
        deadline = time.monotonic() + 1.
        hold = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.02)
            if self.enabled_samples <= after or self.enabled or self.actuator is None:
                continue
            stamp = _ns(self.actuator.header.stamp)
            if stamp <= last:
                continue
            last = stamp
            position, command = actuator_hold_sample(self.actuator, self.names)
            if hold is None:
                if np.allclose(command, np.clip(position, *self.limits.T), atol=.02, rtol=0):
                    hold = command
            elif np.allclose(command, hold, atol=1e-6, rtol=0):
                return True
            else:
                hold = None
        return False
