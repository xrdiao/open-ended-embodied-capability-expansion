"""Wheel-driven MuJoCo bridge. Odometry is integrated from wheel encoders."""
import argparse
import json
import math
import time

import mujoco as mj
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from arm_server import ROOT
from stretch_perception import PlanarScan, StretchPerception

CONFIG = {
    'turtlebot3_burger': ('scene.xml', 'base_link', ('left_wheel_vel', 'right_wheel_vel')),
    'hello_robot_stretch_3': ('scene.xml', 'base_link', ('left_wheel_vel', 'right_wheel_vel')),
    'pal_tiago_dual': ('scene_position.xml', 'base_link', tuple(
        f'wheel_{end}_{side}_joint_velocity'
        for end in ('front', 'rear') for side in ('right', 'left'))),
    'robot_soccer_kit': ('scene.xml', 'base', ('wheel1_speed', 'wheel2_speed', 'wheel3_speed')),
}


class Wheels(Node):
    def __init__(self, robot, audit, scene_path=None):
        super().__init__('wheel_sim')
        self.robot = robot
        self.tools = {
            'hello_robot_stretch_3': ('link_SG3_gripper_body',),
            'pal_tiago_dual': ('arm_left_7_link', 'arm_right_7_link'),
            'robot_soccer_kit': (),
        }.get(robot, ())
        scene, self.base, names = CONFIG[robot]
        self.m = m = mj.MjModel.from_xml_path(scene_path or str(ROOT / 'models' / robot / scene))
        self.d = d = mj.MjData(m)
        if m.nkey:
            mj.mj_resetDataKeyframe(m, d, 0)
        mj.mj_forward(m, d)
        self.wheels = [m.actuator(name).id for name in names]
        self.wheel_dofs = m.jnt_dofadr[m.actuator_trnid[self.wheels, 0]]
        if robot == 'robot_soccer_kit':
            rows = []
            for joint in m.actuator_trnid[self.wheels, 0]:
                axis = d.xaxis[joint]
                direction = np.cross(axis, [0., 0., 1.])
                lever = d.xanchor[joint] - d.body(self.base).xpos
                rows.append([*direction[:2], np.dot(direction, np.cross([0., 0., 1.], lever))])
            self.mix = np.asarray(rows) / 0.035
        elif robot == 'turtlebot3_burger':
            self.mix = np.array([[1., 0., -0.080], [1., 0., 0.080]]) / 0.033
        elif robot == 'hello_robot_stretch_3':
            self.mix = np.array([[1., 0., -0.17035], [1., 0., 0.17035]]) / 0.0508
        else:
            # The pinned model uses cylinders. Validate longitudinal/yaw motion only.
            self.mix = np.array([[1., 0., 0.223175], [1., 0., -0.223175]] * 2) / 0.0762
        self.inverse = np.linalg.pinv(self.mix)
        self.odom = np.zeros(3)
        self.goal = np.zeros(len(names))
        self.velocity = self.goal.copy()
        self.deadline = 0.
        self.manip_deadline = 0.
        self.manip_active = False
        self.arm_mode = 'position'
        self.last_base_stamp = self.last_arm_stamp = 0
        self.accepted = self.rejected = 0
        self.enabled = False
        self.arm = {m.actuator(i).name: i for i in range(m.nu) if i not in self.wheels
                    and m.actuator(i).name != 'kicker'}
        if robot == 'pal_tiago_dual':
            d.ctrl[list(self.arm.values())] = np.clip(
                d.ctrl[list(self.arm.values())], *m.actuator_ctrlrange[list(self.arm.values())].T
            )
        self.joints = [i for i in range(m.njnt)
                       if m.jnt_type[i] in (mj.mjtJoint.mjJNT_HINGE, mj.mjtJoint.mjJNT_SLIDE)
                       and 'passive' not in m.joint(i).name and m.joint(i).name]
        self.audit = open(audit, 'w', buffering=1) if audit else None
        self.create_subscription(TwistStamped, 'cmd_vel', self.drive, 1)
        self.create_subscription(JointState, 'actuator_position', self.manipulate, 1)
        self.create_service(Trigger, 'control/enable', self.enable)
        self.create_service(Trigger, 'control/stop', self.stop)
        self.create_service(Trigger, 'control/status', self.status)
        if robot == 'hello_robot_stretch_3':
            self.create_service(Trigger, 'control/arm_cartesian', self.select_cartesian)
            self.create_service(Trigger, 'control/arm_position', self.select_position)
            self.create_subscription(PointStamped, 'tool_position', self.tool_position, 1)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.tf = self.create_publisher(TFMessage, 'tf', 10)
        self.imu_frame = {'hello_robot_stretch_3': 'base_imu', 'turtlebot3_burger': 'imu_link'}.get(robot)
        self.imu = (self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
                    if self.imu_frame else None)
        self.scan = PlanarScan(self, 'base_scan', 0.2, 0.16, 8.) if robot == 'turtlebot3_burger' else None
        self.perception = StretchPerception(self) if robot == 'hello_robot_stretch_3' else None
        self.steps = max(1, round(0.01 / m.opt.timestep))
        self.create_timer(self.steps * m.opt.timestep, self.tick)

    def enable(self, _, response):
        self.enabled = True
        response.success = True
        return response

    def hold_manipulator(self):
        ids = list(self.arm.values())
        self.d.ctrl[ids] = np.clip(self.d.actuator_length[ids], *self.m.actuator_ctrlrange[ids].T)
        self.manip_active = False

    def stop(self, _, response):
        self.enabled = False
        self.arm_mode = 'position'
        self.goal[:] = 0.
        self.velocity[:] = 0.
        self.hold_manipulator()
        response.success = True
        return response

    def status(self, _, response):
        response.success = True
        response.message = json.dumps({
            'robot': self.robot, 'enabled': self.enabled,
            'accepted': self.accepted, 'rejected': self.rejected, 'time': self.d.time,
            'mode': 'position_and_drive' if self.enabled else 'hold',
            'tools': list(self.tools), 'arm_mode': self.arm_mode,
            'base_axes': [bool(x) for x in np.any(abs(self.mix) > 1e-8, axis=0)],
            'actuators': {name: self.m.actuator_ctrlrange[i].tolist() for name, i in self.arm.items()},
        })
        return response

    @staticmethod
    def checked_stamp(header, previous):
        stamp = header.stamp.sec * 10**9 + header.stamp.nanosec
        now = time.time_ns()
        if not (now - 250_000_000 <= stamp <= now and stamp > previous):
            raise ValueError('stale, future or replayed command')
        return stamp

    def drive(self, msg):
        try:
            stamp = self.checked_stamp(msg.header, self.last_base_stamp)
            t = msg.twist
            cmd = np.array([t.linear.x, t.linear.y, t.angular.z])
            limits = [0.22, 0., 2.84] if self.robot == 'turtlebot3_burger' else [0.25, 0.25, 0.7]
            if (not self.enabled or msg.header.frame_id != self.base or not np.isfinite(cmd).all()
                    or np.any(abs(cmd) > limits)
                    or np.any(cmd[~np.any(abs(self.mix) > 1e-8, axis=0)] != 0)
                    or any((t.linear.z, t.angular.x, t.angular.y))):
                raise ValueError('invalid drive command')
            wheel = self.mix @ cmd
            scale = max(1., np.max(abs(wheel * self.m.actuator_gear[self.wheels, 0])
                                  / self.m.actuator_ctrlrange[self.wheels, 1]))
            self.goal = wheel / scale
            self.last_base_stamp = stamp
            self.deadline = time.monotonic() + 0.4
            self.accepted += 1
        except ValueError:
            self.rejected += 1

    def manipulate(self, msg):
        try:
            stamp = self.checked_stamp(msg.header, self.last_arm_stamp)
            if (not self.enabled or self.arm_mode != 'position' or not msg.name or len(msg.name) != len(msg.position)
                    or len(set(msg.name)) != len(msg.name)):
                raise ValueError('invalid actuator position command')
            ids = [self.arm[name] for name in msg.name]
            values = np.asarray(msg.position)
            low, high = self.m.actuator_ctrlrange[ids].T
            if not np.isfinite(values).all() or np.any(values < low) or np.any(values > high):
                raise ValueError('position outside limits')
            self.d.ctrl[ids] = values
            self.last_arm_stamp = stamp
            self.manip_deadline = time.monotonic() + 0.5
            self.manip_active = True
            self.accepted += 1
        except (ValueError, KeyError):
            self.rejected += 1

    def select_arm_mode(self, response, mode):
        if not self.enabled:
            response.message = 'control/enable required'
            return response
        self.hold_manipulator()
        self.arm_mode = mode
        response.success = True
        return response

    def select_cartesian(self, _, response):
        return self.select_arm_mode(response, 'cartesian')

    def select_position(self, _, response):
        return self.select_arm_mode(response, 'position')

    def tool_position(self, msg):
        try:
            stamp = self.checked_stamp(msg.header, self.last_arm_stamp)
            if not self.enabled or self.arm_mode != 'cartesian' or msg.header.frame_id != self.base:
                raise ValueError('Cartesian mode and base frame required')
            m, d = self.m, self.d
            base, tool = d.body(self.base), d.body(self.tools[0])
            rotation = base.xmat.reshape(3, 3).T
            delta = np.array([msg.point.x, msg.point.y, msg.point.z]) - rotation @ (tool.xpos - base.xpos)
            if not np.isfinite(delta).all() or np.linalg.norm(delta) > 0.15:
                raise ValueError('local tool target out of range')
            axes = rotation @ d.xaxis[[m.joint('joint_lift').id, m.joint('joint_arm_l0').id]].T
            offsets = np.linalg.lstsq(axes, delta, rcond=None)[0]
            if np.linalg.norm(axes @ offsets - delta) > 0.015:
                raise ValueError('target is outside the extension/lift plane')
            ids = [self.arm[a] for a in ('lift', 'arm')]
            positions = d.actuator_length[ids] + offsets
            lo, hi = m.actuator_ctrlrange[ids].T
            if np.any(positions < lo) or np.any(positions > hi):
                raise ValueError('tool target exceeds actuator limits')
            d.ctrl[ids] = positions
            self.last_arm_stamp = stamp
            self.manip_deadline = time.monotonic() + 0.5
            self.manip_active = True
            self.accepted += 1
        except (ValueError, np.linalg.LinAlgError):
            self.rejected += 1

    def tick(self):
        m, d = self.m, self.d
        now = time.monotonic()
        if now >= self.deadline:
            self.goal[:] = 0.
        if self.manip_active and now >= self.manip_deadline:
            self.hold_manipulator()
            self.arm_mode = 'position'
        for _ in range(self.steps):
            change = 36. * m.opt.timestep
            self.velocity += np.clip(self.goal - self.velocity, -change, change)
            d.ctrl[self.wheels] = self.velocity * m.actuator_gear[self.wheels, 0]
            mj.mj_step(m, d)
            x, y, w = self.inverse @ d.qvel[self.wheel_dofs]
            c, s = math.cos(self.odom[2]), math.sin(self.odom[2])
            self.odom += m.opt.timestep * np.array([c * x - s * y, s * x + c * y, w])
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = self.base
        odom.pose.pose.position.x, odom.pose.pose.position.y, yaw = self.odom
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        odom.twist.twist.linear.x = x
        odom.twist.twist.linear.y = y
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)
        transform = TransformStamped(header=odom.header, child_frame_id=self.base)
        transform.transform.translation.x, transform.transform.translation.y = self.odom[:2]
        transform.transform.rotation = odom.pose.pose.orientation
        frames = [transform]
        if self.imu:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.imu_frame
            imu.orientation_covariance[0] = -1.
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = d.sensor('base_gyro').data
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = d.sensor('base_accel').data
            self.imu.publish(imu)
            frames.append(self.link_tf(stamp, self.imu_frame, d.site(self.imu_frame)))
        if self.scan:
            frames.append(self.link_tf(stamp, self.scan.frame, d.body(self.scan.frame)))
        frames.extend(self.link_tf(stamp, name, d.body(name)) for name in self.tools)
        if self.perception:
            frames.extend(self.perception.transforms(stamp))
        self.tf.publish(TFMessage(transforms=frames))
        js = JointState()
        js.header.stamp = stamp
        js.name = [m.joint(i).name for i in self.joints]
        js.position = d.qpos[m.jnt_qposadr[self.joints]].tolist()
        js.velocity = d.qvel[m.jnt_dofadr[self.joints]].tolist()
        js.effort = d.qfrc_actuator[m.jnt_dofadr[self.joints]].tolist()
        self.joint_pub.publish(js)
        if self.audit:
            frame = d.body(self.base)
            yaw = math.atan2(frame.xmat[3], frame.xmat[0])
            self.audit.write(json.dumps([stamp.sec + stamp.nanosec / 1e9, d.time,
                                         *frame.xpos.tolist(), yaw, d.ncon]) + '\n')

    def link_tf(self, stamp, name, frame):
        tf = TransformStamped(child_frame_id=name)
        tf.header.stamp = stamp
        tf.header.frame_id = self.base
        base = self.d.body(self.base)
        rotation = base.xmat.reshape(3, 3).T
        offset = rotation @ (frame.xpos - base.xpos)
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = offset
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, (rotation @ frame.xmat.reshape(3, 3)).flatten())
        (tf.transform.rotation.w, tf.transform.rotation.x,
         tf.transform.rotation.y, tf.transform.rotation.z) = quat
        return tf


def main():
    p = argparse.ArgumentParser()
    p.add_argument('robot', choices=CONFIG)
    p.add_argument('--supervisor-trace')
    p.add_argument('--scene', help='Absolute path to a compatible MJCF world')
    args, ros = p.parse_known_args()
    rclpy.init(args=ros)
    node = Wheels(args.robot, args.supervisor_trace, args.scene)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node.perception:
            node.perception.cameras.close()
        if node.audit:
            node.audit.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
