"""Fixed-base Menagerie arm adapter. Runs only against MuJoCo."""
import argparse
import json
import time
from pathlib import Path

import mujoco as mj
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from stretch_perception import CameraStreams
from arm_initialization import reset_arm_state

TOOLS = {
    'aloha': [('site', 'left/gripper', 0, 6), ('site', 'right/gripper', 6, 12)],
    'franka_emika_panda': [('body', 'hand', 0, 7)],
    'franka_fr3_duo': [('site', 'left_attachment_site', 0, 7), ('site', 'right_attachment_site', 7, 14)],
    'universal_robots_ur5e': [('site', 'attachment_site', 0, 6)],
    'ufactory_xarm7': [('site', 'link_tcp', 0, 7)],
}
CAMERAS = {'aloha': ('wrist_cam_left', 'wrist_cam_right', 'overhead_cam', 'worms_eye_cam')}
LOW_LEVEL = {'franka_emika_panda', 'franka_fr3_duo'}
VELOCITY = LOW_LEVEL | {'ufactory_xarm7', 'universal_robots_ur5e'}
ROOT = Path(__file__).resolve().parent


class Arm(Node):
    def __init__(self, robot, scene_path=None):
        super().__init__('arm_sim')
        self.robot = robot
        self.m = m = mj.MjModel.from_xml_path(scene_path or str(ROOT / 'models' / robot / 'scene.xml'))
        if robot == 'franka_fr3_duo':
            # Resolve the coupled stiff arm servos with MuJoCo's implicit integrator.
            m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        self.d = d = mj.MjData(m)
        self.ik = mj.MjData(m)
        self.gravity_data = mj.MjData(m) if robot in LOW_LEVEL else None
        self.gravity = np.zeros(m.nv)
        self.user_torque = np.zeros(m.nu - (1 if robot == 'franka_emika_panda' else 0))
        reset_arm_state(m, d)
        self.joints = [i for i in range(m.njnt) if m.jnt_type[i] in
                       (mj.mjtJoint.mjJNT_HINGE, mj.mjtJoint.mjJNT_SLIDE)]
        grippers = {
            'aloha': ('left/gripper', 'right/gripper'),
            'franka_emika_panda': ('actuator8',),
            'ufactory_xarm7': ('gripper',),
        }.get(robot, ())
        self.grip = [m.actuator(name).id for name in grippers]
        self.arm = [i for i in range(m.nu) if i not in self.grip]
        self.arm_joints = m.actuator_trnid[self.arm, 0]
        self.qadr = m.jnt_qposadr[self.arm_joints]
        self.vadr = m.jnt_dofadr[self.arm_joints]
        self.ranges = m.actuator_ctrlrange[self.arm]
        self.scales = -m.actuator_biasprm[self.arm, 1] / m.actuator_gainprm[self.arm, 0]
        self.limits = m.actuator_forcerange[self.arm, 1]
        m.actuator_group[self.arm] = 5
        self.target = d.ctrl.copy()
        self.velocity = np.zeros(len(self.arm))
        self.mode = 'hold'
        self.lease = None
        self.low = None
        self.cartesian_trim = {}
        self.last_stamp = 0
        self.accepted = self.rejected = 0
        self.last_error = ''
        self.steps = 0
        self.pub = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.torque_pub = (self.create_publisher(JointState, 'joint_effort_command', qos_profile_sensor_data)
                           if robot in LOW_LEVEL else None)
        self.gripper_pub = (self.create_publisher(JointState, 'gripper_state', qos_profile_sensor_data)
                            if robot == 'franka_emika_panda' else None)
        self.tf = self.create_publisher(TFMessage, 'tf', qos_profile_sensor_data)
        self.create_subscription(String, 'command', self.command, 1)
        for mode in ('status', 'hold', 'position', 'velocity', 'low_level'):
            self.create_service(Trigger, 'control/' + mode, self.service(mode))
        self.cameras = CAMERAS.get(robot, ())
        self.camera_streams = None
        if self.cameras:
            channels = [(name + ('_depth' if depth else ''), name, depth)
                        for name in self.cameras for depth in (False, True)]
            self.camera_streams = CameraStreams(self, channels)
        self.create_timer(0.01, self.tick)

    def hold(self):
        self.mode = 'hold'
        self.cartesian_trim.clear()
        self.velocity[:] = 0.
        self.low = None
        self.lease = None
        self.target[self.arm] = np.clip(self.d.qpos[self.qadr] * self.scales, *self.ranges.T)
        gains = self.m.actuator_gainprm[self.grip, 0]
        bias = self.m.actuator_biasprm[self.grip, 1]
        self.target[self.grip] = np.clip(
            -bias * self.d.actuator_length[self.grip] / gains,
            *self.m.actuator_ctrlrange[self.grip].T,
        )

    def service(self, mode):
        def callback(_, response):
            if mode == 'velocity' and self.robot not in VELOCITY:
                response.message = 'velocity unsupported for this configuration'
                return response
            if mode == 'low_level' and self.robot not in LOW_LEVEL:
                response.message = 'low_level unsupported for this configuration'
                return response
            if mode != 'status':
                self.hold()
                self.mode = mode
            response.success = True
            response.message = json.dumps({
                'mode': self.mode, 'accepted': self.accepted, 'rejected': self.rejected,
                'last_error': self.last_error, 'steps': self.steps, 'sim_seconds': self.d.time,
                'robot': self.robot, 'velocity_limit_rad_s': 0.4 if self.robot in VELOCITY else None, 'joint_order': [self.m.joint(j).name for j in self.arm_joints],
                'joint_limits': (self.ranges / self.scales[:, None]).tolist(),
                'torque_limits': self.limits.tolist() if self.robot in LOW_LEVEL else None,
                'gripper_order': [self.m.actuator(i).name for i in self.grip],
                'gripper_ranges': self.m.actuator_ctrlrange[self.grip].tolist(),
                'tools': [t[1].replace('/', '_') for t in TOOLS[self.robot]],
            })
            return response
        return callback

    @staticmethod
    def vector(value, size, lo, hi):
        vector = np.asarray(value, dtype=float)
        if vector.shape != (size,) or not np.isfinite(vector).all():
            raise ValueError('wrong vector size or non-finite value')
        if np.any(vector < lo) or np.any(vector > hi):
            raise ValueError('command outside limits')
        return vector

    def solve_ik(self, tool, xyz, quaternion):
        m, ik = self.m, self.ik
        kind, name, start, end = TOOLS[self.robot][tool]
        frame = getattr(m, kind)(name)
        vadr = self.vadr[start:end]
        qadr = self.qadr[start:end]
        lower, upper = (self.ranges[start:end] / self.scales[start:end, None]).T
        ik.qpos[:] = self.d.qpos
        mj.mj_forward(m, ik)
        current = getattr(ik, kind)(name)
        initial = current.xpos.copy()
        orientation = current.xmat.reshape(3, 3).copy()
        if quaternion is not None:
            desired_matrix = np.empty(9)
            mj.mju_quat2Mat(desired_matrix, quaternion)
            orientation = desired_matrix.reshape(3, 3)
            rotation = current.xmat.reshape(3, 3)
            cosine = np.clip((np.trace(rotation.T @ orientation) - 1.) / 2., -1., 1.)
            if np.arccos(cosine) > 0.25:
                raise ValueError('orientation change exceeds 0.25 rad local limit')
        if np.linalg.norm(xyz - initial) > 0.10:
            raise ValueError('Cartesian target exceeds 0.10 m local workspace')
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        jac_fn = mj.mj_jacBody if kind == 'body' else mj.mj_jacSite
        for _ in range(70):
            current = getattr(ik, kind)(name)
            rotation = current.xmat.reshape(3, 3)
            angular = 0.5 * np.cross(rotation.T, orientation.T).sum(axis=0)
            orientation_weight = 0.0 if self.robot == 'aloha' and quaternion is None else 1.0
            linear = xyz - current.xpos
            if np.linalg.norm(linear) < 0.0005 and orientation_weight * np.linalg.norm(angular) < 0.001:
                return self.arm[start:end], ik.qpos[qadr] * self.scales[start:end]
            jac_fn(m, ik, jacp, jacr, frame.id)
            jac = np.vstack((jacp[:, vadr], orientation_weight * jacr[:, vadr]))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 0.0004 * np.eye(6),
                                             np.concatenate((linear, orientation_weight * angular)))
            ik.qpos[qadr] = np.clip(ik.qpos[qadr] + np.clip(delta, -0.07, 0.07), lower, upper)
            mj.mj_forward(m, ik)
        raise ValueError('Cartesian IK did not converge')

    def command(self, message):
        try:
            request = json.loads(message.data)
            stamp = int(request['stamp_ns'])
            now = time.time_ns()
            if not (now - 250_000_000 <= stamp <= now and stamp > self.last_stamp):
                raise ValueError('stale, future or replayed command')
            operation = request['op']
            n = len(self.arm)
            if self.mode == 'low_level' and operation == 'pd':
                self.low = (
                    self.vector(request['q'], n, *(self.ranges / self.scales[:, None]).T),
                    self.vector(request['dq'], n, -2, 2),
                    self.vector(request['kp'], n, 0, 300),
                    self.vector(request['kd'], n, 0, 40),
                    self.vector(request['tau'], n, -self.limits, self.limits),
                )
            elif self.mode == 'velocity' and operation == 'velocity':
                self.velocity = self.vector(request['dq'], n, -0.4, 0.4)
            elif self.mode == 'position' and operation == 'joint':
                self.cartesian_trim.clear()
                self.target[self.arm] = self.vector(
                    request['q'], n, *(self.ranges / self.scales[:, None]).T
                ) * self.scales
            elif self.mode == 'position' and operation == 'gripper_width' and self.gripper_pub:
                width = self.vector([request['width_m']], 1, 0., 0.08)[0]
                self.target[self.grip] = width * 255. / 0.08
            elif self.mode == 'position' and operation == 'gripper' and self.grip:
                self.target[self.grip] = self.vector(
                    request['value'], len(self.grip), *self.m.actuator_ctrlrange[self.grip].T
                )
            elif self.mode == 'position' and operation == 'cartesian':
                tool = request['tool']
                if type(tool) is not int or not 0 <= tool < len(TOOLS[self.robot]):
                    raise ValueError('unknown tool')
                xyz = self.vector(request['xyz'], 3, -4, 4)
                quaternion = None
                if 'quaternion_wxyz' in request:
                    quaternion = self.vector(request['quaternion_wxyz'], 4, -1., 1.)
                    norm = np.linalg.norm(quaternion)
                    if abs(norm - 1.) > 0.005:
                        raise ValueError('orientation must be a unit quaternion')
                    quaternion = quaternion / norm
                old, old_orientation, trim, rotation_trim = self.cartesian_trim.get(
                    tool, (None, None, np.zeros(3), np.zeros(3))
                )
                orientation_target = quaternion
                if old is not None and np.array_equal(old, xyz) and np.array_equal(old_orientation, quaternion):
                    kind, name, _, _ = TOOLS[self.robot][tool]
                    current = getattr(self.d, kind)(name)
                    trim = np.clip(trim + 0.40 * (xyz - current.xpos), -0.04, 0.04)
                    if quaternion is not None:
                        desired_matrix = np.empty(9)
                        mj.mju_quat2Mat(desired_matrix, quaternion)
                        measured = current.xmat.reshape(3, 3)
                        axis_error = 0.5 * np.cross(measured.T, desired_matrix.reshape(3, 3).T).sum(axis=0)
                        rotation_trim = np.clip(rotation_trim + 0.32 * axis_error, -0.06, 0.06)
                        angle = np.linalg.norm(rotation_trim)
                        if angle > 1e-7:
                            adjustment, orientation_target = np.empty(4), np.empty(4)
                            mj.mju_axisAngle2Quat(adjustment, rotation_trim / angle, angle)
                            mj.mju_mulQuat(orientation_target, adjustment, quaternion)
                indexes, ctrl = self.solve_ik(tool, xyz + trim, orientation_target)
                self.cartesian_trim[tool] = xyz, quaternion, trim, rotation_trim
                dofs = self.m.jnt_dofadr[self.m.actuator_trnid[indexes, 0]]
                load = self.d.qfrc_bias[dofs] - self.d.qfrc_passive[dofs]
                self.target[indexes] = np.clip(
                    ctrl + load / self.m.actuator_gainprm[indexes, 0],
                    *self.m.actuator_ctrlrange[indexes].T,
                )
            else:
                raise ValueError('unsupported operation in current mode')
            self.lease = time.monotonic() + 0.5
            self.last_stamp = stamp
            self.accepted += 1
        except (ValueError, TypeError, KeyError, OverflowError, np.linalg.LinAlgError) as err:
            self.rejected += 1
            self.last_error = str(err)

    def tick(self):
        m, d = self.m, self.d
        if self.lease is not None and time.monotonic() >= self.lease:
            self.hold()
        for _ in range(5):
            if self.mode == 'velocity':
                self.target[self.arm] = np.clip(
                    self.target[self.arm] + self.velocity * self.scales * m.opt.timestep,
                    *self.ranges.T,
                )
            d.ctrl[:] = self.target
            d.qfrc_applied[:] = 0
            m.opt.disableactuator = (1 << 5) if self.low is not None else 0
            self.user_torque[:] = 0.
            if self.low is not None:
                self.gravity_data.qpos[:] = d.qpos
                mj.mj_kinematics(m, self.gravity_data)
                mj.mj_comPos(m, self.gravity_data)
                mj.mj_rne(m, self.gravity_data, 0, self.gravity)
                q, dq, kp, kd, tau = self.low
                torque = tau + kp * (q - d.qpos[self.qadr]) + kd * (dq - d.qvel[self.vadr])
                self.user_torque[:] = np.clip(torque, -self.limits, self.limits)
                d.qfrc_applied[self.vadr] = np.clip(
                    self.user_torque + self.gravity[self.vadr], -self.limits, self.limits
                )
            mj.mj_step(m, d)
            self.steps += 1
        mj.mj_forward(m, d)
        stamp = self.get_clock().now().to_msg()
        message = JointState()
        message.header.stamp = stamp
        message.name = [m.joint(i).name for i in self.joints]
        message.position = d.qpos[m.jnt_qposadr[self.joints]].tolist()
        message.velocity = d.qvel[m.jnt_dofadr[self.joints]].tolist()
        message.effort = (d.qfrc_actuator + d.qfrc_applied)[m.jnt_dofadr[self.joints]].tolist()
        self.pub.publish(message)
        if self.torque_pub:
            effort_command = JointState(name=[m.joint(j).name for j in self.arm_joints],
                                        effort=self.user_torque.tolist())
            effort_command.header.stamp = stamp
            self.torque_pub.publish(effort_command)
        if self.gripper_pub:
            fingers = [i for i in self.joints if 'finger' in m.joint(i).name]
            width = JointState(name=['width'], position=[float(d.qpos[m.jnt_qposadr[fingers]].sum())],
                               velocity=[float(d.qvel[m.jnt_dofadr[fingers]].sum())],
                               effort=[float(d.actuator_force[self.grip[0]])])
            width.header.stamp = stamp
            self.gripper_pub.publish(width)
        frames = [self.transform(stamp, name.replace('/', '_'), getattr(d, kind)(name))
                  for kind, name, _, _ in TOOLS[self.robot]]
        for name in self.cameras:
            camera = d.camera(name)
            frames.append(self.transform(stamp, name + '_optical', camera, optical=True))
        self.tf.publish(TFMessage(transforms=frames))

    @staticmethod
    def transform(stamp, name, frame, optical=False):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'mount'
        transform.child_frame_id = name
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = frame.xpos
        matrix = frame.xmat.reshape(3, 3)
        if optical:
            matrix = matrix @ np.diag([1., -1., -1.])
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, matrix.flatten())
        (transform.transform.rotation.w, transform.transform.rotation.x,
         transform.transform.rotation.y, transform.transform.rotation.z) = quat
        return transform


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('robot', choices=TOOLS)
    parser.add_argument('--scene', help='Absolute path to a compatible MJCF world')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Arm(args.robot, args.scene)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node.camera_streams:
            node.camera_streams.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
