"""Go1 research simulation using the pinned Pushable joystick controller."""
import argparse
import json
import math
import time

import mujoco as mj
import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from arm_server import ROOT, Arm
from go1_observation import Go1Observation
from go1_cameras import Go1Cameras, add_cameras
from vendor.go1.sim import Policy, Simulator
from wheel_server import Wheels


class Go1(Node):
    def __init__(self, audit, scene_path=None):
        super().__init__('go1_sim')
        root = ROOT / 'vendor' / 'go1'
        policy = Policy.load(root / 'go1-walk-s0.json')
        spec = mj.MjSpec.from_file(scene_path or str(root / policy.spec['model_xml']))
        for geom in spec.geoms:
            if geom.group == 3 and geom.name not in policy.spec['feet_geoms']:
                geom.conaffinity = 1
        stock = mj.MjModel.from_xml_path(str(ROOT / 'models/unitree_go1/scene.xml'))
        stock_trunk = stock.body('trunk').id
        stock_head_geoms = [idx for idx in range(stock.ngeom)
                            if stock.geom_bodyid[idx] == stock_trunk
                            and stock.geom_group[idx] == 3 and stock.geom_pos[idx, 0] > 0.2]
        for idx in stock_head_geoms:
            spec.body('trunk').add_geom(name=f'head_collision_{idx}', type=mj.mjtGeom(int(stock.geom_type[idx])),
                                       pos=stock.geom_pos[idx], quat=stock.geom_quat[idx],
                                       size=stock.geom_size[idx], group=3, contype=0,
                                       conaffinity=1)
        # Collisions remain separated from the trained policy's sensor and actuator order.
        add_cameras(spec, root / 'unitree_description' / 'go1.urdf')
        model = spec.compile()
        if (model.nq, model.nv, model.nu) != (19, 18, 12):
            raise ValueError('Go1 scene must preserve the 19/18/12 policy model layout')
        self.sim = Simulator(policy, root, model=model)
        self.m = m = self.sim.model
        self.d = self.sim.data
        m.actuator_group[:] = 5
        self.foot_names = self.sim.spec['feet_geoms']
        self.feet = {m.geom(name).id: i for i, name in enumerate(self.foot_names)}
        self.floor = m.geom(self.sim.spec['floor_geom']).id
        self.base = m.body(self.sim.spec['force_body']).id
        self.names = [m.joint(j).name for j in m.actuator_trnid[:, 0]]
        self.range = m.actuator_ctrlrange.copy()
        self.limit = m.actuator_forcerange[:, 1].copy()
        self.mode = 'high'
        self.velocity = np.zeros(3)
        self.target = np.zeros(3)
        self.low = None
        self.lease = 0.
        self.last_stamp = 0
        self.accepted = self.rejected = 0
        self.step_number = 0
        self.posture = self.sim.default_pose.copy()
        self.crouch = self.sim.default_pose + np.tile([0., 0.38, -0.76], 4)
        self.audit = open(audit, 'w', buffering=1) if audit else None
        self.create_subscription(TwistStamped, 'cmd_vel', self.drive, 1)
        self.create_subscription(String, 'command', self.command, 1)
        for mode in ('status', 'high', 'stand', 'crouch', 'low_level', 'stop', 'damp', 'reset'):
            self.create_service(Trigger, 'control/' + mode, self.service(mode))
        self.state_pub = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.foot_pub = self.create_publisher(JointState, 'foot/contact_force', qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
        self.cameras = Go1Cameras(self)
        self.observation = Go1Observation(self)
        self.create_timer(m.opt.timestep, self.tick)

    def service(self, name):
        def call(_, response):
            if name != 'status':
                self.target[:] = 0.
                self.velocity[:] = 0.
                self.lease = 0.
                self.low = None
                if name == 'reset':
                    self.sim.model.opt.disableactuator = 0
                    self.sim.reset()
                    self.observation.reset()
                    self.step_number = 0
                    self.mode = 'high'
                elif name == 'stop':
                    if self.mode in ('high', 'stopped'):
                        self.mode = 'stopped'
                    elif self.mode not in ('stand', 'crouch', 'hold'):
                        self.mode = 'damp'
                    elif self.mode in ('stand', 'crouch', 'hold'):
                        self.posture = self.sim.data.ctrl.copy()
                        self.mode = 'hold'
                else:
                    self.mode = name
                    if name in ('stand', 'crouch'):
                        self.posture = np.clip(self.sim.data.qpos[7:], *self.range.T)
                    if name == 'high':
                        self.sim.last_action[:] = 0.
                        self.sim.observation_last_action[:] = 0.
                        self.step_number = 0
            response.success = True
            response.message = json.dumps({
                'mode': self.mode, 'accepted': self.accepted, 'rejected': self.rejected,
                'joint_order': self.names, 'joint_limits': self.range.tolist(),
                'torque_limits': self.limit.tolist(), 'sim_seconds': self.sim.data.time,
            })
            return response
        return call

    def drive(self, msg):
        try:
            stamp = Wheels.checked_stamp(msg.header, self.last_stamp)
            t = msg.twist
            if (self.mode != 'high' or msg.header.frame_id != 'trunk'
                    or any((t.linear.z, t.angular.x, t.angular.y))):
                raise ValueError('drive requires high mode and trunk frame')
            self.target = Arm.vector([t.linear.x, t.linear.y, t.angular.z], 3,
                                     [-0.45, -0.35, -0.75], [0.45, 0.35, 0.75])
            self.lease = time.monotonic() + 0.4
            self.last_stamp = stamp
            self.accepted += 1
        except ValueError:
            self.rejected += 1

    def command(self, msg):
        try:
            request = json.loads(msg.data)
            now = time.time_ns()
            stamp = int(request['stamp_ns'])
            if self.mode != 'low_level' or not now - 250_000_000 <= stamp <= now or stamp <= self.last_stamp:
                raise ValueError('PD requires low-level mode and a fresh command')
            self.low = (
                Arm.vector(request['q'], 12, *self.range.T),
                Arm.vector(request['dq'], 12, -25., 25.),
                Arm.vector(request['kp'], 12, 0., 100.),
                Arm.vector(request['kd'], 12, 0., 10.),
                Arm.vector(request['tau'], 12, -self.limit, self.limit),
            )
            self.lease = time.monotonic() + 0.5
            self.last_stamp = stamp
            self.accepted += 1
        except (ValueError, KeyError, TypeError, OverflowError):
            self.rejected += 1

    def tick(self):
        sim = self.sim
        m, d = sim.model, sim.data
        if time.monotonic() >= self.lease:
            self.target[:] = 0.
            if self.low is not None:
                self.low = None
                self.mode = 'damp'
        d.qfrc_applied[:] = 0.
        if self.mode in ('high', 'stopped'):
            m.opt.disableactuator = 0
            if self.step_number % sim.n_substeps == 0:
                self.velocity += np.clip(self.target - self.velocity, -0.05, 0.05)
                # Calibrate the documented lateral velocity input against the collision-enabled model.
                policy_command = self.velocity * np.array([1., 1.35, 1.])
                action = sim.policy.action(sim.observe(policy_command))
                d.ctrl[:] = sim.default_pose + sim.spec['control']['action_scale'] * action
                sim.observation_last_action[:] = sim.last_action
                sim.last_action[:] = action
        elif self.mode in ('stand', 'crouch', 'hold'):
            m.opt.disableactuator = 0
            target = {'stand': self.sim.default_pose, 'crouch': self.crouch, 'hold': self.posture}[self.mode]
            self.posture += np.clip(target - self.posture, -m.opt.timestep, m.opt.timestep)
            d.ctrl[:] = self.posture
        else:
            m.opt.disableactuator = 1 << 5
            if self.low is None:
                torque = -2. * d.qvel[6:]
            else:
                q, dq, kp, kd, tau = self.low
                torque = tau + kp * (q - d.qpos[7:]) + kd * (dq - d.qvel[6:])
            d.qfrc_applied[6:] = np.clip(torque, -self.limit, self.limit)
        mj.mj_step(m, d)
        self.step_number += 1

        stamp = self.get_clock().now().to_msg()
        state = JointState(name=self.names, position=d.qpos[7:].tolist(),
                           velocity=d.qvel[6:].tolist(),
                           effort=(d.qfrc_actuator[6:] + d.qfrc_applied[6:]).tolist())
        state.header.stamp = stamp
        self.state_pub.publish(state)
        forces = [0.] * 4
        other_contacts = 0
        value = np.empty(6)
        for i, contact in enumerate(d.contact):
            g1, g2 = contact.geom
            if self.floor not in (g1, g2):
                continue
            other = g2 if g1 == self.floor else g1
            if other in self.feet:
                mj.mj_contactForce(m, d, i, value)
                forces[self.feet[other]] += value[0]
            else:
                other_contacts += 1
        feet = JointState(name=self.foot_names, effort=forces)
        feet.header.stamp = stamp
        self.foot_pub.publish(feet)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu'
        imu.orientation_covariance[0] = -1.
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = d.sensor('gyro').data
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = d.sensor('accelerometer').data
        self.imu_pub.publish(imu)
        if self.step_number % sim.n_substeps == 0:
            self.observation.publish(stamp, forces, d.sensor('gyro').data)
        if self.audit:
            frame = d.body(self.base)
            yaw = math.atan2(frame.xmat[3], frame.xmat[0])
            self.audit.write(json.dumps([stamp.sec + stamp.nanosec / 1e9, d.time,
                                         *frame.xpos.tolist(), yaw, other_contacts, frame.xmat[8]]) + '\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--supervisor-trace')
    parser.add_argument('--scene', help='Absolute path to a compatible Go1 MJCF world')
    args, ros = parser.parse_known_args()
    rclpy.init(args=ros)
    node = Go1(args.supervisor_trace, args.scene)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.cameras.streams.close()
        if node.audit:
            node.audit.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
