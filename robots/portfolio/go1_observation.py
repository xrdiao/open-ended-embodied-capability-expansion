"""Contact-aided local odometry for the Go1 adapter."""
import math

import mujoco as mj
import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


class Go1Observation:
    def __init__(self, node):
        self.odom = node.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.feet = node.create_publisher(JointState, 'foot/kinematics', qos_profile_sensor_data)
        self.tf = node.create_publisher(TFMessage, 'tf', qos_profile_sensor_data)
        self.m, self.d = node.sim.model, node.sim.data
        self.base = node.base
        self.cameras = node.cameras
        self.ids = list(node.feet)
        self.period = self.m.opt.timestep * node.sim.n_substeps
        self.names = [f'{name}_{axis}' for name in node.foot_names for axis in 'xyz']
        self.jac = np.zeros((3, self.m.nv))
        self.reset()

    def reset(self):
        self.xy = np.zeros(2)
        self.yaw = 0.
        self.height = 0.
        self.velocity = np.zeros(3)

    def publish(self, stamp, forces, gyro):
        m, d = self.m, self.d
        rotation = d.xmat[self.base].reshape(3, 3).T
        positions = (d.geom_xpos[self.ids] - d.xpos[self.base]) @ rotation.T
        velocities = []
        estimates = []
        heights = []
        weights = []
        for i, geom in enumerate(self.ids):
            mj.mj_jacGeom(m, d, self.jac, None, geom)
            relative_velocity = rotation @ self.jac[:, 6:] @ d.qvel[6:]
            velocities.extend(relative_velocity)
            if forces[i] > 15.:
                estimates.append(-relative_velocity - np.cross(gyro, positions[i]))
                heights.append(-positions[i, 2] + m.geom_size[geom, 0])
                weights.append(forces[i])
        if estimates:
            self.velocity = 0.8 * self.velocity + 0.2 * np.average(estimates, axis=0, weights=weights)
            self.height = 0.8 * self.height + 0.2 * np.mean(heights)
        else:
            self.velocity *= 0.95
        self.yaw += self.period * gyro[2]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx, vy, _ = self.velocity
        self.xy += self.period * np.array([c * vx - s * vy, s * vx + c * vy])
        odom = Odometry(child_frame_id='trunk')
        odom.header.frame_id = 'odom'
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.xy
        odom.pose.pose.position.z = self.height
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = gyro[2]
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.1
        odom.pose.covariance[21] = odom.pose.covariance[28] = 1000.
        self.odom.publish(odom)
        feet = JointState(name=self.names, position=positions.flatten().tolist(), velocity=velocities)
        feet.header.stamp = stamp
        feet.header.frame_id = 'trunk'
        self.feet.publish(feet)
        transform = TransformStamped(header=odom.header, child_frame_id='trunk')
        transform.transform.translation.x, transform.transform.translation.y = self.xy
        transform.transform.translation.z = self.height
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.publish(TFMessage(transforms=[transform, *self.cameras.transforms(stamp)]))
