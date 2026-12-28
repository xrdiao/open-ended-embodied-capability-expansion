"""ROS 2 streams for the specified head sensor pack and onboard feedback."""

import math
import os

import mujoco as mj
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PointStamped, TransformStamped
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor_qos
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Float64MultiArray, String
from tf2_msgs.msg import TFMessage

from .estimate import Estimate


def stamp(seconds):
    nanoseconds = round(seconds * 1e9)
    return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


def transform(time, parent, child, position, rotation):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = time, parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, position)
    quaternion = np.empty(4)
    mj.mju_mat2Quat(quaternion, np.asarray(rotation).reshape(9))
    msg.transform.rotation.w, msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z = map(float, quaternion)
    return msg


class RosBridge(Node):
    def __init__(self, plant):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not os.environ.get("ROS_DOMAIN_ID"):
            raise RuntimeError("Set ROS_LOCALHOST_ONLY=1 and an isolated ROS_DOMAIN_ID")
        rclpy.init()
        super().__init__("g1_basic_sim")
        self.p = plant
        self.renderer = None
        self.width, self.height = 320, 240
        self.rgb = self.create_publisher(Image, "/camera/color/image_raw", sensor_qos)
        self.depth = self.create_publisher(Image, "/camera/depth/image_raw", sensor_qos)
        self.info = self.create_publisher(CameraInfo, "/camera/camera_info", sensor_qos)
        self.cloud = self.create_publisher(PointCloud2, "/lidar/points", sensor_qos)
        self.imu = self.create_publisher(Imu, "/imu/data_raw", sensor_qos)
        self.joints = self.create_publisher(JointState, "/joint_states", sensor_qos)
        self.contact = self.create_publisher(JointState, "/foot/contact_force", sensor_qos)
        self.estimate = Estimate(plant)
        self.clock = self.create_publisher(Clock, "/clock", sensor_qos)
        self.wrists = {}
        for side in ("left", "right"):
            self.wrists[side] = self.create_publisher(PointStamped, f"/arm/{side}/wrist_position", sensor_qos)
            self.create_subscription(PointStamped, f"/arm/{side}/cartesian_position",
                                     lambda m, side=side: self.command_wrist(side, m), 1)
        self.odom = self.create_publisher(Odometry, "/odom", sensor_qos)
        self.control = self.create_publisher(String, "/control/mode", 10)
        self.tf = self.create_publisher(TFMessage, "/tf", 10)
        self.create_subscription(Float64MultiArray, "/arm/joint_position", lambda m: plant.arm(np.asarray(m.data)), 1)
        for side in plant.finger_actuators:
            self.create_subscription(Float64MultiArray, f"/hand/{side}/joint_position",
                                     lambda m, side=side: plant.fingers(side, np.asarray(m.data)), 1)
        azimuth, elevation = np.meshgrid(np.deg2rad(np.arange(0, 360, 3)), np.deg2rad(np.arange(-7, 53, 5)))
        self.rays = np.stack([np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth),
                              np.sin(elevation)], axis=-1).reshape(-1, 3)
        self.geoms = np.empty(len(self.rays), np.int32)
        self.distance = np.empty(len(self.rays))
        self.camera_rotation = np.diag([1., -1., -1.])

    def command_wrist(self, side, msg):
        point = msg.point
        clock = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.p.d.time - clock
        if msg.header.frame_id == "torso_link" and -.02 <= age <= .25 and clock > 0.:
            self.p.set_wrist_position(side, np.array([point.x, point.y, point.z]))

    def poll(self):
        rclpy.spin_once(self, timeout_sec=0)

    def close(self):
        if self.renderer:
            self.renderer.close()
        self.destroy_node()
        rclpy.try_shutdown()

    def publish(self):
        p = self.p
        if p.tick % 10:
            return
        mj.mj_forward(p.m, p.d)
        clock = stamp(p.d.time)
        self.clock.publish(Clock(clock=clock))
        for side, publisher in self.wrists.items():
            wrist = PointStamped()
            wrist.header.stamp, wrist.header.frame_id = clock, "torso_link"
            wrist.point.x, wrist.point.y, wrist.point.z = p.wrist_position(side).tolist()
            publisher.publish(wrist)
        msg = JointState()
        msg.header.stamp = clock
        ids = p.m.actuator_trnid[:, 0]
        msg.name = [p.m.joint(int(j)).name for j in ids]
        msg.position = p.d.qpos[p.m.jnt_qposadr[ids]].tolist()
        msg.velocity = p.d.qvel[p.m.jnt_dofadr[ids]].tolist()
        msg.effort = p.d.actuator_force.tolist()
        self.joints.publish(msg)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = clock, "imu_link"
        imu.orientation_covariance[0] = -1.
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = p.d.sensor("imu_gyro").data.tolist()
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = p.d.sensor("imu_acc").data.tolist()
        self.imu.publish(imu)
        self.control.publish(String(data=p.mode))
        forces = self.publish_contacts(clock)
        self.estimate.update(forces, .02)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = clock, "odom_estimate", "base_link"
        pose = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z = self.estimate.position.tolist()
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = self.estimate.quat.tolist()
        velocity = self.estimate.rotation.T @ self.estimate.velocity
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = velocity.tolist()
        self.odom.publish(odom)
        self.publish_transforms(clock)
        if p.tick % 50 == 0:
            self.publish_perception(clock)

    def publish_contacts(self, clock):
        p = self.p
        msg = JointState()
        msg.header.stamp = clock
        msg.name = ["left_ankle_roll_link", "right_ankle_roll_link"]
        forces = [0., 0.]
        feet = [p.m.body(name).id for name in msg.name]
        floor = p.m.geom("floor").id
        force = np.empty(6)
        for i, c in enumerate(p.d.contact[:p.d.ncon]):
            pair = c.geom.tolist()
            if floor not in pair:
                continue
            link = p.m.geom_bodyid[pair[1 - pair.index(floor)]]
            if link in feet:
                mj.mj_contactForce(p.m, p.d, i, force)
                forces[feet.index(link)] += float(force[0])
        msg.effort = forces
        self.contact.publish(msg)
        return forces

    def publish_transforms(self, clock):
        p = self.p
        torso = p.d.body("torso_link")
        base = p.d.body("pelvis")
        rot = base.xmat.reshape(3, 3).T
        cam = p.m.camera("head")
        lidar = p.m.site("mid360")
        imu = p.m.site("imu")
        camera_rot, lidar_rot, imu_rot = [np.empty(9) for _ in range(3)]
        for item, out in [(cam, camera_rot), (lidar, lidar_rot), (imu, imu_rot)]:
            mj.mju_quat2Mat(out, item.quat)
        self.tf.publish(TFMessage(transforms=[
            transform(clock, "odom_estimate", "base_link", self.estimate.position, self.estimate.rotation),
            transform(clock, "base_link", "torso_link", rot @ (torso.xpos - base.xpos),
                      rot @ torso.xmat.reshape(3, 3)),
            transform(clock, "torso_link", "camera_optical", cam.pos,
                      camera_rot.reshape(3, 3) @ self.camera_rotation),
            transform(clock, "torso_link", "mid360", lidar.pos, lidar_rot),
            transform(clock, "base_link", "imu_link", imu.pos, imu_rot),
        ]))

    def publish_perception(self, clock):
        p = self.p
        if self.cloud.get_subscription_count():
            site = p.d.site("mid360")
            rays = np.ascontiguousarray(self.rays @ site.xmat.reshape(3, 3).T)
            mj.mj_multiRay(p.m, p.d, site.xpos, rays.ravel(), np.array([1, 0, 1, 1, 1, 1], np.uint8),
                           1, p.m.body("torso_link").id, self.geoms, self.distance, len(rays), 40.)
            hit = self.distance >= 0.1
            points = (self.rays[hit] * self.distance[hit, None]).astype("<f4")
            cloud = PointCloud2(height=1, width=len(points), point_step=12, row_step=12 * len(points),
                                is_dense=True, data=points.tobytes(),
                                fields=[PointField(name=axis, offset=4*i, datatype=PointField.FLOAT32, count=1)
                                        for i, axis in enumerate("xyz")])
            cloud.header.stamp, cloud.header.frame_id = clock, "mid360"
            self.cloud.publish(cloud)
        if not any(pub.get_subscription_count() for pub in (self.rgb, self.depth, self.info)):
            return
        if self.renderer is None:
            self.renderer = mj.Renderer(p.m, self.height, self.width)
        self.renderer.update_scene(p.d, camera="head")
        for pub, encoding, stride in [(self.rgb, "rgb8", 3), (self.depth, "32FC1", 4)]:
            if not pub.get_subscription_count():
                continue
            if encoding == "32FC1":
                self.renderer.enable_depth_rendering()
                pixels = self.renderer.render().astype("<f4")
                pixels[(pixels < 0.28) | (pixels > 6.)] = np.nan
                self.renderer.disable_depth_rendering()
            else:
                pixels = self.renderer.render()
            msg = Image(width=self.width, height=self.height, encoding=encoding,
                        step=self.width * stride, data=pixels.tobytes())
            msg.header.stamp, msg.header.frame_id = clock, "camera_optical"
            pub.publish(msg)
        f = self.height / (2 * math.tan(math.radians(42.5 / 2)))
        msg = CameraInfo(width=self.width, height=self.height, distortion_model="plumb_bob", d=[0.] * 5,
                         k=[f, 0., (self.width-1)/2, 0., f, (self.height-1)/2, 0., 0., 1.])
        msg.header.stamp, msg.header.frame_id = clock, "camera_optical"
        self.info.publish(msg)
