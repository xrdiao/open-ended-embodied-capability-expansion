"""ROS 2 RGB-D, camera transforms and IMU for the low-level bridge."""

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from array import array
import mujoco
import numpy as np
import os
import time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage

from phase0_model import CAMERAS, IMU_SENSORS

WIDTH, HEIGHT = 320, 180
try:
    FPS = float(os.environ.get("FRANKA_RGBD_FPS", "2"))
except ValueError as exc:
    raise ValueError("FRANKA_RGBD_FPS must be a number in 1..30") from exc
if not 1.0 <= FPS <= 30.0:
    raise ValueError("FRANKA_RGBD_FPS must be a number in 1..30")
OPTICAL = np.diag([1.0, -1.0, -1.0])


def transform(stamp, parent, child, position, matrix):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = position.tolist()
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, matrix.reshape(9))
    msg.transform.rotation.w, msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z = quat.tolist()
    return msg


def image(stamp, frame, encoding, pixels, step):
    msg = Image()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.height, msg.width, msg.encoding, msg.step = HEIGHT, WIDTH, encoding, step
    msg.data = array("B", pixels.tobytes())
    return msg


class Sensors:
    def __init__(self, node, model, robot, timing=None, *, world_odometry=False):
        self.model = model
        self.world_odometry = world_odometry
        self.base_frame = {
            "ufactory_xarm7": "link_base",
            "anybotics_anymal_c": "base",
        }.get(robot)
        if robot == "unitree_go2" and world_odometry:
            self.base_frame = "base"
        self.odometry = (node.create_publisher(Odometry, "/base/odometry", 10)
                         if robot == "anybotics_anymal_c" or world_odometry else None)
        self.timing = timing or (lambda name, seconds: None)
        self.cameras = {}
        for name in CAMERAS[robot]:
            prefix = f"/camera/{name}"
            self.cameras[name] = (
                node.create_publisher(Image, f"{prefix}/image_raw", qos_profile_sensor_data),
                node.create_publisher(Image, f"{prefix}/depth/image_raw", qos_profile_sensor_data),
                node.create_publisher(CameraInfo, f"{prefix}/camera_info", qos_profile_sensor_data),
            )
        self.tf = node.create_publisher(TFMessage, "/tf", 10)
        self.imu = None
        if robot == "unitree_go2":
            self.imu = node.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        self.next_frame = 0.0
        self.frames = dict.fromkeys(self.cameras, 0)
        self.far = model.vis.map.zfar * model.stat.extent
        # Render-only setting. The stock ALOHA shadow map is 8192².
        model.vis.quality.shadowsize = 256
        self.renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)

    def publish(self, stamp, data, wall_time):
        transforms = []
        if self.base_frame is not None:
            base = data.body(self.base_frame)
            base_tf = transform(stamp, "cell_base", self.base_frame,
                                base.xpos, base.xmat.reshape(3, 3))
            transforms.append(base_tf)
            if self.odometry is not None:
                odom = Odometry()
                odom.header = base_tf.header
                odom.child_frame_id = self.base_frame
                odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = base.xpos.tolist()
                odom.pose.pose.orientation = base_tf.transform.rotation
                twist = np.empty(6)
                # XBODY uses the body frame, as does child_frame_id. BODY refers to the inertial frame.
                mujoco.mj_objectVelocity(self.model, data, mujoco.mjtObj.mjOBJ_XBODY,
                                         self.model.body(self.base_frame).id, twist, 1)
                (odom.twist.twist.angular.x, odom.twist.twist.angular.y,
                 odom.twist.twist.angular.z) = twist[:3].tolist()
                (odom.twist.twist.linear.x, odom.twist.twist.linear.y,
                 odom.twist.twist.linear.z) = twist[3:].tolist()
                self.odometry.publish(odom)
        if self.imu is not None:
            gyro, accel = (data.sensor(sensor).data for sensor in IMU_SENSORS.values())
            msg = Imu()
            msg.header.stamp, msg.header.frame_id = stamp, "imu_link"
            msg.orientation_covariance[0] = -1.0
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro.tolist()
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel.tolist()
            self.imu.publish(msg)
            site = self.model.site("imu")
            matrix = np.empty(9)
            mujoco.mju_quat2Mat(matrix, site.quat)
            transforms.append(transform(stamp, self.base_frame or "base_link", "imu_link", site.pos, matrix))
        render = wall_time >= self.next_frame
        if render:
            self.next_frame = wall_time + 1.0 / FPS
        for name, pubs in self.cameras.items():
            camera = self.model.camera(name)
            position = data.cam_xpos[camera.id]
            matrix = data.cam_xmat[camera.id].reshape(3, 3)
            parent = "cell_base"
            if self.imu is not None and not self.world_odometry:
                base = data.body("base")
                rotation = base.xmat.reshape(3, 3).T
                position, matrix = rotation @ (position - base.xpos), rotation @ matrix
                parent = "base_link"
            frame = f"{name}_optical"
            transforms.append(transform(stamp, parent, frame, position, matrix @ OPTICAL))
            if render and any(pub.get_subscription_count() for pub in pubs):
                self.publish_camera(stamp, name, frame, data, pubs)
        self.tf.publish(TFMessage(transforms=transforms))

    def publish_camera(self, stamp, name, frame, data, pubs):
        stage_start = time.perf_counter()
        self.renderer.update_scene(data, camera=name)
        self.timing("camera_update_scene", time.perf_counter() - stage_start)
        self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        self.renderer.disable_depth_rendering()
        stage_start = time.perf_counter()
        rgb = self.renderer.render()
        self.timing("camera_rgb_render", time.perf_counter() - stage_start)
        self.renderer.enable_depth_rendering()
        stage_start = time.perf_counter()
        depth = self.renderer.render().astype("<f4", copy=False)
        self.timing("camera_depth_render", time.perf_counter() - stage_start)
        stage_start = time.perf_counter()
        depth[(depth >= self.far * (1 - 1e-6)) | ~np.isfinite(depth)] = np.nan
        # Horizontal projection is fitted to the actual viewport with square pixels.
        frustum = self.renderer.scene.camera[0]
        scale = HEIGHT / (frustum.frustum_top - frustum.frustum_bottom)
        focal = scale * frustum.frustum_near
        cx = (WIDTH - 1) / 2 - scale * frustum.frustum_center
        cy = -0.5 + scale * frustum.frustum_top
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, frame
        info.width, info.height, info.distortion_model = WIDTH, HEIGHT, "plumb_bob"
        info.d = [0.0] * 5
        info.k = [focal, 0., cx, 0., focal, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [focal, 0., cx, 0., 0., focal, cy, 0., 0., 0., 1., 0.]
        pubs[2].publish(info)
        image_started = time.perf_counter()
        rgb_msg = image(stamp, frame, "rgb8", rgb, WIDTH * 3)
        depth_msg = image(stamp, frame, "32FC1", depth, WIDTH * 4)
        self.timing("camera_image_message_build", time.perf_counter() - image_started)
        image_started = time.perf_counter()
        pubs[0].publish(rgb_msg)
        pubs[1].publish(depth_msg)
        self.timing("camera_image_publish", time.perf_counter() - image_started)
        self.frames[name] += 1
        self.timing("camera_message_prepare_publish", time.perf_counter() - stage_start)

    def close(self):
        self.renderer.close()

