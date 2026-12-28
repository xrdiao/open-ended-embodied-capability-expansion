"""Perception for the mounted Stretch 3 sensors in the pinned MJCF."""
import math

import mujoco as mj
import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

CAMERAS = ('d405_rgb', 'd405_depth', 'd435i_camera_rgb', 'd435i_camera_depth', 'nav_camera_rgb')


class CameraStreams:
    def __init__(self, node, channels, period=0.1, size=(320, 180), depth_limits=(0.1, 8.)):
        self.node = node
        self.renderer = None
        self.channels = []
        self.size, self.depth_limits = size, depth_limits
        for topic, name, depth in channels:
            prefix = 'camera/' + topic
            self.channels.append((
                name, depth,
                node.create_publisher(Image, prefix + '/image_raw', qos_profile_sensor_data),
                node.create_publisher(CameraInfo, prefix + '/camera_info', qos_profile_sensor_data),
            ))
        node.create_timer(period, self.publish)

    def publish(self):
        node = self.node
        stamp = node.get_clock().now().to_msg()
        width, height = self.size
        for name, depth, images, camera_info in self.channels:
            if not (images.get_subscription_count() or camera_info.get_subscription_count()):
                continue
            if self.renderer is None:
                self.renderer = mj.Renderer(node.m, height, width)
            self.renderer.update_scene(node.d, camera=name)
            if depth:
                self.renderer.enable_depth_rendering()
            try:
                pixels = self.renderer.render()
            finally:
                if depth:
                    self.renderer.disable_depth_rendering()
            if depth:
                pixels = pixels.astype('<f4', copy=True)
                minimum, maximum = self.depth_limits
                pixels[(pixels < minimum) | (pixels > maximum)] = np.nan
            image = Image(width=width, height=height, encoding='32FC1' if depth else 'rgb8',
                          step=width * (4 if depth else 3), data=pixels.tobytes())
            image.header.stamp = stamp
            image.header.frame_id = name + '_optical'
            cam = node.m.camera(name)
            sensor_width, sensor_height = node.m.cam_sensorsize[cam.id]
            if sensor_width > 0 and sensor_height > 0:
                intr = node.m.cam_intrinsic[cam.id]
                fx, fy = intr[:2] * [width / sensor_width, height / sensor_height]
            else:
                fx = fy = height / (2. * math.tan(math.radians(cam.fovy[0]) / 2.))
            info = CameraInfo(width=width, height=height, distortion_model='plumb_bob', d=[0.] * 5)
            info.header = image.header
            fx, fy = float(fx), float(fy)
            info.k = [fx, 0., width/2, 0., fy, height/2, 0., 0., 1.]
            info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            info.p = [fx, 0., width/2, 0., 0., fy, height/2, 0., 0., 0., 1., 0.]
            images.publish(image)
            camera_info.publish(info)

    def close(self):
        if self.renderer:
            self.renderer.close()


class StretchPerception:
    def __init__(self, node):
        self.node = node
        self.scan = PlanarScan(node, 'laser', 0.1, 0.12, 8.)
        self.cameras = CameraStreams(node, [(name, name, name.endswith('_depth')) for name in CAMERAS])

    def transforms(self, stamp):
        data = self.node.d
        base = data.body(self.node.base)
        rotation = base.xmat.reshape(3, 3)
        frames = [('laser', data.body('laser'), np.eye(3))]
        frames.extend((name + '_optical', data.camera(name), np.diag([1., -1., -1.])) for name in CAMERAS)
        transforms = []
        for name, frame, axes in frames:
            msg = TransformStamped(child_frame_id=name)
            msg.header.frame_id = self.node.base
            msg.header.stamp = stamp
            t = rotation.T @ (frame.xpos - base.xpos)
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = t
            quat = np.empty(4)
            mj.mju_mat2Quat(quat, (rotation.T @ frame.xmat.reshape(3, 3) @ axes).flatten())
            (msg.transform.rotation.w, msg.transform.rotation.x,
             msg.transform.rotation.y, msg.transform.rotation.z) = quat
            transforms.append(msg)
        return transforms

class PlanarScan:
    def __init__(self, node, frame, period, minimum, maximum):
        self.node, self.frame = node, frame
        self.period, self.minimum, self.maximum = period, minimum, maximum
        self.scan = node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        node.create_timer(period, self.publish)

    def publish(self):
        node = self.node
        stamp = node.get_clock().now().to_msg()
        if not self.scan.get_subscription_count():
            return
        laser = node.d.body(self.frame)
        rotation = laser.xmat.reshape(3, 3)
        angle_min, angle_increment = -math.pi, math.pi / 180.
        ranges = []
        gid = np.empty(1, dtype=np.int32)
        for i in range(360):
            angle = angle_min + i * angle_increment
            ray = rotation @ np.array([math.cos(angle), math.sin(angle), 0.])
            distance = mj.mj_ray(node.m, node.d, laser.xpos, ray, None, True,
                                 node.m.body(self.frame).id, gid)
            ranges.append(distance if self.minimum <= distance <= self.maximum else math.inf)
        msg = LaserScan(angle_min=angle_min, angle_max=angle_min + 359 * angle_increment,
                        angle_increment=angle_increment, scan_time=self.period, range_min=self.minimum,
                        range_max=self.maximum, ranges=ranges)
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame
        self.scan.publish(msg)
