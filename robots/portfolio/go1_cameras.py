"""Go1 camera poses and rectilinear projection from the official Gazebo description."""
import math
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
from geometry_msgs.msg import TransformStamped

from stretch_perception import CameraStreams

GROUPS = ('face', 'chin', 'left', 'right', 'rearDown')
SIZE = (232, 200)


def add_cameras(spec, description):
    urdf = ElementTree.parse(description)
    for name in GROUPS:
        mount = urdf.find(f"joint[@name='camera_joint_{name}']/origin")
        optical = urdf.find(f"joint[@name='camera_optical_joint_{name}']/origin")
        sensor = urdf.find(f"gazebo[@reference='camera_{name}']/sensor/camera")
        q_mount, q_optical, combined = np.empty(4), np.empty(4), np.empty(4)
        for angles, quaternion in ((mount, q_mount), (optical, q_optical)):
            mj.mju_euler2Quat(quaternion, np.fromstring(angles.get('rpy'), sep=' '), 'XYZ')
        mj.mju_mulQuat(combined, q_mount, q_optical)
        q_visual = np.empty(4)
        mj.mju_mulQuat(q_visual, combined, np.array([0., 1., 0., 0.]))
        horizontal = float(sensor.findtext('horizontal_fov'))
        vertical = 2. * math.atan(math.tan(horizontal / 2.) * SIZE[1] / SIZE[0])
        spec.body('trunk').add_camera(name=name, pos=np.fromstring(mount.get('xyz'), sep=' '),
                                      quat=q_visual, fovy=math.degrees(vertical))


class Go1Cameras:
    def __init__(self, node):
        self.node = node
        channels = [(name + ('_depth' if depth else ''), name, depth)
                    for name in GROUPS for depth in (False, True)]
        self.streams = CameraStreams(node, channels, size=SIZE, depth_limits=(0.10, 0.85))

    def transforms(self, stamp):
        transforms = []
        model = self.node.m
        for name in GROUPS:
            camera = model.camera(name)
            tf = TransformStamped(child_frame_id=name + '_optical')
            tf.header.frame_id = 'trunk'
            tf.header.stamp = stamp
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = camera.pos
            optical = np.empty(4)
            mj.mju_mulQuat(optical, camera.quat, np.array([0., 1., 0., 0.]))
            (tf.transform.rotation.w, tf.transform.rotation.x,
             tf.transform.rotation.y, tf.transform.rotation.z) = optical
            transforms.append(tf)
        return transforms
