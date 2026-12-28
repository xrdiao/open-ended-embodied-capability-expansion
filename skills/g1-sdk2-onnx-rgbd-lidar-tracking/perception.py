"""Time-aligned target observations from public ROS RGB-D, LiDAR and TF."""
from collections import deque
from dataclasses import dataclass

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage, sparse
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


@dataclass
class Pose:
    position: np.ndarray
    rotation: Rotation

    def apply(self, points):
        return self.rotation.apply(points) + self.position

    def compose(self, child):
        return Pose(self.apply(child.position), self.rotation * child.rotation)

    def from_world(self, points):
        return self.rotation.inv().apply(points - self.position)


def transform_pose(transform):
    p, q = transform.translation, transform.rotation
    return Pose(np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]))


def image_array(msg):
    if msg.encoding == "rgb8":
        return np.ndarray((msg.height, msg.width, 3), np.uint8, msg.data,
                          strides=(msg.step, 3, 1))
    if msg.encoding == "32FC1":
        dtype = ">f4" if msg.is_bigendian else "<f4"
        return np.ndarray((msg.height, msg.width), dtype, msg.data,
                          strides=(msg.step, 4))
    raise ValueError(msg.encoding)


def write_rgb(path, rgb):
    height, width, _ = rgb.shape
    with open(path, "wb") as output:
        output.write(f"P6\n{width} {height}\n255\n".encode())
        output.write(rgb.tobytes())


def yellow_markers(rgb, depth, k):
    """Return optical 3-D locations and pixel support of coherent yellow regions."""
    red, green, blue = rgb.astype(np.float32).transpose(2, 0, 1)
    mask = ((red >= 82) & (green >= 68) & (green >= .67 * red)
            & (green <= 1.15 * red) & (blue <= .59 * green)
            & (red - blue >= 43))
    labels, _ = ndimage.label(mask, structure=np.ones((3, 3)))
    candidates = []
    for label, bounds in enumerate(ndimage.find_objects(labels), 1):
        if bounds is None:
            continue
        rows, cols = bounds
        height, width = rows.stop - rows.start, cols.stop - cols.start
        if min(height, width) < 4 or height * width < 32:
            continue
        patch = depth[bounds]
        valid = (labels[bounds] == label) & np.isfinite(patch)
        ys, xs = np.nonzero(valid)
        if len(xs) < 24:
            continue
        values = patch[ys, xs]
        z = np.median(values)
        good = np.abs(values - z) < .20
        if np.count_nonzero(good) < .58 * len(xs):
            continue
        u = np.median(xs[good]) + cols.start
        v = np.median(ys[good]) + rows.start
        optical = np.array([(u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z])
        candidates.append((optical, int(np.count_nonzero(good)), [u, v]))
    return candidates


def obstacles_and_objects(msg, lidar_pose, base_pose):
    """Estimate the floor and group remaining returns in the horizontal plane."""
    if [(f.name, f.offset) for f in msg.fields[:3]] != [("x", 0), ("y", 4), ("z", 8)]:
        raise ValueError("Unexpected LiDAR fields")
    dtype = ">f4" if msg.is_bigendian else "<f4"
    points = np.ndarray((msg.height, msg.width, 3), dtype, msg.data,
                        strides=(msg.row_step, msg.point_step, 4)).reshape(-1, 3)
    points = lidar_pose.apply(points[np.all(np.isfinite(points), axis=1)])
    xy = points[:, :2]
    delta = xy - base_pose.position[:2]
    radii = np.linalg.norm(delta, axis=1)
    floor_sample = points[(radii > 1.1) & (radii < 6.), 2]
    if len(floor_sample) < 15:
        return np.empty((0, 2)), [], None
    bins = np.round(floor_sample / .07).astype(int)
    levels, counts = np.unique(bins, return_counts=True)
    level = levels[np.argmax(counts)] * .07
    floor = float(np.median(floor_sample[np.abs(floor_sample - level) < .04]))
    height = points[:, 2] - floor
    mask = (height > .13) & (height < 1.75) & (radii > .48) & (radii < 9.)
    blocks = xy[mask]
    heights = height[mask]
    if len(blocks) == 0:
        return blocks, [], floor
    graph = cKDTree(blocks).sparse_distance_matrix(
        cKDTree(blocks), .31, output_type="coo_matrix"
    )
    count, labels = sparse.csgraph.connected_components(graph, directed=False)
    objects = []
    for i in range(count):
        selected = labels == i
        returns = blocks[selected]
        if len(returns) < 2:
            continue
        extent = float(np.linalg.norm(np.ptp(returns, axis=0)))
        if extent > .80 or np.max(heights[selected]) < .31:
            continue
        center = np.median(returns, axis=0)
        line = center - base_pose.position[:2]
        center += .11 * line / np.linalg.norm(line)
        objects.append((center, len(returns), extent))
    return blocks, objects, floor


class Sensors:
    def __init__(self, node):
        self.transforms = {}
        self.latest = {}
        topics = [
            ("rgb", Image, "/camera/color/image_raw"),
            ("depth", Image, "/camera/depth/image_raw"),
            ("info", CameraInfo, "/camera/camera_info"),
            ("lidar", PointCloud2, "/lidar/points"),
            ("odom", Odometry, "/odom"),
        ]
        for key, kind, topic in topics:
            node.create_subscription(
                kind, topic, lambda msg, k=key: self._update(k, msg),
                qos_profile_sensor_data
            )
        node.create_subscription(TFMessage, "/tf", self._transform,
                                 qos_profile_sensor_data)

    def _update(self, key, msg):
        self.latest[key] = msg

    def _transform(self, msg):
        for t in msg.transforms:
            key = t.child_frame_id
            self.transforms.setdefault(key, deque(maxlen=65)).append(
                (stamp(t), transform_pose(t.transform))
            )

    def pose(self, key, t):
        history = self.transforms.get(key)
        if not history:
            return None
        sample, pose = min(tuple(history), key=lambda item: abs(item[0] - t))
        return pose if abs(sample - t) < .12 else None

    def sensor_pose(self, frame, t):
        base = self.pose("base_link", t)
        torso = self.pose("torso_link", t)
        sensor = self.pose(frame, t)
        if base is None or torso is None or sensor is None:
            return None
        return base.compose(torso).compose(sensor)

    def rgbd(self):
        rgb = self.latest.get("rgb")
        depth = self.latest.get("depth")
        info = self.latest.get("info")
        if rgb is None or depth is None or info is None or stamp(rgb) != stamp(depth):
            return None
        t = stamp(rgb)
        pose = self.sensor_pose(rgb.header.frame_id, t)
        if pose is None:
            return None
        return t, pose, rgb, depth, info.k

    def triangulate(self, frame):
        _, pose, rgb, depth, k = frame
        return [
            (pose.apply(point), area, pixel)
            for point, area, pixel in yellow_markers(image_array(rgb), image_array(depth), k)
        ]

    def lidar(self):
        msg = self.latest.get("lidar")
        if msg is None:
            return None
        t = stamp(msg)
        base = self.pose("base_link", t)
        lidar = self.sensor_pose(msg.header.frame_id, t)
        if base is None or lidar is None:
            return None
        return t, msg, lidar, base

