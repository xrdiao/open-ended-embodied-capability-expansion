"""Track a colored marker using the public ANYmal C ROS 2 simulator topics."""

import argparse
import json
import math
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from PIL import Image as PillowImage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy import ndimage
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_srvs.srv import Trigger


# Public robot/anymal_c.xml. Both RGB camera and LiDAR are level in base_link.
RGB_ORIGIN = np.array([.53, 0., .015])
LIDAR_ORIGIN = np.array([-.364, 0., .18])


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def locate_marker(msg, previous):
    rgb = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8, buffer=bytes(msg.data),
                     strides=(msg.step, 3, 1))
    hue, sat, val = np.asarray(PillowImage.fromarray(rgb).convert("HSV")).transpose(2, 0, 1)
    mask = (hue >= 21) & (hue <= 51) & (sat >= 100) & (val >= 85)
    labels, _ = ndimage.label(mask)
    counts = np.bincount(labels.ravel())
    best = None
    for label, (rows, cols) in enumerate(ndimage.find_objects(labels), 1):
        height, width = rows.stop - rows.start, cols.stop - cols.start
        area = int(counts[label])
        if area < 24 or min(width, height) < 3 or area < .28 * width * height:
            continue
        yy, xx = np.nonzero(labels[rows, cols] == label)
        center = (cols.start + xx.mean(), rows.start + yy.mean())
        score = math.log(area)
        if previous is not None:
            score -= math.dist(center, previous) / 95
        if best is None or score > best[0]:
            best = score, center, area, width, label
    if best is None:
        return rgb, None
    _, center, area, width, label = best
    pixels = ndimage.binary_dilation(labels == label, iterations=4)
    return rgb, (center, area, width, pixels)


def cloud_points(msg):
    offsets = {field.name: field.offset for field in msg.fields}
    fmt = ">f4" if msg.is_bigendian else "<f4"
    layout = np.dtype({"names": ["x", "y", "z"], "formats": [fmt] * 3,
                       "offsets": [offsets[key] for key in ("x", "y", "z")],
                       "itemsize": msg.point_step})
    points = np.ndarray((msg.height, msg.width), dtype=layout, buffer=bytes(msg.data),
                        strides=(msg.row_step, msg.point_step))
    xyz = np.column_stack([points[key].ravel() for key in ("x", "y", "z")])
    return xyz[np.isfinite(xyz).all(axis=1)] + LIDAR_ORIGIN


def project_range(points, intrinsics, pixels):
    fx, fy, cx, cy = intrinsics
    base = points[points[:, 0] > RGB_ORIGIN[0] + .12]
    x, y, z = (base - RGB_ORIGIN).T
    cols = np.rint(cx - fx * y / x).astype(int)
    rows = np.rint(cy - fy * z / x).astype(int)
    height, width = pixels.shape
    valid = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
    matched = base[valid][pixels[rows[valid], cols[valid]]]
    ranges = np.sort(np.hypot(matched[:, 0], matched[:, 1]))
    if len(ranges) < 2:
        return None, len(ranges)
    pair = np.flatnonzero(np.diff(ranges) < .16)
    if not pair.size:
        return None, len(ranges)
    nearest = ranges[pair[0]]
    return float(np.median(ranges[ranges <= nearest + .18])), len(ranges)


def orientation(odom):
    q = odom.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    up = np.array([2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x),
                   1 - 2 * (q.x**2 + q.y**2)])
    return yaw, up


class Robot(Node):
    def __init__(self):
        super().__init__("anymal_marker_follower")
        self.samples = {}
        self.velocity = self.create_publisher(Twist, "/cmd_vel", 10)
        self.stop_service = self.create_client(Trigger, "/control/stop")
        for key, topic, msg_type, qos in (
            ("rgb", "/camera/front_rgb/image_raw", Image, qos_profile_sensor_data),
            ("info", "/camera/front_rgb/camera_info", CameraInfo, qos_profile_sensor_data),
            ("lidar", "/lidar/points", PointCloud2, qos_profile_sensor_data),
            ("odom", "/odom", Odometry, 10),
            ("height", "/body_height", PointStamped, qos_profile_sensor_data),
        ):
            self.create_subscription(msg_type, topic,
                                     lambda msg, name=key: self.remember(name, msg), qos)

    def remember(self, key, msg):
        self.samples[key] = (time.monotonic(), msg)

    def recent(self, key, age):
        received, msg = self.samples.get(key, (-math.inf, None))
        return msg if time.monotonic() - received <= age else None

    def command(self, forward=0., turn=0.):
        msg = Twist()
        msg.linear.x = float(forward)
        msg.angular.z = float(turn)
        self.velocity.publish(msg)

    def stop(self):
        self.command()
        if not self.stop_service.wait_for_service(timeout_sec=1.0):
            return False
        pending = self.stop_service.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, pending, timeout_sec=2.0)
        return bool(pending.done() and pending.result().success)


def emit(**event):
    print(json.dumps(event, allow_nan=False), flush=True)


def follow(robot, args, interrupted):
    start = time.monotonic()
    last_frame = None
    previous = None
    last_seen = -math.inf
    last_bearing = .3
    scan = 1.
    target = initial = anchor = None
    travel = 0.
    settled = None
    holding = False
    last_fix = -math.inf
    last_log = -math.inf
    sensor_warning = -math.inf
    while not interrupted() and time.monotonic() - start < args.seconds:
        rclpy.spin_once(robot, timeout_sec=.04)
        rgb_msg = robot.recent("rgb", .55)
        cloud = robot.recent("lidar", .55)
        odom = robot.recent("odom", .5)
        height_msg = robot.recent("height", .5)
        if any(msg is None for msg in (rgb_msg, cloud, odom, height_msg)):
            if time.monotonic() - sensor_warning > 3.:
                robot.command()
                emit(stage="waiting_for_sensors", topics=sorted(robot.samples))
                sensor_warning = time.monotonic()
            settled = None
            continue
        yaw, up = orientation(odom)
        height = height_msg.point.z
        if up[2] < .82 or height < .23:
            if last_frame is None and time.monotonic() - start < 7.:
                continue
            emit(stage="pose_guard", height=height, up=float(up[2]))
            return "pose_guard"
        t = stamp(rgb_msg)
        if t == last_frame:
            continue
        last_frame = t
        if abs(t - stamp(cloud)) > .32 or abs(t - stamp(odom)) > .32:
            robot.command()
            settled = None
            if time.monotonic() - sensor_warning > 3.:
                emit(stage="sensor_timestamp_gap", rgb=t, lidar=stamp(cloud), odom=stamp(odom))
                sensor_warning = time.monotonic()
            continue
        info = robot.recent("info", 2.)
        if info is not None and info.k[0] > 0:
            intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])
        else:
            intrinsics = (rgb_msg.height / 2, rgb_msg.height / 2,
                          (rgb_msg.width - 1) / 2, (rgb_msg.height - 1) / 2)
        rgb, marker = locate_marker(rgb_msg, previous if t - last_seen < .8 else None)
        xyz = cloud_points(cloud)
        points = xyz[(xyz @ up + height > .11) & (xyz[:, 0] > .58)]
        corridor = points[(abs(points[:, 1]) < .37) & (points[:, 0] > .67), 0]
        clearance = float(corridor.min(initial=3.))
        speed = turn = 0.
        area = hits = 0
        distance = bearing = None
        stage = "search"
        if marker is None:
            holding = False
            settled = None
            if t - last_seen > .25:
                turn = .32 * scan
        else:
            previous, area, pixel_width, pixels = marker
            bearing = math.atan2(intrinsics[2] - previous[0], intrinsics[0])
            if abs(bearing) > .07:
                last_bearing = bearing
                scan = math.copysign(1., last_bearing)
            if last_seen == -math.inf:
                PillowImage.fromarray(rgb).save(args.output / "first_marker.jpg")
                emit(stage="first_marker", t=t, area=area, bearing=bearing)
            last_seen = t
            distance, hits = project_range(points, intrinsics, pixels)
            if abs(bearing) > .032:
                turn = float(np.clip(1.65 * bearing, -.38, .38))
            stage = "track"
            if distance is None:
                holding = False
                settled = None
                if abs(bearing) < .25 and clearance > 1.30 and pixel_width < 52:
                    speed = .13
                    stage = "approach_for_range"
            else:
                speed = min(.40, max(0., .95 * (distance - .97)))
                if speed < .045:
                    speed = 0.
                speed *= max(0., 1. - (abs(bearing) / .62)**2)
                # Stop the gait near a visible marker; hysteresis absorbs image shake.
                range_limit = 1.26 if holding else 1.11
                bearing_limit = .53 if holding else .42
                was_holding = holding
                holding = distance <= range_limit and abs(bearing) <= bearing_limit
                if holding:
                    speed = turn = 0.
                    if not was_holding:
                        emit(stage="hold_stop", t=t, accepted=robot.stop())
                pose, twist = odom.pose.pose.position, odom.twist.twist
                global_bearing = yaw + bearing * (distance - RGB_ORIGIN[0]) / distance
                fix = np.array([pose.x, pose.y]) + distance * np.array(
                    [math.cos(global_bearing), math.sin(global_bearing)])
                target = fix if target is None else .78 * target + .22 * fix
                if initial is None:
                    initial = target.copy()
                travel = max(travel, float(np.linalg.norm(target - initial)))
                robot_speed = math.hypot(twist.linear.x, twist.linear.y)
                close = (holding and distance >= .72 and robot_speed < .10 and
                         abs(twist.angular.z) < .14)
                if travel < .60 or not close or t - last_fix > .65:
                    settled = None
                elif settled is None or np.linalg.norm(target - anchor) > .23:
                    settled, anchor = t, target.copy()
                elif t - settled >= args.hold:
                    PillowImage.fromarray(rgb).save(args.output / "final_marker.jpg")
                    emit(stage="marker_settled", t=t, range_m=distance, target_travel_m=travel,
                         target_xy=target.tolist(), robot_xy=[pose.x, pose.y],
                         settled_s=t - settled, robot_speed_mps=robot_speed)
                    return "marker_settled"
                last_fix = t
            speed = min(speed, max(0., 1.3 * (clearance - .80)))
        if not holding:
            robot.command(speed, turn)
        if t - last_log >= .8:
            last_log = t
            pose = odom.pose.pose.position
            emit(stage=stage, t=round(t, 2), robot_xy=[round(pose.x, 3), round(pose.y, 3)],
                 yaw=round(yaw, 3), height=round(height, 3), range_m=distance, hits=hits,
                 bearing=bearing, area=area, speed=speed, turn=turn, clearance=clearance,
                 target_travel_m=travel, settled_s=0. if settled is None else t - settled)
    return "interrupted" if interrupted() else "time_limit"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=240., help="wall time limit")
    parser.add_argument("--hold", type=float, default=16., help="terminal dwell in sim seconds")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot()
    stopping = False

    def interrupt(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    try:
        outcome = follow(robot, args, lambda: stopping)
    finally:
        try:
            emit(stage="stop", accepted=robot.stop())
        finally:
            robot.destroy_node()
            rclpy.shutdown()
    emit(stage="outcome", result=outcome)
    return 0 if outcome == "marker_settled" else 2


if __name__ == "__main__":
    raise SystemExit(main())
