"""Onboard yellow-marker following for the G1 high-level simulator."""
import argparse
from collections import deque
import math
import os
import signal
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from unitree_sdk2py.core import channel
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


def vec(point):
    return np.array([point.x, point.y, point.z])


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def bearing(vector):
    return math.atan2(vector[1], vector[0])


def image_array(msg, dtype, channels):
    return np.ndarray(
        (msg.height, msg.width, channels), dtype=dtype, buffer=msg.data,
        strides=(msg.step, channels * np.dtype(dtype).itemsize, np.dtype(dtype).itemsize),
    )


def yellow_observations(rgb, depth, intrinsics):
    red, green, blue = rgb.astype(np.int16).transpose(2, 0, 1)
    yellow = (
        (red >= 90) & (green >= 75) & (green >= 0.60 * red)
        & (green <= 1.23 * red) & (blue <= 0.56 * green)
        & (green - blue >= 32) & (red - blue >= 38)
    )
    labels, _ = ndimage.label(yellow, structure=np.ones((3, 3), dtype=bool))
    fx, fy, cx, cy = intrinsics
    for index, bounds in enumerate(ndimage.find_objects(labels), 1):
        if bounds is None or any(s.stop - s.start < 2 for s in bounds):
            continue
        d = depth[bounds]
        good = (labels[bounds] == index) & np.isfinite(d) & (d >= 0.28) & (d <= 6.0)
        if np.count_nonzero(good) < 8:
            continue
        z = d[good]
        u0, v0 = np.where(good)[::-1]
        keep = np.abs(z - np.median(z)) < 0.24
        if np.count_nonzero(keep) < 8:
            continue
        z = z[keep]
        u = u0[keep] + bounds[1].start
        v = v0[keep] + bounds[0].start
        yield len(z), np.median(np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z)), axis=0)


def read_points(msg):
    order = ">" if msg.is_bigendian else "<"
    offsets = {field.name: field.offset for field in msg.fields}
    xyz = np.column_stack([
        np.ndarray((msg.height, msg.width), dtype=order + "f4", buffer=msg.data,
                   offset=offsets[axis], strides=(msg.row_step, msg.point_step)).ravel()
        for axis in "xyz"
    ])
    return xyz[np.isfinite(xyz).all(axis=1)]


def compact_objects(points):
    if len(points) < 2:
        return []
    tree = cKDTree(points[:, :2])
    groups = tree.query_ball_tree(tree, 0.34)
    visited = set()
    objects = []
    for i in range(len(points)):
        if i in visited:
            continue
        pending = [i]
        visited.add(i)
        component = []
        while pending:
            j = pending.pop()
            component.append(j)
            for k in groups[j]:
                if k not in visited:
                    visited.add(k)
                    pending.append(k)
        cluster = points[component]
        if len(cluster) >= 2 and np.max(np.ptp(cluster[:, :2], axis=0)) <= 0.95:
            objects.append(np.median(cluster[:, :2], axis=0))
    return objects


class Follower:
    def __init__(self, node, standoff):
        self.node = node
        self.standoff = standoff
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node, qos=qos_profile_sensor_data)
        self.subs = [
            node.create_subscription(typ, topic, callback, qos_profile_sensor_data)
            for typ, topic, callback in (
                (Odometry, "/odom", self.odom),
                (Clock, "/clock", self.clock),
                (CameraInfo, "/camera/camera_info", self.info),
                (Image, "/camera/color/image_raw", self.color),
                (Image, "/camera/depth/image_raw", self.depth),
                (PointCloud2, "/lidar/points", self.cloud),
            )
        ]
        self.sim = 0.0
        self.pose = None
        self.pose_wall = 0.0
        self.camera_wall = 0.0
        self.intrinsics = None
        self.colors = {}
        self.depths = {}
        self.last_image = -1
        self.pending_cloud = None
        self.lidar_stamp = -math.inf
        self.objects = []
        self.lidar_points = np.empty((0, 2))
        self.target = None
        self.last_seen = -math.inf
        self.history = deque()
        self.has_moved = False
        self.walking = False
        self.close_since = None
        self.rejected = []
        self.inspect_started = None
        self.candidate = None
        self.candidate_at = -math.inf
        self.mode = "waiting"
        self.range = math.nan
        self.error = math.nan
        self.completed = False
        self.yellow_pixels = 0

    def clock(self, msg):
        self.sim = msg.clock.sec + 1e-9 * msg.clock.nanosec

    def odom(self, msg):
        self.pose = msg.pose.pose
        self.pose_wall = time.monotonic()

    def info(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def color(self, msg):
        self.colors[stamp(msg)] = msg
        self.camera_wall = time.monotonic()

    def depth(self, msg):
        self.depths[stamp(msg)] = msg

    def cloud(self, msg):
        self.pending_cloud = msg

    def transform(self, frame, msg):
        t = self.tf.lookup_transform("odom_estimate", frame, Time.from_msg(msg.header.stamp)).transform
        q = t.rotation
        return Rotation.from_quat([q.x, q.y, q.z, q.w]), vec(t.translation)

    def process_camera(self):
        paired = self.colors.keys() & self.depths.keys()
        if paired and self.intrinsics:
            key = max(paired)
            rgb, depth = self.colors[key], self.depths[key]
            if key > self.last_image:
                observations = list(yellow_observations(
                    image_array(rgb, np.uint8, 3),
                    image_array(depth, ">f4" if depth.is_bigendian else "<f4", 1)[:, :, 0],
                    self.intrinsics))
                if not observations:
                    self.last_image = key
                    self.yellow_pixels = 0
                else:
                    try:
                        rot, t = self.transform(rgb.header.frame_id, rgb)
                    except TransformException:
                        pass
                    else:
                        self.last_image = key
                        hits = [(size, (rot.apply(p) + t)[:2]) for size, p in observations]
                        self.track(hits, key * 1e-9)
        for frames in (self.colors, self.depths):
            for k in sorted(frames)[:-5]:
                del frames[k]

    def track(self, hits, when):
        interval = when - self.last_seen
        if self.target is not None and interval < 2.0:
            nearby = [(size, point) for size, point in hits if np.linalg.norm(point - self.target) < 0.75]
            if not nearby:
                return
            size, point = min(nearby, key=lambda hit: np.linalg.norm(hit[1] - self.target))
        else:
            size, point = max(hits, key=lambda hit: hit[0])
        self.yellow_pixels = size
        if interval > 1.3:
            self.history.clear()
            self.target = point
        else:
            alpha = 1.0 - math.exp(-interval / 0.22)
            self.target = self.target + alpha * (point - self.target)
        self.last_seen = when
        if not self.history or when - self.history[-1][0] >= 0.47:
            self.history.append((when, self.target.copy()))
            while when - self.history[0][0] > 13.0:
                self.history.popleft()
        recent = [p for t, p in self.history if when - t < 4.0]
        if len(recent) >= 5 and np.linalg.norm(recent[-1] - recent[0]) > 0.48:
            self.has_moved = True

    def process_cloud(self, xy):
        msg = self.pending_cloud
        if msg is None:
            return
        try:
            rot, t = self.transform(msg.header.frame_id, msg)
        except TransformException:
            return
        self.pending_cloud = None
        world = rot.apply(read_points(msg)) + t
        if not len(world):
            return
        ground_z = np.percentile(world[:, 2], 35)
        radius = np.linalg.norm(world[:, :2] - xy, axis=1)
        points = world[
            (world[:, 2] > ground_z + 0.16) & (world[:, 2] < ground_z + 1.40)
            & (radius > 0.58) & (radius < 7.0)
        ]
        self.lidar_points = points[:, :2]
        self.objects = compact_objects(points)
        self.lidar_stamp = stamp(msg) * 1e-9

    def follow(self, xy, yaw):
        delta = self.target - xy
        self.range = float(np.linalg.norm(delta))
        self.error = angle(bearing(delta) - yaw)
        self.mode = "follow"
        self.inspect_started = None
        self.candidate = None

        if self.range > self.standoff + 0.13:
            self.walking = True
        elif self.range < self.standoff + 0.045:
            self.walking = False
        speed = 0.0
        if self.walking:
            speed = float(np.clip(0.86 * (self.range - self.standoff), 0.26, 0.59))
        if self.range < self.standoff - 0.28:
            speed = -0.24
        forward = speed * max(0.0, math.cos(1.13 * self.error))
        if abs(self.error) > 0.93:
            forward = 0.0
        lateral = float(np.clip(0.65 * abs(speed) * math.sin(self.error), -0.18, 0.18))
        yaw_rate = self.turn(self.error)
        if not self.walking and speed >= 0 and abs(self.error) < 0.28:
            self.mode = "hold"
            yaw_rate = 0.0

        recent = [(t, p) for t, p in self.history if self.last_seen - t <= 10.5]
        settled = (
            len(recent) >= 17 and recent[-1][0] - recent[0][0] >= 9.7
            and np.max(np.linalg.norm(np.array([p for _, p in recent]) - recent[0][1], axis=1)) <= 0.26
        )
        if self.mode == "hold" and self.range <= self.standoff + 0.16 and self.sim - self.last_seen <= 0.32:
            if self.close_since is None:
                self.close_since = self.sim
            if self.has_moved and settled and self.sim - self.close_since >= 3.0:
                self.completed = True
                self.mode = "arrived"
                return 0.0, 0.0, 0.0
        else:
            self.close_since = None
        return forward, lateral, yaw_rate

    @staticmethod
    def turn(error):
        if abs(error) < 0.045:
            return 0.0
        return float(np.clip(0.85 * error, -0.20, 0.20))

    def choose_candidate(self, available, xy, yaw):
        if self.candidate is not None:
            nearest = min(available, key=lambda p: np.linalg.norm(p - self.candidate))
            if np.linalg.norm(nearest - self.candidate) < 0.65:
                self.candidate = 0.6 * self.candidate + 0.4 * nearest
                self.candidate_at = self.lidar_stamp
                return
            if self.sim - self.candidate_at < 1.7:
                return

        def cost(p):
            delta = p - xy
            return np.linalg.norm(delta) + abs(angle(bearing(delta) - yaw)) * 0.8

        self.candidate = min(available, key=cost)
        self.candidate_at = self.lidar_stamp
        self.inspect_started = None

    def search(self, xy, yaw):
        self.close_since = None
        self.walking = False
        if self.target is not None and self.sim - self.last_seen < 2.2:
            self.mode = "reacquire"
            self.error = angle(bearing(self.target - xy) - yaw)
            return 0.0, 0.0, self.turn(self.error)

        available = [
            p for p in self.objects
            if all(np.linalg.norm(p - rejected) > 0.57 for rejected in self.rejected)
        ] if self.sim - self.lidar_stamp < 0.8 else []
        if available and self.lidar_stamp > self.candidate_at:
            self.choose_candidate(available, xy, yaw)
        if self.candidate is not None and self.sim - self.candidate_at < 1.7:
            chosen = self.candidate
            delta = chosen - xy
            self.range = float(np.linalg.norm(delta))
            self.error = angle(bearing(delta) - yaw)
            self.mode = "inspect"
            if self.range <= 1.27 and abs(self.error) < 0.27:
                if self.inspect_started is None:
                    self.inspect_started = self.sim
                if self.sim - self.inspect_started >= 2.6:
                    self.rejected.append(chosen)
                    self.candidate = None
                    self.inspect_started = None
            else:
                self.inspect_started = None
            forward = 0.0
            if self.range > 1.17 and abs(self.error) < 0.55:
                forward = float(np.clip(0.62 * (self.range - 1.13), 0.26, 0.40))
            return forward, 0.0, self.turn(self.error)

        self.candidate = None
        self.inspect_started = None
        self.mode = "scan"
        return 0.0, 0.0, 0.19

    def command(self):
        self.range = math.nan
        self.error = math.nan
        now = time.monotonic()
        if self.pose is None or now - self.pose_wall > 0.85 or now - self.camera_wall > 1.45:
            self.mode = "sensor_wait"
            return 0.0, 0.0, 0.0

        xy = vec(self.pose.position)[:2]
        q = self.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.process_camera()
        self.process_cloud(xy)
        if self.sim - self.last_seen <= 0.56:
            vx, vy, wz = self.follow(xy, yaw)
        else:
            vx, vy, wz = self.search(xy, yaw)

        if vx > 0 and self.sim - self.lidar_stamp < 0.7:
            delta = self.lidar_points - xy
            longitudinal = delta @ np.array([math.cos(yaw), math.sin(yaw)])
            lateral = delta @ np.array([-math.sin(yaw), math.cos(yaw)])
            if np.count_nonzero((longitudinal > 0.3) & (longitudinal < 0.74) & (abs(lateral) < 0.28)) >= 2:
                vx = 0.0
        return vx, vy, wz

    def telemetry(self, command):
        p = self.pose.position if self.pose else None
        xy = f"{p.x:.2f},{p.y:.2f},{p.z:.2f}" if p else "-"
        target = ",".join(f"{v:.2f}" for v in self.target) if self.target is not None else "-"
        candidate = ",".join(f"{v:.2f}" for v in self.candidate) if self.candidate is not None else "-"
        velocity = ",".join(f"{value:.2f}" for value in command)
        print(f"t={self.sim:.2f} mode={self.mode} xyh={xy} target={target} candidate={candidate} "
              f"range={self.range:.2f} bearing={self.error:.2f} pixels={self.yellow_pixels} "
              f"objects={len(self.objects)} moved={int(self.has_moved)} cmd={velocity}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--standoff", type=float, default=1.16, help="distance to visible marker surface, in metres")
    parser.add_argument("--seconds", type=float, default=150.0, help="maximum controller runtime in simulation seconds")
    args = parser.parse_args()

    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    rclpy.init()
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    node = rclpy.create_node("g1_yellow_follower")
    follower = Follower(node, args.standoff)
    channel.ChannelConfigHasInterface = (
        '<CycloneDDS><Domain Id="any"><General><Interfaces>'
        '<NetworkInterface name="$__IF_NAME__$" multicast="true"/>'
        '</Interfaces></General></Domain></CycloneDDS>'
    )
    channel.ChannelFactoryInitialize(int(os.environ["G1_SDK_DOMAIN_ID"]), "lo")
    client = LocoClient()
    client.SetTimeout(0.22)
    client.Init()
    start = None
    last_print = -math.inf
    last_mode = None
    next_command = 0.0
    clock_at = time.monotonic()
    prev_sim = 0.0
    faults = 0
    outcome = "interrupted"
    try:
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.015)
            now = time.monotonic()
            if follower.sim > prev_sim:
                prev_sim = follower.sim
                clock_at = now
                if start is None:
                    start = follower.sim
            if now - clock_at > 12.0:
                outcome = "clock_timeout"
                break
            if start is not None and follower.sim - start >= args.seconds:
                outcome = "search_timeout"
                break
            if now < next_command:
                continue
            next_command = now + 0.095
            cmd = follower.command()
            rc = client.SetVelocity(*cmd, 0.4)
            if rc:
                faults += 1
                if faults >= 8:
                    outcome = f"sdk_error_{rc}"
                    break
            else:
                faults = 0
            if follower.mode != last_mode or follower.sim - last_print >= 1.0:
                follower.telemetry(cmd)
                last_mode, last_print = follower.mode, follower.sim
            if follower.completed:
                outcome = "arrived"
                break
    finally:
        for _ in range(4):
            if client.SetVelocity(0.0, 0.0, 0.0, 0.4) == 0:
                time.sleep(0.11)
        print(f"result={outcome} sim_t={follower.sim:.2f}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if outcome == "arrived" else 1


if __name__ == "__main__":
    raise SystemExit(main())
