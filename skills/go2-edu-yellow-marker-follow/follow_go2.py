#!/usr/bin/env python3
"""Follow a person using the public Go2 camera and local odometry."""

import argparse
from collections import deque
from dataclasses import dataclass
from importlib.metadata import PackageNotFoundError, version
from io import BytesIO
import json
import math
import os
from pathlib import Path
import signal
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread
from time import monotonic
from zipfile import ZipFile

import numpy as np
from PIL import Image


WORK = Path(__file__).resolve().parent
CAMERA_OFFSET = np.array((0.30, 0.0, 0.14))
CAMERA_PITCH = math.radians(5.0)
LIDAR_OFFSET = np.array((0.04, 0.0, 0.18))
FOCAL_PER_HEIGHT = 0.5 / math.tan(math.radians(58.0) / 2)
FOLLOW_DISTANCE = 1.98
BILINEAR = getattr(Image, "Resampling", Image).BILINEAR
STEERING_OFFSETS = np.radians((0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75))


def log(kind, **values):
    print(json.dumps({"event": kind, **values}, separators=(",", ":")), flush=True)


def package_version(name):
    try:
        return version(name)
    except PackageNotFoundError:
        return None


def clamp(value, low, high):
    return min(high, max(low, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation(roll, pitch, yaw):
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return np.array(((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                     (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                     (-sp, cp * sr, cp * cr)))


@dataclass(frozen=True)
class Pose:
    t: float
    xy: np.ndarray
    height: float
    roll: float
    pitch: float
    yaw: float
    stamp: float


@dataclass(frozen=True)
class Detection:
    box: np.ndarray
    score: float
    colors: np.ndarray


def shirt_colors(rgb, box):
    left, top, right, bottom = box
    width, height = right - left, bottom - top
    x0, x1 = int(left + width * 0.25), int(right - width * 0.25)
    y0, y1 = int(top + height * 0.24), int(top + height * 0.52)
    pixels = rgb[y0:max(y0 + 1, y1), x0:max(x0 + 1, x1)]
    indices = (pixels.astype(np.int32) // 64) @ np.array((16, 4, 1))
    hist = np.bincount(indices.ravel(), minlength=64).astype(float)
    return hist / max(1, hist.sum())


class PersonDetector:
    def __init__(self, model):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.session = ort.InferenceSession(str(model), sess_options=options,
                                            providers=["CPUExecutionProvider"])
        input_info = self.session.get_inputs()[0]
        self.input_name = input_info.name
        self.height, self.width = (dimension if isinstance(dimension, int) else 640
                                   for dimension in input_info.shape[-2:])
        self.canvas = np.full((self.height, self.width, 3), 114, dtype=np.uint8)
        self.peak = 0.0

    def detect(self, jpeg):
        with Image.open(BytesIO(jpeg)) as source:
            image = source.convert("RGB")
        width, height = image.size
        ratio = min(self.width / width, self.height / height)
        nw, nh = round(width * ratio), round(height * ratio)
        dx, dy = (self.width - nw) // 2, (self.height - nh) // 2
        self.canvas[dy:dy + nh, dx:dx + nw] = image.resize((nw, nh), BILINEAR)
        tensor = np.ascontiguousarray(self.canvas.transpose(2, 0, 1)[None], dtype=np.float32)
        tensor *= 1.0 / 255.0
        output = self.session.run(None, {self.input_name: tensor})[0][0]
        self.peak = float(output[4].max())
        indices = np.flatnonzero(output[4] >= 0.11)
        indices = indices[np.argsort(output[4, indices])[::-1]][:80]
        rgb = np.asarray(image)
        detections = []
        for index in indices:
            x, y, w, h, score = output[:5, index]
            box = (np.array((x - w / 2, y - h / 2, x + w / 2, y + h / 2)) - (dx, dy, dx, dy)) / ratio
            box = np.clip(box, (0, 0, 0, 0), (width - 1, height - 1, width - 1, height - 1))
            if box[2] - box[0] < 5 or box[3] - box[1] < 20:
                continue
            if any(iou(box, detection.box) > 0.50 for detection in detections):
                continue
            detections.append(Detection(box, float(score), shirt_colors(rgb, box)))
            if len(detections) == 8:
                break
        return width, height, detections


def iou(first, second):
    overlap = np.maximum(0, np.minimum(first[2:], second[2:]) - np.maximum(first[:2], second[:2]))
    intersection = overlap.prod()
    union = (first[2:] - first[:2]).prod() + (second[2:] - second[:2]).prod() - intersection
    return intersection / max(union, 1)


def ground_position(box, width, height, pose):
    left, top, right, foot = box
    f = height * FOCAL_PER_HEIGHT
    # Project the bottom centre to the ground using the camera mount and IMU attitude.
    u = ((left + right) / 2 - width / 2) / f
    v = (foot - height / 2) / f
    cp, sp = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    body_to_world = rotation(pose.roll, pose.pitch, pose.yaw)
    ray = body_to_world @ (cp + sp * v, -u, sp - cp * v)
    origin = body_to_world @ CAMERA_OFFSET
    camera_height = pose.height + origin[2]
    scale = -camera_height / ray[2] if ray[2] < -0.02 else math.inf
    if scale > 14.0:
        # The ground-plane intersection becomes ill-conditioned near the horizon.
        scale = min(14.0, 1.65 * f / (foot - top))
    target_offset = origin[:2] + ray[:2] * scale
    return pose.xy + target_offset


def lidar_target(point, detection, height, pose, points, prediction):
    if points is None or not len(points):
        return None
    direction = point - pose.xy
    distance = float(np.linalg.norm(direction))
    direction /= max(0.01, distance)
    offsets = points[:, :2] - pose.xy
    along = offsets @ direction
    across = offsets @ (-direction[1], direction[0])
    apparent_width = (detection.box[2] - detection.box[0]) / (height * FOCAL_PER_HEIGHT)
    half_width = clamp(apparent_width * (distance - 0.30) * 0.38, 0.14, 0.34)
    gate = 0.40 + 0.14 * distance
    reference = distance
    if prediction is not None:
        predicted_depth = float((prediction - pose.xy) @ direction)
        if abs(predicted_depth - distance) < gate:
            reference = 0.70 * predicted_depth + 0.30 * distance
    matches = (np.abs(across) < half_width) & (np.abs(along - reference) < gate)
    if np.count_nonzero(matches) < 3:
        return None
    depths = along[matches]
    heights = points[matches, 2]
    order = np.argsort(depths)
    splits = np.flatnonzero(np.diff(depths[order]) > 0.26) + 1
    clusters = np.split(order, splits)
    ranges = [float(np.median(depths[group])) + 0.10 for group in clusters
              if len(group) >= 3 and np.ptp(heights[group]) >= 0.13]
    if not ranges:
        return None
    depth = min(ranges, key=lambda candidate: abs(candidate - reference))
    return pose.xy + depth * direction


class PersonTrack:
    def __init__(self):
        self.xy = None
        self.velocity = np.zeros(2)
        self.last_seen = None
        self.colors = None
        self.measurements = deque()
        self.box = None
        self.score = 0.0
        self.hits = 0
        self.lidar_hits = 0
        self.source = None
        self.vision_range = None
        self.search_side = 1.0

    def update(self, detections, width, height, pose, lidar):
        age = math.inf if self.last_seen is None else pose.t - self.last_seen
        prediction = None if self.xy is None else self.xy + min(age, 0.8) * self.velocity
        choices = []
        for detection in detections:
            point = ground_position(detection.box, width, height, pose)
            offset = point - pose.xy
            bearing = abs(wrap(math.atan2(offset[1], offset[0]) - pose.yaw))
            rating = detection.score - 0.20 * bearing - 0.013 * np.linalg.norm(offset)
            if prediction is not None:
                color_match = np.minimum(self.colors, detection.colors).sum()
                error = np.linalg.norm(point - prediction)
                gate = 0.85 + 0.24 * np.linalg.norm(offset) + 1.1 * min(age, 1.5)
                if age > 0.5 and detection.score < 0.23 and color_match < 0.46:
                    continue
                if error > gate and (age < 1.4 or color_match < 0.4):
                    continue
                rating += 0.22 * color_match - 0.19 * min(4.0, error)
            elif detection.score < 0.25:
                continue
            choices.append((rating, point, detection))
        if not choices:
            return
        _, point, detection = max(choices, key=lambda choice: choice[0])
        self.vision_range = float(np.linalg.norm(point - pose.xy))
        ranged_point = lidar_target(point, detection, height, pose, lidar, prediction if age < 0.65 else None)
        self.source = "camera"
        if ranged_point is not None:
            point = 0.88 * ranged_point + 0.12 * point
            self.source = "lidar"
            self.lidar_hits += 1
        if age > 0.8:
            self.measurements.clear()
            self.velocity = np.zeros(2)
            self.xy = point
        else:
            residual = point - prediction
            residual_length = np.linalg.norm(residual)
            innovation_limit = 0.18 + 0.08 * self.vision_range + 0.65 * age
            point = prediction + residual * min(1.0, innovation_limit / max(0.01, residual_length))
            self.xy = 0.48 * point + 0.52 * prediction
        self.measurements.append((pose.t, point))
        while len(self.measurements) > 1 and pose.t - self.measurements[0][0] > 0.82:
            self.measurements.popleft()
        if len(self.measurements) >= 3 and pose.t - self.measurements[0][0] >= 0.30:
            times = np.array([entry[0] for entry in self.measurements])
            points = np.array([entry[1] for entry in self.measurements])
            i, j = np.nonzero(times[None, :] - times[:, None] >= 0.29)
            velocity = np.median((points[j] - points[i]) / (times[j] - times[i])[:, None], axis=0)
            speed = np.linalg.norm(velocity)
            self.velocity = 0.68 * self.velocity + 0.32 * velocity * min(1.0, 1.65 / max(0.01, speed))
        self.last_seen = pose.t
        self.box = detection.box
        self.score = detection.score
        lateral_speed = float(self.velocity @ (-math.sin(pose.yaw), math.cos(pose.yaw)))
        observed_bearing = wrap(math.atan2(self.xy[1] - pose.xy[1], self.xy[0] - pose.xy[0]) - pose.yaw)
        if abs(lateral_speed) > 0.12:
            self.search_side = math.copysign(1.0, lateral_speed)
        elif abs(observed_bearing) > 0.05:
            self.search_side = math.copysign(1.0, observed_bearing)
        if self.colors is None:
            self.colors = detection.colors
        elif detection.score > 0.40:
            self.colors = 0.93 * self.colors + 0.07 * detection.colors
        self.hits += 1


def follow_command(track, pose, now, search_origin, moving):
    if track.last_seen is None:
        yaw = 0.54 if now - search_origin > 1.5 else 0.0
        return 0.0, yaw, None, None, "acquire"
    age = now - track.last_seen
    point = track.xy + min(age + 0.16, 1.12) * track.velocity
    offset = point - pose.xy
    distance = float(np.linalg.norm(offset))
    bearing = wrap(math.atan2(offset[1], offset[0]) - pose.yaw)
    if age > 6.5:
        return 0.0, 0.58, distance, bearing, "scan"
    if age > 1.10:
        sweep_time = age - 1.10
        sweep = min(1.50, 0.75 + 0.17 * sweep_time) * track.search_side * math.sin(sweep_time * 1.55)
        return 0.0, clamp(1.7 * wrap(bearing + sweep), -0.80, 0.80), distance, bearing, "search"
    yaw = clamp(2.4 * bearing, -1.45, 1.45) if abs(bearing) > 0.045 else 0.0
    if track.hits < 2:
        return 0.0, yaw, distance, bearing, "coast"
    radial_speed = float(track.velocity @ offset) / max(distance, 0.01)
    still_distance = FOLLOW_DISTANCE + (0.14 if moving else 0.19)
    if radial_speed < 0.17 and distance < still_distance:
        return 0.0, yaw, distance, bearing, "follow"
    feedforward = clamp((radial_speed - 0.09) * 0.86, 0.0, 1.12)
    speed = clamp(1.12 * (distance - FOLLOW_DISTANCE - 0.04) + feedforward, 0.0, 1.30)
    speed *= clamp((distance - 1.45) / 0.60, 0.0, 1.0)
    speed *= clamp((1.08 - abs(bearing)) / 0.75, 0.0, 1.0)
    phase = "follow"
    if age > 0.35:
        phase = "coast"
        speed = min(speed, 0.66) * clamp((1.10 - age) / 0.48, 0.0, 1.0)
    return speed if speed > 0.065 else 0.0, yaw, distance, bearing, phase


def occlusion_waypoints(pose, points, bearing, distance):
    """Find two waypoints around the closer edge of an object blocking the old sightline."""
    direction = np.array((math.cos(pose.yaw + bearing), math.sin(pose.yaw + bearing)))
    left = np.array((-direction[1], direction[0]))
    offsets = points[:, :2] - pose.xy
    along, across = offsets @ direction, offsets @ left
    central = (along > 0.38) & (along < min(2.35, distance - 0.47)) & (abs(across) < 0.17)
    if np.count_nonzero(central) < 5:
        return None
    near_depth = np.min(along[central])
    near_face = central & (along < near_depth + 0.23)
    if np.count_nonzero(near_face) < 5 or np.ptp(points[near_face, 2]) < 0.34:
        return None
    depth = np.median(along[near_face])
    face = np.sort(across[(abs(along - depth) < 0.34) & (abs(across) < 1.85)])
    groups = np.split(face, np.flatnonzero(np.diff(face) > 0.17) + 1)
    edge = min(groups, key=lambda group: np.min(abs(group), initial=np.inf))
    if len(edge) < 8 or np.ptp(edge) < 0.26:
        return None
    # Keep the first waypoint clear of the front face and the second outside its edge.
    side_positions = (edge[0] - 0.53, edge[-1] + 0.53)
    lateral = min(side_positions, key=abs)
    if abs(lateral) > 1.55:
        return None
    deflect = lateral * left
    approach = pose.xy + max(0.02, depth - 0.65) * direction + deflect
    peek = pose.xy + min(depth + 0.77, distance - 0.74) * direction + deflect
    return deque((approach, peek))


def steer(speed, direct, pose, points, previous_offset):
    """Choose a clear near-field direction while the camera keeps facing the person."""
    if speed <= 0.0:
        return 0.0, 0.0, previous_offset, False
    if points is None or len(points) == 0:
        return speed * math.cos(direct), clamp(speed * math.sin(direct), -0.58, 0.58), 0.0, False
    offsets = points[:, :2] - pose.xy
    near = ((offsets ** 2).sum(axis=1) < 1.65 ** 2) & (points[:, 2] < 1.35)
    offsets = offsets[near]
    angles = direct + STEERING_OFFSETS
    axes = np.column_stack((np.cos(angles + pose.yaw), np.sin(angles + pose.yaw)))
    along = offsets @ axes.T
    across = offsets @ np.column_stack((-axes[:, 1], axes[:, 0])).T
    in_path = (along > 0.04) & (np.abs(across) < 0.34)
    clearance = np.min(np.where(in_path, along, np.inf), axis=0, initial=np.inf)
    lookahead = 0.62 + 0.47 * speed
    if clearance[0] >= lookahead:
        return speed * math.cos(direct), clamp(speed * math.sin(direct), -0.58, 0.58), 0.0, False
    feasible = (np.abs(angles) < 1.48) & (clearance >= 0.53)
    if not feasible.any():
        return 0.0, 0.0, previous_offset, True
    progress = np.minimum(1.0, (clearance - 0.46) / (lookahead - 0.46))
    scores = progress * np.cos(STEERING_OFFSETS) - 0.14 * abs(STEERING_OFFSETS - previous_offset)
    index = int(np.argmax(np.where(feasible, scores, -np.inf)))
    speed *= progress[index]
    vx = speed * math.cos(angles[index])
    vy = clamp(speed * math.sin(angles[index]), -0.58, 0.58)
    return vx, vy, STEERING_OFFSETS[index], True


def read_cloud(message):
    fields = {field.name: field.offset for field in message.fields if field.datatype == 7}
    if not all(axis in fields for axis in "xyz"):
        return None
    endian = ">" if message.is_bigendian else "<"
    data = bytes(message.data)
    coordinates = [np.ndarray((message.height, message.width), dtype=endian + "f4", buffer=data,
                              offset=fields[axis], strides=(message.row_step, message.point_step))
                   for axis in "xyz"]
    return np.stack(coordinates, axis=-1).reshape(-1, 3)


def lidar_points(message, pose):
    if message.header.frame_id != "utlidar_lidar" or not message.width or not message.height:
        return None
    points = read_cloud(message)
    if points is None:
        return None
    rotation_to_world = rotation(pose.roll, pose.pitch, pose.yaw)
    points = (points + LIDAR_OFFSET) @ rotation_to_world.T
    points[:, 2] += pose.height
    visible = (np.hypot(points[:, 0], points[:, 1]) > 0.39) & (points[:, 2] > 0.21) & (points[:, 2] < 2.2)
    points = points[visible]
    points[:, :2] += pose.xy
    return points


def run(args, stop, initial_time):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    from unitree_sdk2py.go2.video.video_client import VideoClient
    from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

    pose = None
    frame = None
    cloud = None
    camera_failed = False

    def on_state(state):
        nonlocal pose
        pose = Pose(monotonic(), np.array(state.position[:2]), float(state.body_height),
                    *map(float, state.imu_state.rpy), state.stamp.sec + 1e-9 * state.stamp.nanosec)

    def on_cloud(message):
        nonlocal cloud
        cloud_pose = pose
        if cloud_pose is not None:
            cloud = cloud_pose, message

    def camera_loop():
        nonlocal frame, camera_failed
        try:
            detector = PersonDetector(WORK / "models" / "yolo11n.onnx")
            log("detector", input=[detector.width, detector.height], runtime=package_version("onnxruntime"))
            while not stop.is_set():
                begin = monotonic()
                code, payload = video.GetImageSample()
                frame_pose = pose
                if code == 0 and payload and frame_pose is not None:
                    width, height, detections = detector.detect(bytes(payload))
                    frame = frame_pose, width, height, detections, detector.peak, monotonic() - begin
                stop.wait(max(0.0, 0.094 - (monotonic() - begin)))
        except Exception as error:
            log("camera_error", detail=repr(error))
            camera_failed = True
            stop.set()

    ChannelFactoryInitialize(int(os.environ["GO2_SDK_DOMAIN_ID"]), "lo")
    state_channel = ChannelSubscriber("rt/sportmodestate", SportModeState_)
    state_channel.Init(on_state, 1)
    cloud_channel = ChannelSubscriber("rt/utlidar/cloud", PointCloud2_)
    cloud_channel.Init(on_cloud, 1)
    sport = SportClient()
    sport.Init()
    sport.SetTimeout(0.35)
    video = VideoClient()
    video.Init()
    video.SetTimeout(0.30)
    worker = Thread(target=camera_loop, daemon=True)
    worker.start()
    track = PersonTrack()
    last_log = initial_time
    last_frame = None
    last_cloud = None
    points = None
    previous_speed = 0.0
    steering_offset = 0.0
    occlusion_path = deque()
    occlusion_started = -math.inf
    occlusion_hits = -1
    previous_tick = monotonic()
    first_pose = pose
    try:
        standing = sport.StandUp()
        if standing:
            standing = sport.StandUp()
        log("stand", code=standing, speed_level=sport.SpeedLevel(1) if standing == 0 else None)
        if standing != 0:
            return 1
        search_origin = monotonic()
        while not stop.is_set():
            now = monotonic()
            current_pose = pose
            if now - initial_time >= args.seconds:
                break
            if current_pose is None or now - current_pose.t > 0.25:
                sport.Move(0.0, 0.0, 0.0)
                stop.wait(0.05)
                continue
            if first_pose is None:
                first_pose = current_pose
            current_cloud = cloud
            if current_cloud is not None and current_cloud is not last_cloud:
                cloud_pose, message = current_cloud
                points = lidar_points(message, cloud_pose)
                last_cloud = current_cloud
            current_frame = frame
            if current_frame is not None and current_frame is not last_frame:
                observed_pose, width, height, detections, _, _ = current_frame
                registered_points = None
                if current_cloud is not None and abs(current_cloud[0].t - observed_pose.t) < 0.20:
                    registered_points = points
                track.update(detections, width, height, observed_pose, registered_points)
                last_frame = current_frame
            speed, yaw, distance, bearing, phase = follow_command(track, current_pose, now, search_origin,
                                                                  moving=previous_speed > 0.06)
            direct = 0.0 if bearing is None else clamp(0.55 * bearing, -0.53, 0.53)
            obstacle_points = points if current_cloud is not None and now - current_cloud[0].t < 0.32 else None
            if bearing is not None and obstacle_points is not None and track.hits >= 3:
                age = now - track.last_seen
                if track.hits >= occlusion_hits + 2 or now - occlusion_started > 4.7:
                    occlusion_path.clear()
                if not occlusion_path and track.hits != occlusion_hits and 0.45 < age < 3.2:
                    waypoints = occlusion_waypoints(current_pose, obstacle_points, bearing, distance)
                    if waypoints is not None:
                        occlusion_path = waypoints
                        occlusion_started = now
                        occlusion_hits = track.hits
                        steering_offset = 0.0
                        log("occlusion", t=round(now - initial_time, 2),
                            waypoints=[np.round(point, 2).tolist() for point in waypoints])
                while occlusion_path and np.linalg.norm(occlusion_path[0] - current_pose.xy) < 0.16:
                    occlusion_path.popleft()
                if occlusion_path:
                    offset = occlusion_path[0] - current_pose.xy
                    direct = clamp(wrap(math.atan2(offset[1], offset[0]) - current_pose.yaw), -1.36, 1.36)
                    speed = clamp(2.0 * float(np.linalg.norm(offset)), 0.31, 0.90)
                    yaw = clamp(2.3 * bearing, -1.12, 1.12)
                    phase = "occlusion"
            if current_frame is None or now - current_frame[0].t > 0.65:
                speed, yaw, phase = 0.0, 0.0, "camera_wait"
            if now - search_origin < 0.7 or current_pose.height < 0.20:
                speed, yaw, phase = 0.0, 0.0, "standing"
            speed = min(speed, previous_speed + 1.8 * min(0.1, now - previous_tick))
            vx, vy, steering_offset, avoiding = steer(speed, direct, current_pose, obstacle_points,
                                                     steering_offset)
            code = sport.Move(float(vx), float(vy), float(yaw))
            previous_speed, previous_tick = speed, now
            if now - last_log >= 0.8:
                log("motion", t=round(now - initial_time, 2),
                    stamp=round(current_pose.stamp - first_pose.stamp, 2), phase=phase,
                    pos=np.round(current_pose.xy, 2).tolist(), yaw=round(current_pose.yaw, 2),
                    height=round(current_pose.height, 2), pitch=round(current_pose.pitch, 3),
                    range=None if distance is None else round(distance, 2),
                    bearing=None if bearing is None else round(bearing, 2),
                    cmd=[round(vx, 2), round(vy, 2), round(yaw, 2)], code=code, avoiding=avoiding,
                    peak=None if current_frame is None else round(current_frame[4], 3),
                    vision_ms=None if current_frame is None else round(current_frame[5] * 1000),
                    seen_age=None if track.last_seen is None else round(now - track.last_seen, 2),
                    score=round(track.score, 2), box=None if track.box is None else track.box.astype(int).tolist(),
                    hits=track.hits, target_speed=round(float(np.linalg.norm(track.velocity)), 2),
                    vision_range=None if track.vision_range is None else round(track.vision_range, 2),
                    range_source=track.source, lidar_hits=track.lidar_hits,
                    lidar_points=None if points is None else len(points))
                last_log = now
            stop.wait(max(0.0, 0.05 - (monotonic() - now)))
        return int(camera_failed)
    finally:
        stop.set()
        sport.Move(0.0, 0.0, 0.0)
        log("stop", code=sport.StopMove(), hits=track.hits, lidar_hits=track.lidar_hits,
            elapsed=round(monotonic() - initial_time, 2))
        worker.join(timeout=0.6)


def main():
    initial_time = monotonic()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=54.0)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be a positive finite duration")
    if "GO2_SDK_DOMAIN_ID" not in os.environ:
        parser.error("GO2_SDK_DOMAIN_ID must be provided by the simulator")
    log("runtime", python=sys.version.split()[0], numpy=np.__version__,
        pillow=Image.__version__, cyclonedds=package_version("cyclonedds"))
    stop = Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    sys.path.insert(0, str(WORK.parent / "sdk"))
    with TemporaryDirectory(prefix="go2-follow-runtime-") as runtime:
        for wheel in sorted((WORK / "wheels").glob("*.whl")):
            with ZipFile(wheel) as archive:
                archive.extractall(runtime)
        sys.path.insert(0, runtime)
        return run(args, stop, initial_time)


if __name__ == "__main__":
    sys.exit(main())
