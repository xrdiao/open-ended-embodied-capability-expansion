"""Close the public-observation loop in the authorized G1 simulator."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import signal
import threading
import time

import numpy as np
import rclpy
from PIL import Image
from scipy.spatial.transform import Rotation

from lowlevel import default_io, load_gait, read_state
from perception import Sensors, image_array, obstacles_and_objects


def number(value):
    return round(float(value), 4)


def vector(values):
    return [number(v) for v in values]


def heading_error(goal, base, yaw):
    delta = goal - base
    return (math.atan2(delta[1], delta[0]) - yaw + math.pi) % (2 * math.pi) - math.pi


def obstacle_in_path(blocks, base, yaw, distance, half_width=.39):
    delta = blocks - base
    normal = np.array([math.cos(yaw), math.sin(yaw)])
    along = delta @ normal
    across = delta @ np.array([-normal[1], normal[0]])
    hit = (along > .12) & (along < distance) & (np.abs(across) < half_width)
    return bool(np.any(hit))


class Follow:
    def __init__(self, node, name, max_sim, stop_hold):
        self.sensors = Sensors(node)
        self.name = name
        self.max_sim = max_sim
        self.stop_hold = stop_hold
        self.rgb_stamp = self.lidar_stamp = -1.
        self.yellow_stamp = -100.
        self.tracked = None
        self.route = None
        self.target_stamp = -100.
        self.blocks = np.empty((0, 2))
        self.objects = []
        self.floor = None
        self.window = deque()
        self.first = None
        self.max_excursion = 0.
        self.detect_count = 0
        self.last_saved = -100.
        self.base = None
        self.walked = 0.
        self.last_base = None
        self.last_log = -1.
        self.goal_range = None
        self.state = "starting"
        self.finished = False
        self.snapshot = {}

    def save(self, msg, label):
        Image.fromarray(image_array(msg)).save(f"evidence/{self.name}_{label}.png")

    def sense(self, t):
        transform = self.sensors.pose("base_link", t)
        if transform is None:
            return
        yaw = transform.rotation.as_euler("xyz")[2]
        base = transform.position[:2]
        self.base = base
        if self.last_base is not None:
            distance = float(np.linalg.norm(base - self.last_base))
            if distance < .20:
                self.walked += distance
        self.last_base = base.copy()
        lidar_frame = self.sensors.lidar()
        if lidar_frame is not None and lidar_frame[0] > self.lidar_stamp:
            self.lidar_stamp, *items = lidar_frame
            self.blocks, self.objects, self.floor = obstacles_and_objects(*items)
        frame = self.sensors.rgbd()
        if frame is not None and frame[0] > self.rgb_stamp:
            self.rgb_stamp = frame[0]
            detections = self.sensors.triangulate(frame)
            # Floor markings and robot geometry are outside the expected height band.
            if self.floor is not None:
                detections = [
                    d for d in detections
                    if .17 <= d[0][2] - self.floor <= 1.6
                    and np.linalg.norm(d[0][:2] - base) > .54
                ]
            if self.tracked is not None and t - self.yellow_stamp < 6.:
                detections = [
                    d for d in detections
                    if np.linalg.norm(d[0][:2] - self.tracked) < 1.45
                ]
            if detections:
                if self.tracked is None:
                    point, area, pixel = max(detections, key=lambda d: d[1])
                else:
                    point, area, pixel = min(
                        detections, key=lambda d: np.linalg.norm(d[0][:2] - self.tracked)
                    )
                self.accept(point, area, pixel, frame[2], base, self.rgb_stamp)
        return base, yaw

    def accept(self, point, area, pixel, rgb, base, t):
        direction = point[:2] - base
        measured = point[:2] + .10 * direction / np.linalg.norm(direction)
        self.tracked = measured if self.tracked is None else .57 * measured + .43 * self.tracked
        self.route = self.tracked.copy()
        self.yellow_stamp = self.target_stamp = t
        self.detect_count += 1
        if self.first is None:
            self.first = self.tracked.copy()
            self.save(rgb, "first_yellow")
        self.max_excursion = max(
            self.max_excursion, float(np.linalg.norm(self.tracked - self.first))
        )
        self.snapshot = {"yellow_area": area, "pixel": vector(pixel),
                         "marker_height": number(point[2] - (self.floor or 0.))}
        self.window.append((t, self.tracked.copy()))
        while self.window[0][0] < t - self.stop_hold - 1.:
            self.window.popleft()
        if t - self.last_saved > 5.:
            self.save(rgb, "latest_yellow")
            self.last_saved = t


    def choose_goal(self, base, yaw, t):
        if self.tracked is not None and t - self.yellow_stamp < .48:
            return self.tracked, "follow_yellow"
        if t - self.lidar_stamp > .6:
            return None, "wait_lidar"
        if self.route is not None:
            if self.objects:
                candidate = min(self.objects, key=lambda o: np.linalg.norm(o[0] - self.route))
                if np.linalg.norm(candidate[0] - self.route) < .80:
                    self.route = candidate[0]
                    self.target_stamp = t
                    mode = "follow_lidar" if self.tracked is not None else "inspect_lidar"
                    return self.route, mode
            if t - self.target_stamp <= 2.2:
                return self.route, "reacquire"
        if self.objects:
            candidate = min(
                self.objects,
                key=lambda o: np.linalg.norm(o[0] - base)
                + .75 * abs(heading_error(o[0], base, yaw)),
            )
            self.route = candidate[0]
            self.target_stamp = t
            return self.route, "inspect_lidar"
        return None, "search_turn"

    def command(self, t):
        sensed = self.sense(t)
        if sensed is None or t < 1.0:
            return np.zeros(3)
        base, yaw = sensed
        goal, self.state = self.choose_goal(base, yaw, t)
        if goal is None:
            yaw_rate = .27 if self.state == "search_turn" else 0.
            return np.array([0., 0., yaw_rate])
        error = heading_error(goal, base, yaw)
        self.goal_range = float(np.linalg.norm(goal - base))
        self.finished = self.at_endpoint(t)
        if self.finished:
            self.state = "endpoint_observed"
            return np.zeros(3)
        if t - self.lidar_stamp > .55 or self.floor is None:
            self.state = "wait_lidar"
            return np.zeros(3)
        desired = 1.30 if self.state == "follow_yellow" else 1.46
        vx = float(np.clip(.83 * (self.goal_range - desired), -.12, .48))
        vx *= max(0., 1. - abs(error) / .72)
        lookahead = min(max(.65, vx * 1.4), max(.66, self.goal_range - .22))
        if vx > 0 and obstacle_in_path(self.blocks, base, yaw + error, lookahead):
            vx = 0.
            self.state = "avoid_obstacle"
            for angle in (.47, -.47, .83, -.83):
                if not obstacle_in_path(self.blocks, base, yaw + error + angle, .83):
                    error += angle
                    break
        return np.array([vx, 0., np.clip(1.65 * error, -.52, .52)])

    def at_endpoint(self, t):
        if (self.max_excursion < 1.0 or self.detect_count < 15 or
                t - self.yellow_stamp > .35 or self.goal_range is None or
                not .8 < self.goal_range < 1.68 or len(self.window) < 18 or
                self.window[-1][0] - self.window[0][0] < self.stop_hold):
            return False
        locations = np.array([location for _, location in self.window])
        stationary_extent = np.linalg.norm(np.ptp(locations, axis=0))
        return bool(stationary_extent < .52)

    def log(self, t, tilt, velocity, final=False):
        if final or t - self.last_log >= .48:
            self.last_log = t
            print(json.dumps({
                "t": number(t), "mode": self.state, "tilt_deg": number(tilt),
                "base_xy": vector(self.base) if self.base is not None else None,
                "odom_path_m": number(self.walked), "cmd": vector(velocity),
                "distance_m": number(self.goal_range) if self.goal_range is not None else None,
                "yellow_frames": self.detect_count, "yellow_age_s": number(t - self.yellow_stamp),
                "lidar_objects": len(self.objects), "target_excursion_m": number(self.max_excursion),
                "tracked_xy": vector(self.tracked) if self.tracked is not None else None,
                "final": final, **self.snapshot
            }), flush=True)


def execute(args):
    gait = load_gait(Path("robot/g1_29dof.xml"), Path("skills/g1-position-velocity-locomotion"))
    io = default_io()
    rclpy.init()
    node = rclpy.create_node("g1_public_follow")
    follower = Follow(node, args.name, args.seconds, args.stop_hold)
    exit_requested = threading.Event()

    def stop_request(signum, frame):
        exit_requested.set()

    signal.signal(signal.SIGTERM, stop_request)
    signal.signal(signal.SIGINT, stop_request)
    initial = io.wait_state()
    first_wall = time.monotonic()
    preflight_end = first_wall + 7.
    while time.monotonic() < preflight_end:
        rclpy.spin_once(node, timeout_sec=.05)
        follower.sense(0.)
        if follower.floor is not None and follower.rgb_stamp >= 0:
            break
    if follower.floor is None or follower.rgb_stamp < 0:
        raise RuntimeError("Public RGB-D, TF and floor LiDAR were not ready")
    print("READY", initial.tick, "floor", number(follower.floor),
          "lidar_candidates", [vector(o[0]) for o in follower.objects], flush=True)
    keep_spinning = threading.Event()

    def spin():
        while not keep_spinning.is_set():
            rclpy.spin_once(node, timeout_sec=.04)

    worker = threading.Thread(target=spin, daemon=True)
    worker.start()
    last_update = -20
    last_tick = -1
    last_advance = time.monotonic()
    target = gait.stand
    vel = np.zeros(3)
    tilt = 0.
    t = 0.
    reason = "signal"
    task_end_time = None
    try:
        while not exit_requested.is_set():
            wall, state = io.state
            now = time.monotonic()
            if now - wall > .55 or now - last_advance > 6.:
                reason = "lowstate_stale"
                break
            tick = state.tick
            t = tick * .001
            if tick != last_tick:
                last_advance = now
            if tick < last_tick:
                reason = "lowstate_clock_reset"
                break
            if t >= args.seconds or now - first_wall > args.wall_seconds:
                reason = "time_limit"
                break
            if tick - last_update >= 20:
                q, dq, rot, omega = read_state(state)
                up = rot.inv().apply([0., 0., 1.])
                tilt = math.degrees(math.acos(np.clip(up[2], -1., 1.)))
                if tilt > 39.:
                    reason = "excessive_body_tilt"
                    break
                desired = follower.command(t)
                if follower.finished and task_end_time is None:
                    task_end_time = t
                    follower.save(follower.sensors.latest["rgb"], "endpoint")
                if task_end_time is not None:
                    desired = np.zeros(3)
                    if t - task_end_time >= 1.5:
                        reason = "endpoint_observed"
                        break
                rate = np.array([.72, .6, 1.35])
                vel += np.clip(desired - vel, -.020 * rate, .020 * rate)
                target = gait.command(q, dq, up, omega, vel, t, min(1., .3 + t * 1.4))
                last_update = tick // 20 * 20
                follower.log(t, tilt, vel)
            if tick != last_tick or tick == 0:
                io.send(target, gait.gain_p, gait.gain_d)
                last_tick = tick
            time.sleep(.0014)
    finally:
        follower.state = reason
        follower.log(t, tilt, vel, final=True)
        keep_spinning.set()
        worker.join(timeout=1.)
        node.destroy_node()
        rclpy.shutdown()
        io.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--seconds", type=float, default=75.)
    parser.add_argument("--stop-hold", type=float, default=13.)
    parser.add_argument("--wall-seconds", type=float, default=300.)
    execute(parser.parse_args())

