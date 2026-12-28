"""Follow a colored visual marker using the Go2 EDU loopback interface."""
import argparse
import io
import json
import math
import signal
import time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
from sdk2_inspect import Robot, angle


def locate_marker(jpeg, previous):
    with Image.open(io.BytesIO(jpeg)) as image:
        hsv = np.asarray(image.convert("HSV"))
    hue, saturation, value = np.moveaxis(hsv, -1, 0)
    mask = (hue >= 22) & (hue <= 51) & (saturation >= 100) & (value >= 85)
    labels, _ = ndimage.label(mask)
    counts = np.bincount(labels.ravel())
    best = None
    for label, (rows, cols) in enumerate(ndimage.find_objects(labels), 1):
        width = cols.stop - cols.start
        height = rows.stop - rows.start
        area = int(counts[label])
        if area < 25 or min(width, height) < 3 or area < .28 * width * height:
            continue
        y, x = np.nonzero(labels[rows, cols] == label)
        center = (cols.start + x.mean(), rows.start + y.mean())
        score = math.log(area)
        if previous is not None:
            score -= math.dist(center, previous) / 90
        if best is None or score > best[0]:
            best = (score, center, area, height, label)
    if best is None:
        return None
    _, center, area, height, label = best
    return center, area, height, ndimage.binary_dilation(labels == label, iterations=5)


def cloud_points(msg):
    endian = ">" if msg.is_bigendian else "<"
    fields = {field.name: field.offset for field in msg.fields}
    layout = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [endian + "f4"] * 3,
        "offsets": [fields[key] for key in ("x", "y", "z")],
        "itemsize": msg.point_step,
    })
    points = np.ndarray((msg.height, msg.width), dtype=layout, buffer=bytes(msg.data),
                        strides=(msg.row_step, msg.point_step))
    xyz = np.column_stack([points[key].ravel() for key in ("x", "y", "z")])
    return xyz[np.isfinite(xyz).all(axis=1)] + [.04, 0., .18]


def marker_distance(points, mask):
    # Camera and LiDAR offsets and 5 degree camera tilt are from robot/go2.xml.
    height, width = mask.shape
    focal = height / (2 * math.tan(math.radians(29)))
    x, y, z = (points - [.30, 0., .14]).T
    tilt = math.radians(5)
    depth = x * math.cos(tilt) + z * math.sin(tilt)
    in_front = depth > .12
    depth = depth[in_front]
    x, y, z = x[in_front], y[in_front], z[in_front]
    col = np.rint(width / 2 - focal * y / depth).astype(int)
    row = np.rint(height / 2 - focal * (z * math.cos(tilt) - x * math.sin(tilt)) / depth).astype(int)
    in_frame = (col >= 0) & (col < width) & (row >= 0) & (row < height)
    selected = mask[row[in_frame], col[in_frame]]
    distances = np.sort(np.hypot(x[in_frame][selected] + .30, y[in_frame][selected]))
    if distances.size < 2:
        return None
    # Use a coherent group of returns rather than an isolated foreground ray.
    first = np.flatnonzero(np.diff(distances) < .17)
    if not first.size:
        return None
    near = distances[first[0]]
    return float(np.median(distances[abs(distances - near) <= .20]))


def clearance(points, heading):
    x, y = points[:, :2].T
    c, s = math.cos(heading), math.sin(heading)
    forward = x * c + y * s
    sideways = y * c - x * s
    corridor = forward[(forward > .22) & (abs(sideways) < .28)]
    return float(min(corridor.min(initial=2.0), 2.0))


def emit(stream, **event):
    stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")
    stream.flush()


def follow(args, trace):
    robot = Robot(args.domain)
    robot.video.SetTimeout(.25)
    previous = None
    last_seen = -100.
    last_bearing = .4
    range_anchor = None
    initial_target = None
    target_position = None
    target_travel = 0.
    settled_at = None
    settled_position = None
    last_ranged = -10.
    last_log = -10.
    last_image = -10.
    first_image = True
    blocked_direction = 0.
    ended = "time_limit"
    elapsed = 0.
    try:
        if robot.sport.StandUp() != 0:
            raise RuntimeError("StandUp failed")
        time.sleep(2.0)
        robot.sport.SpeedLevel(0)
        start = time.monotonic()
        while time.monotonic() - start < args.seconds:
            cycle = time.monotonic()
            elapsed = cycle - start
            state = robot.state()
            roll, pitch, yaw = state["rpy"]
            if max(abs(roll), abs(pitch)) > .58 or state["height"] < .15:
                raise RuntimeError(f"unstable pose: {state}")
            cloud = robot.cloud
            points = np.empty((0, 3))
            fresh = cloud is not None and cloud[0] is not None and cycle - cloud[0][0] < .45
            if fresh:
                points = cloud_points(cloud[1])
                up = [-math.sin(pitch), math.cos(pitch) * math.sin(roll),
                      math.cos(pitch) * math.cos(roll)]
                above_floor = points @ up + state["height"] > .07
                points = points[above_floor & (np.linalg.norm(points, axis=1) > .28)]

            code, data = robot.video.GetImageSample()
            jpeg = bytes(data) if code == 0 and data else None
            marker = (locate_marker(jpeg, previous if elapsed - last_seen < .6 else None)
                      if jpeg else None)
            vx = vy = turn = 0.
            range_m = None
            measured = None
            bearing = None
            area = 0
            ahead = clearance(points, 0.)
            stage = "hold_for_sensor"
            if marker is not None:
                previous, area, pixel_height, mask = marker
                height, width = mask.shape
                focal = height / (2 * math.tan(math.radians(29)))
                bearing = math.atan2(width / 2 - previous[0], focal)
                last_seen = elapsed
                last_bearing = bearing
                stage = "track"
                measured = marker_distance(points, mask)
                if measured is not None:
                    range_anchor = (measured, pixel_height, elapsed)
                    range_m = measured
                elif range_anchor and elapsed - range_anchor[2] <= 2.0:
                    range_m = range_anchor[0] * range_anchor[1] / pixel_height

                turn = float(np.clip(2.1 * bearing, -.68, .68)) if abs(bearing) > .036 else 0.
                if fresh and range_m is not None:
                    if range_m > 1.03:
                        vx = min(args.speed, max(.18, 1.05 * (range_m - .93)))
                        vx *= max(0., 1. - abs(bearing) / .48)
                    vx = min(vx, max(0., 1.3 * (ahead - .47)))
                    if ahead < .63 and range_m > 1.40 and abs(bearing) < .42:
                        options = (-.85, -.55, .55, .85)
                        heading = max(options, key=lambda h: clearance(points, h)
                                      - .25 * abs(h - bearing)
                                      + .25 * (h * blocked_direction > 0.))
                        if clearance(points, heading) > .72:
                            blocked_direction = heading
                            vx, vy = .23 * math.cos(heading), .23 * math.sin(heading)
                            stage = "avoid"
                    else:
                        blocked_direction = 0.
                elif fresh and abs(bearing) < .22 and ahead > 1.25:
                    vx = .11
                    stage = "approach_for_range"

                if measured is not None:
                    px, py = state["pos"][:2]
                    fix = np.array([px + measured * math.cos(yaw + bearing),
                                    py + measured * math.sin(yaw + bearing)])
                    target_position = fix if target_position is None else .66 * target_position + .34 * fix
                    if initial_target is None:
                        initial_target = target_position.copy()
                    target_travel = max(target_travel, float(np.linalg.norm(target_position - initial_target)))
                    velocity = math.hypot(*state["vel"][:2])
                    near = .62 <= measured <= 1.24 and abs(bearing) < .17 and velocity < .12 and not vy
                    if elapsed - last_ranged > .65 or not near or target_travel < .65:
                        settled_at = settled_position = None
                    elif settled_at is None or np.linalg.norm(target_position - settled_position) > .22:
                        settled_at, settled_position = elapsed, target_position.copy()
                    elif elapsed - settled_at >= args.hold:
                        ended = "marker_settled"
                        (args.output / "final.jpg").write_bytes(jpeg)
                        break
                    last_ranged = elapsed
                elif elapsed - last_ranged > .65:
                    settled_at = settled_position = None

                if first_image:
                    (args.output / "first_marker.jpg").write_bytes(jpeg)
                    first_image = False
            else:
                settled_at = settled_position = None
                if jpeg and fresh and elapsed - last_seen > .40:
                    sign = 1. if last_bearing >= 0. else -1.
                    turn = .46 * sign
                    stage = "search"

            if not fresh:
                vx = vy = turn = 0.
                stage = "hold_for_cloud"
            turn = float(turn)
            robot.sport.Move(vx, vy, turn)
            if jpeg and elapsed - last_image >= 3.:
                (args.output / "latest.jpg").write_bytes(jpeg)
                last_image = elapsed
            if elapsed - last_log >= .5:
                emit(trace, t=round(elapsed, 2), stage=stage, pos=state["pos"],
                     yaw=yaw, body_height=state["height"], pixels=area, bearing=bearing,
                     lidar_range=measured, range=range_m, ahead=ahead,
                     target=target_position.tolist() if target_position is not None else None,
                     travel=round(target_travel, 3), command=[vx, vy, turn],
                     settled=round(elapsed - settled_at, 2) if settled_at is not None else 0.)
                last_log = elapsed
            time.sleep(max(0., .095 - (time.monotonic() - cycle)))
    finally:
        stop_code = robot.sport.StopMove()
    emit(trace, outcome=ended, t=round(elapsed, 2), travel=round(target_travel, 3),
         target=target_position.tolist() if target_position is not None else None,
         stop_code=stop_code)
    if stop_code != 0:
        raise RuntimeError(f"StopMove returned {stop_code}")
    print(f"{ended} after {elapsed:.1f}s, observed target displacement {target_travel:.2f}m", flush=True)
    return ended == "marker_settled"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("domain", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=180.)
    parser.add_argument("--hold", type=float, default=18.)
    parser.add_argument("--speed", type=float, default=.55)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    def stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    with (args.output / "track.jsonl").open("x") as trace:
        return 0 if follow(args, trace) else 2


if __name__ == "__main__":
    raise SystemExit(main())
