"""Feedback-checked vertical pick/place using public Panda observations."""
import argparse
import json
import time

import numpy as np
import rclpy
from PIL import Image as PILImage
from scipy.ndimage import label

from panda_public import PandaGeometry, PandaNode, cloud, save_snapshot

def mask_color(rgb, hue):
    hsv = np.asarray(PILImage.fromarray(rgb).convert("HSV")).astype(np.int16)
    low, high = hue
    h, s, v = np.moveaxis(hsv, -1, 0)
    h_ok = (h >= low) & (h <= high) if high >= low else (h >= low) | (h <= high)
    return h_ok & (s >= 85) & (v >= 55)

def find_points(frames, hue, center, radius, z_range):
    detections = {}
    center = np.asarray(center)
    for name, frame in frames.items():
        world = cloud(frame)
        distance = np.sum((world[..., :2] - center) ** 2, axis=-1)
        z = world[..., 2]
        valid = mask_color(frame["rgb"], hue) & (distance < radius**2) & (z >= z_range[0]) & (z <= z_range[1])
        components, count = label(valid)
        if not count:
            continue
        counts = np.bincount(components.ravel())
        ids = np.argsort(counts[1:])[-3:][::-1] + 1
        for i in ids:
            if counts[i] < 12:
                break
            points = world[components == i]
            if name not in detections:
                detections[name] = points
            else:
                detections[name] = np.vstack((detections[name], points))
    return detections

def bands(points):
    return np.quantile(points, [0.02, 0.5, 0.98], axis=0)

def describe(detections):
    return {name: dict(pixels=len(points), bounds=np.round(bands(points), 4).tolist())
            for name, points in detections.items()}

def event(stage, **data):
    print(json.dumps(dict(stage=stage, **data)), flush=True)

def plan(g, start, pick, dest, angle, surface, clearance):
    up_pick = np.r_[pick[:2], clearance]
    up_dest = np.r_[dest[:2], clearance]
    q_above = g.pose(up_pick, angle, start)
    approach = g.direct(start, q_above, surface + 0.002)
    descend = g.linear(q_above, pick, angle, surface + 0.002)
    lift = g.linear(descend[-1], up_pick, angle, surface + 0.002)
    carry = g.linear(lift[-1], up_dest, angle, surface + 0.01)
    lower = g.linear(carry[-1], dest, angle, surface + 0.004)
    retreat = g.linear(lower[-1], up_dest, angle, surface + 0.004)
    park = g.direct(retreat[-1], start, surface + 0.002)
    return approach, descend, lift, carry, lower, retreat, park

def execute(node, g, args):
    node.wait(lambda: node.q is not None and node.hand is not None and node.gripper is not None)
    start = node.q.copy()
    fk, _ = g.fk(start)
    if np.linalg.norm(fk - node.hand[0]) > 0.009:
        raise RuntimeError("Published hand TF disagrees with public robot FK")
    before = node.snapshot(args.prefix + "_before", time.time_ns() - 2_000_000_000)
    hue = args.hue
    src = find_points(before, hue, args.source, args.radius, [args.surface + 0.005, args.surface + 0.22])
    event("source_detection", detections=describe(src))
    if not src:
        raise RuntimeError("Object missing in RGB-D at source")
    measured = src.get("overhead", next(iter(src.values())))
    top = float(np.quantile(measured[:, 2], 0.93))
    top_view = measured[measured[:, 2] >= top - 0.010]
    bounds = bands(top_view)
    xy = (bounds[0, :2] + bounds[2, :2]) / 2
    if args.source_offset is not None:
        xy += args.source_offset
    height = top - args.surface
    grasp_height = args.grasp_height if args.grasp_height is not None else max(0.022, height * 0.56)
    pick = np.r_[xy, args.surface + grasp_height]
    dest = np.r_[args.destination, args.destination_surface + grasp_height + args.drop_gap]
    poses = None
    for offset in (0, np.pi, np.deg2rad(12), np.deg2rad(-12), np.pi / 2, -np.pi / 2):
        angle = np.deg2rad(args.angle) + offset
        try:
            poses = plan(g, start, pick, dest, angle, args.surface, args.clearance)
            break
        except ValueError as error:
            event("candidate_rejected", angle_deg=float(np.rad2deg(angle)), error=str(error))
    if poses is None:
        raise RuntimeError("No reachable collision-checked path")
    approach, descend, lift, carry, lower, retreat, park = poses
    event("plan", source=pick.tolist(), destination=dest.tolist(), top=top,
          angle_deg=float(np.rad2deg(angle)), waypoints=[len(path) for path in poses])
    if args.plan_only:
        return
    node.service("position")
    node.stream(start, 0.7, width=0.08)
    node.move(approach)
    node.move(descend)
    event("at_grasp", measured_pad=g.pad(node.q).tolist(), gripper=node.gripper)
    node.stream(descend[-1], 0.95, width=0.0)
    width = node.gripper[0]
    event("closed", gripper=node.gripper)
    if width < 0.006:
        node.stream(descend[-1], 0.6, width=0.08)
        node.move(lift)
        node.move(g.direct(node.q.copy(), start, args.surface + 0.002))
        raise RuntimeError("Gripper closed without retaining anything")
    guard = max(0.004, width * 0.65)
    node.move(lift, carrying=guard)
    lift_now = time.time_ns()
    node.stream(lift[-1], 1.0, carrying=guard)
    held = node.snapshot(after_ns=lift_now, joint_target=lift[-1], carrying=guard)
    observed_lift = find_points(held, hue, xy, args.radius, [args.clearance - 0.075, args.clearance + 0.10])
    event("lift", gripper=node.gripper, detections=describe(observed_lift))
    if not observed_lift:
        node.move(g.linear(node.q.copy(), pick, angle, args.surface + 0.002))
        node.stream(descend[-1], 0.65, width=0.08)
        node.move(lift)
        node.move(g.direct(node.q.copy(), start, args.surface + 0.002))
        node.service("hold")
        save_snapshot(args.prefix + "_lift", held)
        raise RuntimeError("RGB-D lift verification failed")
    node.move(carry, carrying=guard)
    node.move(lower, carrying=guard)
    event("at_release", measured_pad=g.pad(node.q).tolist(), gripper=node.gripper)
    node.stream(lower[-1], 0.85, width=0.08)
    node.move(retreat)
    node.move(park)
    node.stream(park[-1], 1.0)
    node.service("hold")
    save_snapshot(args.prefix + "_lift", held)
    after = node.snapshot(args.prefix + "_after", time.time_ns())
    found = find_points(after, hue, args.destination, 0.055,
                        [args.destination_surface + 0.005, args.destination_surface + height + 0.035])
    event("placement", gripper=node.gripper, detections=describe(found))
    if not found:
        raise RuntimeError("Placement unconfirmed by RGB-D")
    final = node.snapshot(args.prefix + "_stable", max(f["stamp_ns"] for f in after.values()))
    stable = find_points(final, hue, args.destination, 0.055,
                         [args.destination_surface + 0.005, args.destination_surface + height + 0.035])
    shared = set(stable) & set(found)
    drift = {name: float(np.linalg.norm(bands(stable[name])[1] - bands(found[name])[1])) for name in shared}
    event("stable", detections=describe(stable), median_drift_m=drift)
    if not any(delta < 0.012 for delta in drift.values()):
        raise RuntimeError("Placement stability unconfirmed")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("prefix")
    parser.add_argument("--source", type=float, nargs=2, required=True)
    parser.add_argument("--destination", type=float, nargs=2, required=True)
    parser.add_argument("--hue", type=int, nargs=2, required=True)
    parser.add_argument("--surface", type=float, default=0.0)
    parser.add_argument("--destination-surface", type=float, required=True)
    parser.add_argument("--angle", type=float, default=90.0)
    parser.add_argument("--source-offset", type=float, nargs=2)
    parser.add_argument("--grasp-height", type=float)
    parser.add_argument("--drop-gap", type=float, default=0.012)
    parser.add_argument("--clearance", type=float, default=0.22)
    parser.add_argument("--radius", type=float, default=0.058)
    parser.add_argument("--plan-only", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = PandaNode()
    try:
        execute(node, PandaGeometry(), args)
    finally:
        if not args.plan_only:
            node.service("hold")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
