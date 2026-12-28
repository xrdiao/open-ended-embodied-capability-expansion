"""Verify a public RGB-D capture and rectify a caller-selected planar dial."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image


def decode_capture(receipt, workspace):
    info = json.loads(receipt.read_text())
    root = workspace.resolve()
    directory = (root / info["public_directory"]).resolve()
    if not directory.is_relative_to(root):
        raise ValueError("Capture directory escapes the supplied workspace")
    content = {}
    for kind in ("rgb", "depth", "camera_info"):
        path = (directory / info["files"][kind]).resolve()
        if not path.is_relative_to(directory):
            raise ValueError(f"Invalid capture filename: {kind}")
        content[kind] = path.read_bytes()
        if hashlib.sha256(content[kind]).hexdigest() != info["sha256"][kind]:
            raise ValueError(f"Capture SHA-256 mismatch: {kind}")
    camera = json.loads(content["camera_info"])
    encoding = ("rgb8", "32FC1", "meters_optical_z", "little")
    keys = ("encoding", "depth_encoding", "depth_units", "depth_byte_order")
    if tuple(camera.get(key) for key in keys) != encoding or any(camera.get("d", [])):
        raise ValueError("Expected rectified RGB8 and little-endian optical-Z float32 metres")
    width, height = info["width"], info["height"]
    if (width, height) != (camera["width"], camera["height"]) or info["stamp_s"] != camera["stamp_s"]:
        raise ValueError("Capture metadata and calibrated frame disagree")
    rgb = np.frombuffer(content["rgb"], dtype=np.uint8).reshape(height, width, 3)
    depth = np.frombuffer(content["depth"], dtype="<f4").reshape(height, width)
    K = np.array(camera["k"]).reshape(3, 3)
    if not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError("Invalid pinhole calibration")
    return info, rgb, depth, K


def rectify(rgb, depth, K, disk):
    cx, cy, rx, ry = disk
    if not np.isfinite(disk).all() or not (0 <= cx < depth.shape[1] and 0 <= cy < depth.shape[0]) or min(rx, ry) < 6:
        raise ValueError("Provide a visible dial center and approximate positive pixel radii")
    y, x = np.indices(depth.shape)
    interior = ((x-cx)/rx)**2 + ((y-cy)/ry)**2 < .60
    use = interior & np.isfinite(depth) & (depth > .1)
    z = depth[use]
    if len(z) < 100:
        raise ValueError("Insufficient valid depth in the dial interior")
    rays = np.linalg.solve(K, np.vstack((x[use], y[use], np.ones_like(z))))
    points = (rays*z).T
    for _ in range(3):
        center = np.median(points, axis=0)
        _, singular, vectors = np.linalg.svd(points-center, full_matrices=False)
        normal = vectors[-1]
        residual = np.abs((points-center) @ normal)
        points = points[residual < max(.002, 3*np.median(residual))]
        if len(points) < 70 or singular[1] <= 1e-8:
            raise ValueError("Insufficient support for a planar dial fit")
    residual = np.abs((points-center) @ normal)
    rms = float(np.sqrt(np.mean(residual**2)))
    if rms > .005 or len(points) < .65*len(z):
        raise ValueError("The selected interior has insufficient planar depth")
    ray = np.linalg.solve(K, [cx, cy, 1])
    projection = normal @ ray
    if abs(projection) < .20:
        raise ValueError("The dial plane is viewed at a grazing angle")
    origin = ray*((normal @ center)/projection)
    horizontal = np.array([1., 0., 0.])-normal*normal[0]
    horizontal /= np.linalg.norm(horizontal)
    vertical = np.cross(normal, horizontal)
    if vertical[1] < 0:
        vertical = -vertical
    scale = origin[2]/K[0, 0]/4
    u, v = horizontal*scale, vertical*scale
    size = 320
    H = K @ np.column_stack((u, v, origin-(size//2)*(u+v)))
    H /= H[2, 2]
    image = Image.fromarray(rgb).transform((size, size), Image.Transform.PERSPECTIVE,
                                           H.ravel()[:8], Image.Resampling.BICUBIC)
    return image, dict(center=origin.tolist(), normal=normal.tolist(), fit_rms_m=rms,
                       points=len(points), m_per_pixel=float(scale), homography=H.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("receipt", type=Path, help="Public service response JSON object")
    parser.add_argument("--workspace", type=Path, default=Path.cwd())
    parser.add_argument("--dial", type=float, nargs=4, metavar=("X", "Y", "RX", "RY"), required=True)
    parser.add_argument("--output", type=Path, required=True, help="Path for a new PNG")
    args = parser.parse_args()
    metadata = args.output.with_suffix(".json")
    if args.output.suffix.lower() != ".png" or args.output.exists() or metadata.exists():
        parser.error("Use a new PNG path with no existing JSON sidecar")
    try:
        receipt, rgb, depth, K = decode_capture(args.receipt, args.workspace)
        image, geometry = rectify(rgb, depth, K, args.dial)
    except (KeyError, OSError, ValueError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
    image.save(args.output)
    record = dict(capture_id=receipt["capture_id"], source_sha256=receipt["sha256"],
                  source_stamp_s=receipt["stamp_s"], source_dial_pixels=args.dial, **geometry)
    metadata.write_text(json.dumps(record, indent=2)+"\n")


if __name__ == "__main__":
    main()
