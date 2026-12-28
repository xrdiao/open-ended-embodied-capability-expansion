"""Confirm a tabletop relocation from registered public RGB-D snapshots."""
import argparse
import json

import numpy as np

from panda_public import cloud


def verify(before, after, stable, source, destination, source_radius, destination_radius,
           *, source_min=.005, destination_min=.017, max_z=.11,
           min_change=.007, min_pixels=30, max_drift=.009):
    """Measure signed world-height changes within two observed XY regions."""
    for frame in (after, stable):
        if (frame["depth"].shape != before["depth"].shape
                or any(not np.allclose(frame[key], before[key], atol=1e-5, rtol=0)
                       for key in ("k", "origin", "orient"))):
            raise ValueError("Depth snapshots require the same fixed optical geometry")
    if not int(before["stamp_ns"]) < int(after["stamp_ns"]) < int(stable["stamp_ns"]):
        raise ValueError("Snapshots must be strictly ordered by sensor timestamp")

    baseline = cloud(before)
    source_region = observed_region(baseline, source, source_radius, source_min, max_z)
    measurements = []
    centers = []
    for frame in (after, stable):
        current = cloud(frame)
        delta = current[..., 2] - baseline[..., 2]
        cleared = source_region & (delta < -min_change)
        destination_region = observed_region(current, destination, destination_radius,
                                             destination_min, max_z)
        points = current[destination_region & (delta > min_change)]
        center = np.median(points, axis=0) if len(points) else None
        centers.append(center)
        measurements.append(dict(
            cleared_pixels=int(cleared.sum()), added_pixels=len(points),
            destination_xyz_m=center.tolist() if center is not None else None,
            destination_top_m=float(np.quantile(points[:, 2], .95)) if len(points) else None,
        ))
    drift = None if any(center is None for center in centers) else float(
        np.linalg.norm(centers[1] - centers[0]))
    confirmed = (drift is not None and drift < max_drift
                 and all(min(m["cleared_pixels"], m["added_pixels"]) >= min_pixels
                         for m in measurements))
    return dict(confirmed=confirmed, median_drift_m=drift,
                first=measurements[0], second=measurements[1])


def observed_region(points, center, radius, minimum, maximum):
    return ((np.linalg.norm(points[..., :2] - center, axis=-1) < radius)
            & (points[..., 2] > minimum) & (points[..., 2] < maximum))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before")
    parser.add_argument("after")
    parser.add_argument("stable")
    parser.add_argument("--source", type=float, nargs=2, required=True)
    parser.add_argument("--destination", type=float, nargs=2, required=True)
    parser.add_argument("--source-radius", type=float, required=True)
    parser.add_argument("--destination-radius", type=float, required=True)
    parser.add_argument("--source-min", type=float, default=.005)
    parser.add_argument("--destination-min", type=float, default=.017)
    parser.add_argument("--max-z", type=float, default=.11)
    parser.add_argument("--min-change", type=float, default=.007)
    parser.add_argument("--min-pixels", type=int, default=30)
    parser.add_argument("--max-drift", type=float, default=.009)
    args = vars(parser.parse_args())
    with (np.load(args.pop("before")) as before,
          np.load(args.pop("after")) as after,
          np.load(args.pop("stable")) as stable):
        result = verify(before, after, stable, **args)
    print(json.dumps(result))
    return 0 if result["confirmed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
