"""Candidate support corridor and target bearing from current on-board observations."""

from dataclasses import dataclass
from math import atan2, isfinite

import numpy as np
from scipy.ndimage import binary_closing, label


@dataclass(frozen=True)
class Corridor:
    near_xy: tuple[float, float]
    far_xy: tuple[float, float]
    near_width_m: float
    far_width_m: float
    heading_rad: float


def fit_support_corridor(points, support_mask, *, sections, lateral_limit_m,
                         min_width_m, bin_m=.04, min_points=75,
                         min_points_per_bin=2, max_center_shift_m=.47):
    """Fit two cross sections in a gravity-level, body-heading frame."""
    xyz = np.asarray(points, dtype=float)
    selected = np.asarray(support_mask, dtype=bool)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or selected.shape != (len(xyz),):
        raise ValueError("Expected an Nx3 point cloud and one support flag per point")
    near, far = sections
    if not 0 <= near[0] < near[1] < far[0] < far[1]:
        raise ValueError("Use two disjoint, increasing forward sections")
    if not 0 < bin_m < min_width_m <= 2 * lateral_limit_m or max_center_shift_m <= 0:
        raise ValueError("Invalid corridor geometry")
    if min_points < 1 or min_points_per_bin < 1:
        raise ValueError("Point thresholds must be positive")

    x, y, _ = xyz.T
    usable = selected & np.isfinite(xyz).all(axis=1) & (np.abs(y) < lateral_limit_m)
    bins = np.linspace(-lateral_limit_m, lateral_limit_m,
                       int(np.ceil(2 * lateral_limit_m / bin_m)) + 1)
    bounds = []
    for lo, hi in (near, far):
        strip = y[usable & (x > lo) & (x < hi)]
        if len(strip) < min_points:
            return None
        density, _ = np.histogram(strip, bins=bins)
        components, count = label(binary_closing(density >= min_points_per_bin,
                                                  structure=np.ones(4, dtype=bool)))
        candidates = []
        for index in range(1, count + 1):
            indices = np.flatnonzero(components == index)
            left, right = bins[indices[0]], bins[indices[-1] + 1]
            if right - left >= min_width_m:
                score = len(indices) - 4 * abs((left + right) / 2)
                candidates.append((score, float(left), float(right)))
        if not candidates:
            return None
        _, left, right = max(candidates)
        bounds.append(((lo + hi) / 2, (left + right) / 2, right - left))

    (nx, ny, nw), (fx, fy, fw) = bounds
    if abs(fy - ny) > max_center_shift_m:
        return None
    return Corridor((nx, ny), (fx, fy), nw, fw, atan2(fy - ny, fx - nx))


def image_yaw_error_rad(pixel_u, cx, fx):
    """Image bearing for an aligned forward camera with optical x right, base yaw left."""
    if not all(isfinite(x) for x in (pixel_u, cx, fx)) or fx <= 0:
        raise ValueError("Expected finite pixel coordinates and positive focal length")
    return -atan2(pixel_u - cx, fx)
