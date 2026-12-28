"""Conservative rectangular-box release checks in metres."""
from dataclasses import dataclass
from typing import Literal

import numpy as np


@dataclass(frozen=True)
class ReleaseCheck:
    status: Literal["safe", "unsafe", "unknown"]
    wall_clearance_m: float | None
    support_clearance_m: float | None
    reasons: tuple[str, ...] = ()


def _array(value, shape, name):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return array


def check_release(
    payload_points, *,
    rotation, position, box_axes, box_bounds, support_z_m, unseen_padding_m,
    min_wall_clearance_m=0.0, min_support_clearance_m=0.0,
    max_support_clearance_m=None,
):
    """Check a vertical release against inner walls and a support height.

    Points and symmetric padding are in the same gripper-local frame.
    The mount-frame point is rotation @ local + position. Box axes are
    orthonormal XY rows. Each box_bounds row is (min, max) along one axis,
    using mount XY projected onto that axis. support_z_m describes the
    flat landing plane under the footprint.

    Padding is a scalar or three local-axis distances. The caller must
    bound unseen geometry and measurement error with the expanded local
    bounding box. Use None if any required input is unknown. Zero padding
    means the sampled local bounds already enclose the payload.

    Clearances are signed. The wall check includes the footprint above
    the rim so a vertical drop can pass through the opening. This checks
    payload geometry at the supplied pose. Link and finger clearance,
    post-release motion, and containment verification are separate.
    """
    required = {
        "payload_points": payload_points,
        "rotation": rotation,
        "position": position,
        "box_axes": box_axes,
        "box_bounds": box_bounds,
        "support_z_m": support_z_m,
        "unseen_padding_m": unseen_padding_m,
    }
    missing = tuple(f"unknown {name}" for name, value in required.items() if value is None)
    if missing:
        return ReleaseCheck("unknown", None, None, missing)

    points = np.asarray(payload_points, dtype=float)
    if points.size == 0:
        return ReleaseCheck("unknown", None, None, ("no payload samples",))
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("payload_points must have shape (N, 3)")
    if not np.isfinite(points).all():
        return ReleaseCheck("unknown", None, None, ("nonfinite payload samples",))

    rot = _array(rotation, (3, 3), "rotation")
    pos = _array(position, (3,), "position")
    axes = _array(box_axes, (2, 2), "box_axes")
    bounds = _array(box_bounds, (2, 2), "box_bounds")
    support_z = float(_array(support_z_m, (), "support_z_m"))
    if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-4, rtol=0) or np.linalg.det(rot) <= 0:
        raise ValueError("rotation must be a proper rotation matrix")
    if not np.allclose(axes @ axes.T, np.eye(2), atol=1e-4, rtol=0):
        raise ValueError("box_axes must have orthonormal rows")
    if np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError("each box bound must be ordered (min, max)")

    padding = np.asarray(unseen_padding_m, dtype=float)
    if padding.shape not in ((), (3,)) or not np.isfinite(padding).all() or np.any(padding < 0):
        raise ValueError("unseen_padding_m must be a nonnegative finite scalar or 3-vector")

    min_wall = float(_array(min_wall_clearance_m, (), "min_wall_clearance_m"))
    min_support = float(_array(min_support_clearance_m, (), "min_support_clearance_m"))
    max_support = float("inf")
    if max_support_clearance_m is not None:
        max_support = float(_array(max_support_clearance_m, (), "max_support_clearance_m"))
    if min_wall < 0 or min_support < 0 or max_support < min_support:
        raise ValueError("clearance limits must be nonnegative and ordered")

    lower, upper = points.min(axis=0), points.max(axis=0)
    local_center = (lower + upper) / 2
    half_size = (upper - lower) / 2 + padding
    center = rot @ local_center + pos

    # Exact projections of the expanded local bounding box onto each axis.
    wall_center = axes @ center[:2]
    wall_radius = np.abs(axes @ rot[:2, :]) @ half_size
    wall_clearance = float(min(
        np.min(wall_center - wall_radius - bounds[:, 0]),
        np.min(bounds[:, 1] - wall_center - wall_radius),
    ))
    support_clearance = float(center[2] - np.abs(rot[2]) @ half_size - support_z)

    reasons = []
    if wall_clearance < min_wall:
        reasons.append("wall clearance below minimum")
    if support_clearance < min_support:
        reasons.append("support clearance below minimum")
    observed_support_clearance = float(np.min(points @ rot[2]) + pos[2] - support_z)
    if observed_support_clearance > max_support:
        reasons.append("release height exceeds maximum")
    return ReleaseCheck(
        "unsafe" if reasons else "safe", wall_clearance, support_clearance, tuple(reasons)
    )
