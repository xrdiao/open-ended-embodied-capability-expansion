"""Locate open rectangular bins and audit transfers in registered RGB-D."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.spatial import QhullError

from tabletop import fit_rectangle


@dataclass(frozen=True)
class OpenBin:
    center: np.ndarray
    size: np.ndarray
    axis: np.ndarray
    floor: float
    rim: float

    @property
    def basis(self):
        return np.column_stack((self.axis, [-self.axis[1], self.axis[0]]))

    def offsets(self, xy):
        return (xy - self.center) @ self.basis


def locate_open_bin(frame, region, floor_band, rim_band):
    """Fit a visible interior floor in an XY window with observed Z bands."""
    x0, x1, y0, y1 = region
    cloud = frame.cloud()
    x, y, z = cloud.transpose(2, 0, 1)
    roi = (x > x0) & (x < x1) & (y > y0) & (y < y1)
    floor = roi & (z > floor_band[0]) & (z < floor_band[1])
    rim = roi & (z > rim_band[0]) & (z < rim_band[1])
    if floor.sum() < 100 or rim.sum() < 20:
        raise ValueError("Bin floor or rim has insufficient depth samples")
    center, size, axis = fit_rectangle(cloud[floor, :2])
    if axis[0] < 0:
        axis = -axis
    if np.any(size < .04):
        raise ValueError("Bin interior footprint is too small to resolve")
    p = (cloud[rim, :2] - center) @ np.column_stack((axis, [-axis[1], axis[0]]))
    rim_edges = np.min(np.abs(np.abs(p) - size / 2), axis=1)
    if np.median(rim_edges) > .018:
        raise ValueError("Observed rim does not surround the floor footprint")
    return OpenBin(center, size, axis, float(np.median(z[floor])), float(np.median(z[rim])))


def audit_transfer(before, after, source, support_z, target, slot, *,
                   source_radius=.018, target_radius=.064, height_error=.010):
    """Check empty source and a footprint of the expected height at the target slot.

    Frames must be fresh RGB-D/TF observations with the arm withdrawn. Source
    provides center, size and top, as returned by tabletop.rectangles.
    """
    a, b = before.cloud(), after.cloud()
    before_stamp, after_stamp = int(before.stamps[1]), int(after.stamps[1])
    for frame in (before, after):
        rgb_ns, depth_ns, tf_ns = map(int, frame.stamps)
        if abs(rgb_ns - depth_ns) > 15_000_000 or abs(tf_ns - depth_ns) > 50_000_000:
            raise ValueError("RGB, depth and TF timestamps are not paired")
    if after_stamp <= before_stamp:
        raise ValueError("The target observation must follow the source observation")
    object_height = source.top - support_z
    if object_height <= 0:
        raise ValueError("Source object must be above the support")

    source_mask = np.sum((b[..., :2] - source.center)**2, axis=-1) < source_radius**2
    before_source = np.sum((a[..., :2] - source.center)**2, axis=-1) < source_radius**2
    source_top_count = int(np.count_nonzero(source_mask & (abs(b[..., 2] - source.top) < height_error / 2)))
    initial_top_count = int(np.count_nonzero(before_source & (abs(a[..., 2] - source.top) < height_error / 2)))
    support_count = int(np.count_nonzero(source_mask & (abs(b[..., 2] - support_z) < .006)))
    source_clear = initial_top_count >= 8 and source_top_count <= 2 and support_count >= 8

    expected = target.floor + object_height
    z = b[..., 2]
    local = target.offsets(b[..., :2])
    inside = np.all(abs(local) < target.size / 2 - .005, axis=-1)
    near = np.sum((b[..., :2] - slot)**2, axis=-1) < target_radius**2
    layer = inside & near & (abs(z - expected) < height_error) & (z > target.floor + .010)
    labels, count = ndimage.label(layer)
    parts = []
    for label in range(1, count + 1):
        pixels = labels == label
        if pixels.sum() < 12:
            continue
        points = b[pixels]
        try:
            center, size, axis = fit_rectangle(points[:, :2])
        except QhullError:
            continue
        if np.linalg.norm(center - slot) > .032:
            continue
        if np.any(size < source.size * .68) or np.any(size > source.size * 1.35 + .008):
            continue
        half = np.column_stack((axis, [-axis[1], axis[0]])) * (size / 2)
        corners = center + np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]]) @ half.T
        margin = np.min(target.size / 2 - abs(target.offsets(corners)))
        if margin < .003:
            continue
        parts.append((int(pixels.sum()), center, size, float(np.median(points[:, 2])), float(margin)))
    measured = max(parts, key=lambda part: part[0], default=None)
    return {
        "verified": source_clear and measured is not None,
        "source_clear": source_clear,
        "source_top_pixels_before": initial_top_count,
        "source_top_pixels_after": source_top_count,
        "source_support_pixels_after": support_count,
        "source_stamp_ns": before_stamp,
        "target_stamp_ns": after_stamp,
        "target_top_expected_m": float(expected),
        "target_pixels": measured[0] if measured else 0,
        "target_center": measured[1].tolist() if measured else None,
        "target_size_m": measured[2].tolist() if measured else None,
        "target_top_m": measured[3] if measured else None,
        "footprint_rim_margin_m": measured[4] if measured else None,
    }
