"""Fit support and rectangular footprints from registered overhead ALOHA RGB-D."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError


@dataclass
class Rectangle:
    center: np.ndarray
    size: np.ndarray
    axis: np.ndarray
    top: float
    rgb: np.ndarray
    pixels: int

    def report(self):
        return {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in vars(self).items()}


def fit_rectangle(xy):
    hull = xy[ConvexHull(xy).vertices]
    edges = np.roll(hull, -1, axis=0) - hull
    headings = np.arctan2(edges[:, 1], edges[:, 0]) % (np.pi / 2)
    best = None
    for heading in headings:
        c, s = np.cos(heading), np.sin(heading)
        basis = np.array([[c, -s], [s, c]])
        projected = hull @ basis
        low, high = projected.min(axis=0), projected.max(axis=0)
        spans = high - low
        if best is None or spans.prod() < best[0]:
            major = np.argmax(spans)
            best = (spans.prod(), basis @ ((high + low) / 2), spans[[major, 1-major]], basis[:, major])
    _, center, size, axis = best
    return center, size, axis


def support_height(cloud, region):
    inside = (
        (cloud[..., 0] >= region[0]) & (cloud[..., 0] <= region[1]) &
        (cloud[..., 1] >= region[2]) & (cloud[..., 1] <= region[3]) &
        np.isfinite(cloud[..., 2])
    )
    z = cloud[..., 2][inside]
    if len(z) < 100:
        raise ValueError("Insufficient depth in tabletop region")
    levels, counts = np.unique(np.rint(z / .004), return_counts=True)
    peak = levels[counts.argmax()] * .004
    return float(np.median(z[np.abs(z - peak) < .005]))


def rectangles(frame, region, support=None, min_height=.006, max_height=.14):
    """Return support Z and flat rectangular candidates in a mount-frame XY region."""
    cloud = frame.cloud()
    x, y, z = cloud.transpose(2, 0, 1)
    if support is None:
        support = support_height(cloud, region)
    available = (
        (x >= region[0]) & (x <= region[1]) & (y >= region[2]) & (y <= region[3]) &
        (z > support + min_height) & (z < support + max_height)
    )
    results = []
    while available.sum() >= 45:
        bins, counts = np.unique(np.rint(z[available] / .002), return_counts=True)
        level = bins[counts.argmax()] * .002
        layer = available & (np.abs(z - level) < .0029)
        available &= ~layer
        labels, count = ndimage.label(ndimage.binary_closing(layer, iterations=1))
        for label, sl in enumerate(ndimage.find_objects(labels, count), 1):
            if sl is None:
                continue
            active = (labels[sl] == label) & layer[sl]
            if active.sum() < 45:
                continue
            samples = cloud[sl][active]
            try:
                center, size, axis = fit_rectangle(samples[:, :2])
            except QhullError:
                continue
            projected = (samples[:, :2] - center) @ np.column_stack((axis, [-axis[1], axis[0]]))
            # Depth hits cover only the inscribed pixel centres. The hull still
            # has to be well supported throughout the fitted rectangular area.
            quadrants = np.bincount(
                2 * (projected[:, 0] > 0) + (projected[:, 1] > 0), minlength=4,
            )
            if size[1] < .035 or quadrants.min() < .08 * len(samples):
                continue
            top = float(np.median(samples[:, 2]))
            results.append(Rectangle(
                center, size, axis, top,
                np.median(frame.rgb[sl][active], axis=0), int(len(samples)),
            ))
    return support, sorted(results, key=lambda item: item.pixels, reverse=True)
