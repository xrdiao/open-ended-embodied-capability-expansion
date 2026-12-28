"""Estimate an open storage box and raised objects from registered RGB-D."""
from dataclasses import dataclass

import numpy as np
from PIL import Image
from scipy.ndimage import label
from scipy.spatial import ConvexHull, QhullError

from lid_geometry import BoxLid
from panda_public import cloud


@dataclass(frozen=True)
class TableObject:
    center: np.ndarray
    top: float
    base: float
    axes: np.ndarray
    sizes: np.ndarray
    hue: int | None
    pixels: int


@dataclass(frozen=True)
class StorageBox:
    lid: BoxLid
    axes: np.ndarray
    outside: np.ndarray
    floor: float
    edge: np.ndarray
    thickness: float

    @property
    def inside(self):
        return np.array([self.lid.s_inside, self.lid.f_inside])

    def contains(self, xy, margin=0.):
        return np.all((xy @ self.axes.T >= self.inside[:, 0] + margin)
                      & (xy @ self.axes.T <= self.inside[:, 1] - margin), axis=-1)


def hsv(frame):
    return np.asarray(Image.fromarray(frame["rgb"]).convert("HSV"))


def region(points, workspace):
    lo, hi = np.asarray(workspace).T
    return np.all((points[..., :2] > lo) & (points[..., :2] < hi), axis=-1)


def peak(z):
    bins = np.round(z * 1000).astype(int)
    values, counts = np.unique(bins, return_counts=True)
    return values[np.argmax(counts)] / 1000.


def estimate_box(frames, workspace):
    overhead, oblique = (frames[name] for name in ("overhead", "oblique"))
    p = cloud(overhead)
    o = cloud(oblique)
    valid = region(p, workspace)
    table_z = peak(p[..., 2][valid & (abs(p[..., 2]) < .035)])
    h, s, _ = np.moveaxis(hsv(oblique), -1, 0)
    panel = (region(o, workspace) & (o[..., 2] > table_z + .135)
             & (o[..., 2] < table_z + .42) & (h > 135) & (h < 171) & (s > 55))
    labels, count = label(panel)
    if not count:
        raise ValueError("Open box panel is not visible")
    largest = np.argmax(np.bincount(labels[panel])[1:]) + 1
    points = o[labels == largest]
    if len(points) < 500:
        raise ValueError("Insufficient open box panel support")
    _, _, vh = np.linalg.svd(points - np.mean(points, axis=0), full_matrices=False)
    front = vh[-1, :2].copy()
    front /= np.linalg.norm(front)
    above_table = valid & (p[..., 2] > table_z + .005) & (p[..., 2] < table_z + .42)
    labels, count = label(above_table)
    biggest = np.argmax(np.bincount(labels[above_table])[1:]) + 1
    box_points = p[labels == biggest]
    low = box_points[box_points[:, 2] < table_z + .03]
    if len(low) < 500:
        raise ValueError("Box bottom is not visible in the overhead camera")
    floor = peak(low[:, 2])
    floor_points = low[abs(low[:, 2] - floor) < .002]
    if (np.median(floor_points[:, :2], axis=0) - np.mean(points[:, :2], axis=0)) @ front < 0:
        front = -front
    axis = np.array([-front[1], front[0]])
    axes = np.array([axis, front])
    sf = points[:, :2] @ axes.T
    z = points[:, 2]
    z_top = np.quantile(z, .995)
    # The middle of the visible face avoids hinge and top-edge depth mixing.
    middle = (z > np.quantile(z, .10)) & (z < np.quantile(z, .90))
    slope, intercept = np.polyfit(z[middle], sf[middle, 1], 1)
    rim_points = box_points[(box_points[:, 2] > floor + .045)
                            & (box_points[:, 2] < z_top - .11)]
    if len(rim_points) < 300:
        raise ValueError("Box rim has insufficient depth support")
    rim = peak(rim_points[:, 2])
    walls = rim_points[abs(rim_points[:, 2] - rim) < .004, :2] @ axes.T
    outside = np.quantile(walls, [.003, .997], axis=0).T
    floor_sf = floor_points[:, :2] @ axes.T
    inside = np.quantile(floor_sf, [.002, .998], axis=0).T
    # The rear bottom may be occluded by the panel; recover it from the rim.
    inside[1, 0] = min(inside[1, 0], intercept + slope * rim + .015)
    # A raised item may connect the rim mask to a floor-height patch outside
    # the container. Its projection cannot enlarge the opening past the rim.
    inside[:, 0] = np.maximum(inside[:, 0], outside[:, 0] + .004)
    inside[:, 1] = np.minimum(inside[:, 1], outside[:, 1] - .004)
    if np.any(np.diff(inside)[:, 0] < .10) or rim - floor < .04:
        raise ValueError("Observed container opening is inconsistent")
    face_at_rim = intercept + slope * rim
    hinge_f = face_at_rim - .005
    center_s = np.mean(outside[0])
    lid = BoxLid(tuple(np.r_[axis, 0.]), tuple(np.r_[front, 0.]),
                 tuple(inside[0]), tuple(inside[1]), rim,
                 tuple(np.r_[np.array([center_s, hinge_f]) @ axes, rim + .002]),
                 (float(intercept), float(slope)))
    edge = np.r_[np.array([center_s, intercept + slope * z_top]) @ axes, z_top]
    return float(table_z), StorageBox(lid, axes, outside, floor, edge, .018)


def fitted_rectangle(xy):
    hull = xy[ConvexHull(xy).vertices]
    directions = np.roll(hull, -1, axis=0) - hull
    best = None
    for direction in directions:
        axis = direction / np.linalg.norm(direction)
        axes = np.array([axis, [-axis[1], axis[0]]])
        coords = hull @ axes.T
        low, high = coords.min(axis=0), coords.max(axis=0)
        size = high - low
        if best is None or size.prod() < best[0]:
            order = np.argsort(size)
            best = (size.prod(), (low + high) / 2 @ axes, axes[order], size[order])
    return best[1:]


def top_rectangle(xy):
    """Fit a usable tabletop footprint after trimming depth edge pixels."""
    if len(xy) < 35:
        return None
    lo, hi = np.quantile(xy, [.008, .992], axis=0)
    xy = xy[np.all((xy >= lo) & (xy <= hi), axis=1)]
    try:
        center, axes, extent = fitted_rectangle(xy)
    except QhullError:
        return None
    if min(extent) < .012 or max(extent) > .17:
        return None
    return center, axes, extent


def neighboring_top(p, area, color, primary, table_z):
    # A touching object can join the same depth component without lying beneath
    # the higher one. Require a colored plateau clear of the primary footprint.
    if primary.base > table_z + .010:
        return None
    rows, cols = np.nonzero(area)
    roi = np.s_[rows.min():rows.max()+1, cols.min():cols.max()+1]
    p, area, color = p[roi], area[roi], color[roi]
    z = p[..., 2]
    bounds = np.abs((p[..., :2] - primary.center) @ primary.axes.T)
    candidate = (area & (z > table_z + .015) & (z < primary.top - .011)
                 & (color[..., 1] > 58)
                 & np.any(bounds > primary.sizes / 2 + .008, axis=-1))
    if candidate.sum() < 140:
        return None
    height = peak(z[candidate])
    fields, count = label(candidate & (abs(z - height) < .0035))
    if count == 0:
        return None
    identifier = np.argmax(np.bincount(fields[fields > 0])[1:]) + 1
    top_mask = fields == identifier
    if top_mask.sum() < 125:
        return None
    estimate = top_rectangle(p[top_mask, :2])
    if estimate is None:
        return None
    center, axes, extent = estimate
    if min(extent) < .019 or max(extent) > .12:
        return None
    hue = int(np.median(color[..., 0][top_mask]))
    return TableObject(center, float(height), float(table_z), axes, extent, hue, int(top_mask.sum()))


def tabletop_objects(frame, workspace, table_z, box):
    p = cloud(frame)
    z = p[..., 2]
    active = (region(p, workspace) & (z > table_z + .004)
              & (z < table_z + .13))
    sf = p[..., :2] @ box.axes.T
    inside_box = np.all((sf > box.outside[:, 0] - .008)
                        & (sf < box.outside[:, 1] + .008), axis=-1)
    active &= ~inside_box
    components, count = label(active)
    sizes = np.bincount(components.ravel(), minlength=count + 1)
    color = hsv(frame)
    objects = []
    for i in np.flatnonzero((sizes >= 70) & (sizes < 4000)):
        if i == 0:
            continue
        area = components == i
        points = p[area]
        top = peak(points[points[:, 2] > table_z + .012, 2]) if np.any(
            points[:, 2] > table_z + .012) else table_z + .01
        tall = (z > top + .013) & area
        if tall.sum() >= 85:
            top = peak(z[tall])
        top_mask = area & (abs(z - top) < .0045)
        estimate = top_rectangle(p[top_mask, :2])
        if estimate is None:
            continue
        center, axes, extent = estimate
        lower = points[(points[:, 2] > table_z + .013) & (points[:, 2] < top - .014), 2]
        base = table_z
        if len(lower) >= 90 and extent[1] > 1.22 * extent[0]:
            candidate = peak(lower)
            support = points[abs(points[:, 2] - candidate) < .0015, :2]
            if len(support) >= 65:
                support_bounds = np.quantile((support-center) @ axes.T, [.02, .98], axis=0)
                if np.all(support_bounds[0] < .012) and np.all(support_bounds[1] > -.012):
                    base = candidate
        saturated = top_mask & (color[..., 1] > 62)
        hue = int(np.median(color[..., 0][saturated])) if saturated.sum() >= 40 else None
        if base == table_z and extent[1] > 1.5 * extent[0] and top_mask.sum() < .74 * len(points):
            elevated = points[points[:, 2] > table_z + .009, :2]
            footprint = np.quantile(elevated @ axes.T, [.02, .98], axis=0)
            footprint_extent = np.ptp(footprint, axis=0)
            if (footprint_extent[1] < min(.118, extent[1] + .024)
                    and footprint_extent[0] < min(.088, extent[0] + .031)):
                center = footprint.mean(axis=0) @ axes
                extent = np.maximum(extent, footprint_extent)
        primary = TableObject(center, float(top), float(base), axes, extent, hue, int(top_mask.sum()))
        objects.append(primary)
        neighbor = neighboring_top(p, area, color, primary, table_z)
        if neighbor is not None:
            objects.append(neighbor)
    return objects
