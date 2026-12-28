"""Metric colored floor regions from source-paired onboard RGB-D."""
from dataclasses import dataclass

import numpy as np
from PIL import Image
from scipy.ndimage import binary_erosion, find_objects, label
from scipy.spatial import QhullError, ConvexHull

from observe import COLORS


@dataclass
class FloorRegion:
    stamp_ns: int
    center: np.ndarray
    elevation: float
    area: float
    radius: float
    hull: np.ndarray
    complete: bool

    def signed_margin(self, xy):
        """Distance inside the currently observed convex color boundary."""
        return float(-(self.hull[:, :2] @ xy + self.hull[:, 2]).max())


def detect_regions(sample, color, support_height):
    """Return metric components on level or gently sloped support."""
    stamp, rgb, depth, k, (offset, optical), (pos, rot) = sample
    h, s, v = np.moveaxis(np.asarray(Image.fromarray(rgb).convert("HSV")), 2, 0)
    lo, hi = (x*255/360 for x in COLORS[color])
    mask = (h >= lo) & (h <= hi) & (s >= 145) & (v >= 48)
    mask &= np.isfinite(depth) & (depth > .13) & (depth < 6.)
    components, _ = label(mask)
    regions = []
    for i, box in enumerate(find_objects(components), 1):
        if box is None or min(axis.stop-axis.start for axis in box) < 4:
            continue
        selected = components[box] == i
        y, x = np.nonzero(selected)
        if len(x) < 36:
            continue
        x, y = x + box[1].start, y + box[0].start
        z = depth[y, x]
        camera = np.column_stack(((x-k[0, 2])*z/k[0, 0], (y-k[1, 2])*z/k[1, 1], z))
        body = camera @ optical.T + offset
        points = body @ rot.T + pos
        good = np.abs(points[:, 2]-support_height) < .29
        good &= (body[:, 0] > .40) | (np.abs(body[:, 1]) > .21) | (body[:, 0] < -.32)
        if good.sum() < 30:
            continue
        boundary = (selected & ~binary_erosion(selected))[selected]
        elevation = float(np.median(points[good, 2]))
        good &= np.abs(points[:, 2]-elevation) < .042
        if good.sum() < 30:
            continue
        xy = points[good, :2]
        lo_xy, hi_xy = np.quantile(xy, [.02, .98], axis=0)
        if min(hi_xy-lo_xy) < .125 or max(hi_xy-lo_xy) > 2.25:
            continue
        xy = xy[np.all((xy >= lo_xy-.04) & (xy <= hi_xy+.04), axis=1)]
        try:
            hull = ConvexHull(xy)
        except QhullError:
            continue
        if not .027 <= hull.volume <= 2.6:
            continue
        center = np.median(xy, axis=0)
        radius = float(np.sqrt(hull.volume/np.pi))
        edge = points[good & boundary, :2]
        complete = False
        if len(edge) >= 20:
            origin = edge.mean(axis=0)
            local = edge-origin
            fit, *_ = np.linalg.lstsq(np.column_stack((2*local, np.ones(len(local)))),
                                      np.sum(local**2, axis=1), rcond=None)
            distances = np.linalg.norm(local-fit[:2], axis=1)
            angles = np.sort(np.arctan2(*(local-fit[:2]).T[::-1]))
            complete = (np.diff(np.r_[angles, angles[0]+2*np.pi]).max() < 1.2
                        and np.quantile(np.abs(distances-np.median(distances)), .80) < .06
                        and radius*.88 <= np.median(distances) < radius*1.55)
            if complete:
                center, radius = origin+fit[:2], float(np.median(distances))
        regions.append(FloorRegion(stamp, center, elevation, float(hull.volume),
                                   radius, hull.equations, bool(complete)))
    return sorted(regions, key=lambda region: region.area, reverse=True)
