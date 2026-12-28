"""Estimate rectilinear stair treads and a colored landing marker from RGB-D."""
import numpy as np
from scipy.ndimage import label

from public_quadruped import cloud


def largest(mask):
    ids, _ = label(mask)
    counts = np.bincount(ids.ravel())
    counts[0] = 0
    if counts.max() == 0:
        raise ValueError("No connected marker in the public image")
    return ids == counts.argmax()


class Terrain:
    def __init__(self, frame, marker_min_pixels=30):
        world = cloud(frame)
        r, g, b = frame["rgb"].astype(np.int16).transpose(2, 0, 1)
        marker = largest((g > 1.26*r) & (g > 1.10*b) & (g > 125) &
                         np.isfinite(world[..., 2]))
        points = world[marker]
        if len(points) < marker_min_pixels:
            raise ValueError("Public marker silhouette is too small")
        self.goal = np.median(points, axis=0)
        self.marker_radius = float(np.percentile(np.linalg.norm(points[:, :2]-self.goal[:2], axis=1), 94))
        self.origin = frame["base_p"][:2]
        direction = self.goal[:2] - self.origin
        self.axis = direction / np.linalg.norm(direction)
        self.side = np.array([-self.axis[1], self.axis[0]])
        self.yaw = np.arctan2(self.axis[1], self.axis[0])
        along, lateral = self.coordinates(world[..., :2])
        height = world[..., 2]
        region = ((along > .35) & (along < np.linalg.norm(direction) + .18) &
                  (abs(lateral) < .64) & np.isfinite(height) & (height > .035) &
                  (height < self.goal[2]+.008))
        bins, counts = np.unique(np.round(height[region], 3), return_counts=True)
        peaks = []
        for i in np.argsort(counts)[::-1]:
            z = bins[i]
            if counts[i] < 80 or any(abs(z-p) < .02 for p in peaks):
                continue
            face = (abs(height-z) < .003) & (along > .35) & (abs(lateral) < .72)
            if np.ptp(lateral[face]) > .45:
                peaks.append(float(z))
        if not peaks:
            raise ValueError("No broad horizontal treads from public depth")
        self.treads = []
        for z in sorted(peaks):
            face = (abs(height-z) < .0028) & (along > .35) & (abs(lateral) < .72)
            left, right = np.percentile(lateral[face], [1,99])
            start, end = np.percentile(along[face], [1,99])
            self.treads.append(dict(z=z, start=float(start-.010), end=float(end+.010),
                                    left=float(left-.008), right=float(right+.008)))
        self.treads.sort(key=lambda t:t["start"])
        if len(self.treads) < 2 or np.any(np.diff([t["z"] for t in self.treads]) <= 0):
            raise ValueError(f"Stairs must have ascending, contiguous treads: {self.treads}")
        for a, b in zip(self.treads, self.treads[1:]):
            boundary = (a["end"] + b["start"])/2
            a["end"] = b["start"] = boundary

    def coordinates(self, xy):
        delta = xy-self.origin
        return delta@self.axis, delta@self.side

    def height(self, xy):
        along, lateral = self.coordinates(xy)
        result = np.zeros_like(along)
        for t in self.treads:
            mask = ((along >= t["start"]) & (along < t["end"]) &
                    (lateral >= t["left"]) & (lateral < t["right"]))
            result = np.where(mask, t["z"], result)
        return result
