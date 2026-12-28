"""Fit visible, nearly horizontal rectangular surfaces from registered RGB-D."""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import find_objects, label
from scipy.spatial import QhullError

from panda_public import cloud
from tabletop_scene import fitted_rectangle


@dataclass(frozen=True)
class Plate:
    center: np.ndarray
    axes: np.ndarray
    sizes: np.ndarray
    top: float
    rgb: np.ndarray
    pixels: int

    def report(self):
        return dict(center=self.center.round(4).tolist(), axes=self.axes.round(4).tolist(),
                    sizes=self.sizes.round(4).tolist(), top=round(self.top, 4),
                    rgb=self.rgb.astype(int).tolist(), pixels=self.pixels)


def detect(frame, bounds, surface=0., minimum_height=.005, maximum_height=.23):
    """Return exposed top rectangles within XY bounds and above a measured support."""
    point = cloud(frame)
    x, y, z = np.moveaxis(point, -1, 0)
    (xmin, xmax), (ymin, ymax) = bounds
    active = (x > xmin) & (x < xmax) & (y > ymin) & (y < ymax)
    active &= (z >= surface + minimum_height) & (z <= surface + maximum_height)
    # Remove interpolation points along depth steps, while retaining each flat interior.
    dz = np.full(z.shape, np.inf)
    dz[1:-1, 1:-1] = np.maximum(abs(z[:-2, 1:-1] - z[2:, 1:-1]),
                               abs(z[1:-1, :-2] - z[1:-1, 2:]))
    active &= dz < .003
    if not np.any(active):
        return []
    levels = np.round(z[active] * 1000).astype(int)
    histogram = np.bincount(levels - levels.min())
    objects = []
    while histogram.max() >= 45:
        index = int(histogram.argmax())
        height = (index + levels.min()) / 1000
        histogram[max(0, index - 3):index + 4] = 0
        components, _ = label(active & (abs(z - height) < .003))
        for identifier, region in enumerate(find_objects(components), 1):
            part = components[region] == identifier
            count = int(part.sum())
            if count < 45:
                continue
            points = point[region][part]
            try:
                center, axes, inner_sizes = fitted_rectangle(points[:, :2])
            except QhullError:
                continue
            short, long = inner_sizes
            if short < .025 or long < .046 or long > .28 or long / short > 4.5:
                continue
            # Projected sampling and the depth-step filter remove roughly one pixel per edge.
            pixel = float(np.median(frame["depth"][region][part])) / frame["k"][0, 0]
            if count * pixel**2 < inner_sizes.prod() * .55:
                continue
            rgb = np.median(frame["rgb"][region][part], axis=0)
            objects.append(Plate(center, axes, inner_sizes + 2.5 * pixel,
                                 float(np.median(points[:, 2])), rgb, count))
    return sorted(objects, key=lambda obj: -obj.pixels)


def visible_layer(frame, ref, height):
    """Fit one exposed support rim near a reference top and measured height."""
    points = cloud(frame)
    local = (points[..., :2] - ref.center) @ ref.axes.T
    extent = ref.sizes / 2
    inside = np.all(abs(local) < extent + .023, axis=-1)
    exposed = np.any(abs(local) > extent - .006, axis=-1)
    ring = points[inside & exposed & (abs(points[..., 2] - height) < .0025)]
    if len(ring) < 55:
        raise RuntimeError("Lower book rim has insufficient visible depth")
    center, axes, sizes = fitted_rectangle(ring[:, :2])
    if min(sizes) < .042 or max(sizes) > .16:
        raise RuntimeError("Visible lower rim is inconsistent with a book")
    return center, axes, sizes
