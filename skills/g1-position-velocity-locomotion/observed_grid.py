"""Convert an observed flat-floor raster into a conservative navigation input."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from locomotion import FreeSpace


def observed_grid(stamp_ns, free_xy, origin_xy, cell_m):
    """Create FreeSpace. True cells cover observed floor and verified body-height clearance."""
    free = np.asarray(free_xy)
    origin = np.asarray(origin_xy, dtype=float)
    if (free.dtype != bool or free.ndim != 2 or not free.size or origin.shape != (2,)
            or not np.isfinite(origin).all() or not math.isfinite(cell_m) or cell_m <= 0):
        raise ValueError("Expected a nonempty XY boolean grid, cell-center origin, and cell size")
    distance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * cell_m
    obstacles = origin + np.argwhere(~free) * cell_m

    def swept_clear(start, end, clearance):
        count = max(1, math.ceil(np.linalg.norm(end - start) / (cell_m * .5)))
        cells = np.rint((np.linspace(start, end, count + 1) - origin) / cell_m).astype(int)
        if np.any(cells < 0) or np.any(cells >= np.asarray(free.shape)):
            return False
        # Include cell quantization, occupied-cell extent and gaps between samples.
        return bool(np.all(distance[cells[:, 0], cells[:, 1]] >= clearance + 1.67 * cell_m))

    return FreeSpace(stamp_ns, obstacles, swept_clear)
