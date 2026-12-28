"""Short-horizon screen for observed body obstacles and candidate footholds."""
import numpy as np

from terrain_footprint_planning import SupportGrid


def build_footprint(terrain, *, support_radius=.17, half_length=.36, half_width=.23):
    """Build a geometric footprint and preserve unsupported grid cells."""
    cells = np.arange(len(terrain.free))
    axes = terrain.world(np.column_stack((cells, cells)))
    z = np.where(terrain.distance < support_radius, terrain.inferred, np.nan)
    grid = SupportGrid(axes[:, 0], axes[:, 1], z, terrain.hazards)
    return grid.footprint(half_x=half_length, half_y=half_width)


def sweep_rejection(terrain, footprint, state, command, support_level, *,
                    max_step=.13, minimum_footholds=3):
    """Return a rejection reason or None for the current local projection.

    state is derived from fresh Go2 observations. XY and soles use the same
    local map as terrain, while the command and velocity use the body frame.
    A passing screen describes sampled evidence for a request and does not
    certify the actual gait trajectory, occupied volume, or future support.
    """
    if footprint is None:
        return "map_unavailable"
    pos, rot = state["pos"][:2], state["rot"]
    yaw = np.arctan2(rot[1, 0], rot[0, 0])
    body = command[:2]*.44 + state["v"][:2]*.18
    displacement = rot[:2, :2] @ body
    yaw_delta = command[2]*.48
    sole_xy = state["odom"].soles_world[:, :2]
    offset = (sole_xy-pos) @ rot[:2, :2]
    for u in np.linspace(0., 1., 5):
        xy = pos+u*displacement
        angle = yaw+u*yaw_delta
        cells = footprint.cells([*xy, angle])
        if np.any(cells < 0) or np.any(cells >= footprint.grid.height.shape):
            return "outside_observed_grid"
        i, j = cells.T
        if footprint.grid.obstacle[i, j].any():
            return "observed_body_obstacle"
        if u == 0.:
            continue
        c, s = np.cos(angle), np.sin(angle)
        feet = xy + offset @ np.array([[c, s], [-s, c]])
        # Use the continuous footprint grid origin so an out-of-map sole
        # cannot be clamped to the last observed cell.
        cells = np.floor((feet-footprint.grid.origin)/footprint.grid.cell).astype(int)
        inside = np.all((cells >= 0) & (cells < footprint.grid.height.shape), axis=1)
        i, j = cells[inside].T
        height = footprint.grid.height[i, j]
        valid = np.isfinite(height) & (np.abs(height-support_level) < max_step)
        if np.count_nonzero(valid) < minimum_footholds:
            return "insufficient_prospective_foot_support"
        if not terrain.clear(xy):
            return "centerline_not_observed_free"
    return None
