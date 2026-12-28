"""Local RGB-D tabletop localization using the public Panda snapshot fields.

All lengths are in metres in mount coordinates. The result describes visible
geometry and surrounding support, for a separate controller to plan a grasp.
"""

from collections.abc import Mapping

import numpy as np
from scipy.ndimage import find_objects, label
from scipy.spatial import ConvexHull, QhullError


def locate_frame(frame, target, *, workspace=None):
    """Localize from a PandaNode.snapshot() frame or an open NPZ replay."""
    camera_to_world = np.eye(4)
    camera_to_world[:3, :3] = frame["orient"]
    camera_to_world[:3, 3] = frame["origin"]
    return locate_grasp(frame["rgb"], frame["depth"], frame["k"], camera_to_world,
                        target, workspace=workspace)


def locate_grasp(rgb, depth, intrinsics, camera_to_world, target, *, workspace=None):
    """Return a JSON-compatible fit or a rejection with a reason.

    target requires kind ("cylinder", "rectangle", or "cup"), center_xy,
    top_z, and size (diameter or [length, width]). Optional fields are
    search_radius (allowed XY center displacement, default 0.06),
    top_tolerance (default 0.012), surface_z (default 0), and rgb (RGB8
    reference color from a well-exposed part of the object). workspace, if
    supplied, is (xmin, xmax, ymin, ymax) for the fitted center.

    center_xyz is the observed top/rim center. yaw is the rectangle long-axis
    angle in radians modulo pi, or None for a round object. support describes
    the observed top and nearby support plane. Use the supplied snapshot's
    timestamps to enforce frame freshness before calling this function.
    """
    kind = target["kind"]
    if kind not in ("cylinder", "rectangle", "cup"):
        raise ValueError("kind must be cylinder, rectangle, or cup")
    prior = np.asarray(target["center_xy"], dtype=float)
    size = np.sort(np.atleast_1d(np.asarray(target["size"], dtype=float)))[::-1]
    top_z = float(target["top_z"])
    surface_z = float(target.get("surface_z", 0.0))
    search = float(target.get("search_radius", 0.06))
    top_tolerance = float(target.get("top_tolerance", 0.012))
    reference = np.asarray(target["rgb"], dtype=float) if "rgb" in target else None
    expected_dimensions = 2 if kind == "rectangle" else 1
    if (prior.shape != (2,) or size.shape != (expected_dimensions,)
            or not np.isfinite(np.r_[prior, size, top_z, surface_z, search, top_tolerance]).all()
            or min(size) <= 0 or min(search, top_tolerance) <= 0 or top_z <= surface_z + 0.006):
        raise ValueError("invalid target center, size, search bounds or expected height")
    if reference is not None and (reference.shape != (3,) or not np.isfinite(reference).all()
                                  or min(reference) < 0 or not 0 < max(reference) <= 255):
        raise ValueError("target rgb must be a nonzero RGB8 triplet")
    if workspace is not None:
        workspace = np.asarray(workspace, dtype=float)
        if (workspace.shape != (4,) or not np.isfinite(workspace).all()
                or workspace[0] >= workspace[1] or workspace[2] >= workspace[3]):
            raise ValueError("workspace must be (xmin, xmax, ymin, ymax)")

    rgb, depth = np.asarray(rgb), np.asarray(depth, dtype=float)
    transform = np.asarray(camera_to_world, dtype=float)
    if depth.ndim != 2 or rgb.shape != (*depth.shape, 3) or transform.shape != (4, 4):
        raise ValueError("expected aligned RGB-D and a 4x4 optical-to-mount transform")
    if isinstance(intrinsics, Mapping):
        fx, fy, cx, cy = (intrinsics[key] for key in ("fx", "fy", "cx", "cy"))
    else:
        matrix = np.asarray(intrinsics).reshape(3, 3)
        fx, fy, cx, cy = matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0 or not np.isfinite(transform).all():
        raise ValueError("invalid camera calibration")

    v, u = np.ogrid[:depth.shape[0], :depth.shape[1]]
    with np.errstate(invalid="ignore"):
        xyz = np.stack((depth * (u - cx) / fx, depth * (v - cy) / fy, depth), axis=-1)
        xyz = xyz @ transform[:3, :3].T + transform[:3, 3]
    radius = np.linalg.norm(size) / 2
    valid = (depth > 0) & np.isfinite(xyz).all(axis=-1)
    roi = valid & (np.linalg.norm(xyz[..., :2] - prior, axis=-1) < search + radius + 0.035)
    rows, cols = np.nonzero(roi)
    if not len(rows):
        return _rejected("no_depth")
    crop = np.s_[rows.min():rows.max() + 1, cols.min():cols.max() + 1]
    points, colors = xyz[crop], rgb[crop]
    local_points = points[roi[crop]]
    z = points[..., 2]
    top = roi[crop] & (abs(z - top_z) <= top_tolerance) & (z > surface_z + 0.006)
    if top.sum() < 20:
        return _rejected("no_top_surface")

    # Try separate height modes so a nearby raised edge cannot join a thin top.
    bin_width = 0.0025
    edges = np.arange(top_z - top_tolerance, top_z + top_tolerance + bin_width, bin_width)
    height_counts, _ = np.histogram(z[top], bins=edges)
    modes = []
    fits = []
    for index in np.argsort(-height_counts):
        if height_counts[index] < 4:
            break
        mode = edges[index] + bin_width / 2
        if any(abs(mode - previous) < 0.004 for previous in modes):
            continue
        modes.append(mode)
        components, _ = label(top & (abs(z - mode) <= 0.005), structure=np.ones((3, 3)))
        for identifier, region in enumerate(find_objects(components), start=1):
            mask = components[region] == identifier
            if mask.sum() < 20:
                continue
            component = points[region][mask]
            fit = _fit_surface(kind, component, size)
            if fit is None:
                continue
            xy, dimensions, yaw, axes, geometry_error, coverage, normal = fit
            shift = np.linalg.norm(xy - prior)
            if shift > search:
                continue
            height = float(np.median(component[:, 2]))
            bounds_error = abs(dimensions - size) / np.maximum(0.006, 0.20 * size)
            if max(bounds_error) > 1:
                continue

            support, rejection = _check_support(kind, local_points, xy, dimensions, axes,
                                                height, surface_z, transform[:3, 3])
            support.update(top_points=len(component), shape_coverage=int(coverage),
                           top_normal=normal.tolist(),
                           size_error_m=abs(dimensions - size).tolist())
            result = {
                "ok": False,
                "reason": rejection,
                "center_xyz": [*xy.tolist(), height],
                "yaw": yaw,
                "size": dimensions.tolist() if kind == "rectangle" else float(dimensions[0]),
                "support": support,
            }
            if workspace is not None:
                xmin, xmax, ymin, ymax = workspace
                if not (xmin <= xy[0] <= xmax and ymin <= xy[1] <= ymax):
                    result["reason"] = "out_of_workspace"
            if reference is not None:
                color_fraction = _color_fraction(colors[region][mask], reference)
                support["color_fraction"] = color_fraction
                if color_fraction < 0.12 and result["reason"] is None:
                    result["reason"] = "color_mismatch"
            result["ok"] = result["reason"] is None
            score = (geometry_error + np.mean(bounds_error) + 0.2 * shift / search
                     + 0.25 * abs(height - top_z) / top_tolerance)
            fits.append((score, result))

    if not fits:
        return _rejected("shape_mismatch")
    fits.sort(key=lambda candidate: candidate[0])
    accepted = [candidate for candidate in fits if candidate[1]["ok"]]
    if not accepted:
        return fits[0][1]

    best = accepted[0][1]
    for _, other in accepted[1:]:
        separation = np.linalg.norm(np.subtract(other["center_xyz"][:2], best["center_xyz"][:2]))
        if separation > min(0.012, min(size) / 3):
            return _rejected("ambiguous")
    return best


def _rejected(reason):
    return {"ok": False, "reason": reason, "center_xyz": None, "yaw": None,
            "size": None, "support": {}}


def _fit_surface(kind, points, expected_size):
    xy = points[:, :2]
    centroid = xy.mean(axis=0)
    h = points[:, 2]
    slope = np.linalg.lstsq(xy - centroid, h - h.mean(), rcond=None)[0]
    if np.linalg.norm(slope) > 0.26:
        return None
    try:
        polygon = ConvexHull(xy)
        hull = xy[polygon.vertices]
    except QhullError:
        return None

    normal = np.r_[-slope, 1.]
    normal /= np.linalg.norm(normal)
    if kind == "rectangle":
        edges = np.roll(hull, -1, axis=0) - hull
        angles = np.arctan2(edges[:, 1], edges[:, 0]) % (np.pi / 2)
        cosine, sine = np.cos(angles), np.sin(angles)
        bases = np.stack((np.c_[cosine, sine], np.c_[-sine, cosine]), axis=1)
        projections = hull @ bases.transpose(0, 2, 1)
        spans = np.ptp(projections, axis=1)
        axes = bases[np.argmin(np.prod(spans, axis=1))]
        bounds = np.quantile(xy @ axes.T, [0.005, 0.995], axis=0)
        dimensions = np.ptp(bounds, axis=0)
        order = np.argsort(dimensions)[::-1]
        center = bounds.mean(axis=0) @ axes
        dimensions, axes = dimensions[order], axes[order]
        if min(dimensions) < 0.005:
            return None
        yaw = float(np.arctan2(axes[0, 1], axes[0, 0]) % np.pi)
        normalized = (xy - center) @ axes.T / dimensions
        coverage = _filled_cells(normalized, 4)
        if coverage < 13:
            return None
        box_fill = polygon.volume / np.prod(dimensions)
        if box_fill < 0.79:
            return None
        return center, dimensions, yaw, axes, 1.0 - coverage / 16, coverage, normal

    offsets = hull - centroid
    circle = np.linalg.lstsq(np.c_[2 * offsets, np.ones(len(offsets))],
                             np.sum(offsets ** 2, axis=1), rcond=None)[0]
    center = centroid + circle[:2]
    radii = np.linalg.norm(hull - center, axis=1)
    radius = np.median(radii)
    if radius < 0.005:
        return None
    residual = np.quantile(abs(radii - radius), 0.8)
    if residual > max(0.0023, 0.11 * radius):
        return None
    delta = xy - center
    distance = np.linalg.norm(delta, axis=1)
    coverage = _sectors(delta[(distance >= 0.78 * radius) & (distance <= 1.12 * radius)])
    if coverage < 7:
        return None
    if kind == "cylinder" and _filled_cells(delta / (1.3 * radius), 3) < 8:
        return None
    if kind == "cup" and np.mean(distance < 0.60 * radius) > 0.12:
        return None
    return (center, np.array([2 * radius]), None, None,
            residual / (expected_size[0] / 2), coverage, normal)


def _filled_cells(normalized, bins):
    inside = normalized[np.all(abs(normalized) < 0.5, axis=1)]
    cells = ((inside + 0.5) * bins).astype(int)
    return len(np.unique(cells[:, 0] * bins + cells[:, 1]))


def _sectors(offsets):
    angle = np.arctan2(offsets[:, 1], offsets[:, 0])
    return len(np.unique(np.floor((angle + np.pi) * (4 / np.pi)).astype(int) % 8))


def _check_support(kind, points, center, dimensions, axes, top_z, surface_z, camera):
    delta = points[:, :2] - center
    radial = np.linalg.norm(delta, axis=1)
    if kind == "rectangle":
        distance = np.max(abs(delta @ axes.T) - dimensions / 2, axis=1)
    else:
        distance = radial - dimensions[0] / 2

    z = points[:, 2]
    near = (distance > 0.003) & (distance < 0.030)
    plane = near & (abs(z - surface_z) <= 0.004)
    plane_sectors = _sectors(delta[plane])
    support = {
        "plane_points": int(plane.sum()),
        "plane_sectors": plane_sectors,
        "surface_z": float(np.median(z[plane])) if plane.any() else None,
        "nearby_raised_points": int(np.sum(near & (z > top_z + 0.01))),
    }
    if plane.sum() < 15 or plane_sectors < 2:
        return support, "unverified_support"
    support["height"] = top_z - support["surface_z"]
    if kind == "cup":
        # Oblique rays through the opening can terminate on the far inner wall.
        radius = dimensions[0] / 2
        interior = points[(radial < 0.92 * radius) & (z > surface_z + 0.004)
                          & (z < top_z - 0.007)]
        hollow_points = 0
        if camera[2] > top_z:
            fraction = (camera[2] - top_z) / (camera[2] - interior[:, 2])
            at_rim = camera[:2] + fraction[:, None] * (interior[:, :2] - camera[:2])
            hollow_points = int(np.sum(np.linalg.norm(at_rim - center, axis=1) < 0.65 * radius))
        support["cavity_points"] = hollow_points
        if hollow_points < 4:
            return support, "unverified_cavity"
    return support, None


def _color_fraction(colors, reference):
    # Normalize exposure; dark pixels contribute little reliable chromaticity.
    colors = colors.astype(float)
    peak = colors.max(axis=1)
    scaled = colors / np.maximum(peak[:, None], 1)
    delta = np.linalg.norm(scaled - reference / max(reference), axis=1)
    return float(np.mean((peak >= 35) & (delta <= 0.21)))


def cup_handle_direction(points, center_xy, diameter, rim_z, surface_z):
    """Find a compact protrusion outside an observed upright cup rim."""
    points = np.asarray(points, dtype=float)
    offsets = points[..., :2] - np.asarray(center_xy, dtype=float)
    radius = np.linalg.norm(offsets, axis=-1)
    shell = ((radius > .58 * diameter) & (radius < 1.06 * diameter) &
             (points[..., 2] > surface_z + .010) & (points[..., 2] < rim_z - .006))
    if np.count_nonzero(shell) < 20:
        return None
    directions = offsets[shell] / radius[shell, None]
    mean = np.median(directions, axis=0)
    magnitude = np.linalg.norm(mean)
    if magnitude < .80 or np.mean(directions @ (mean/magnitude) > .82) < .72:
        return None
    return mean / magnitude


def fit_cup_rim(points, prior_xy, diameter, top_z, search_radius=.05):
    """Fit the centre of a known-size rim across registered views."""
    from scipy.optimize import least_squares

    prior = np.asarray(prior_xy, dtype=float)
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    dz = abs(points[:, 2] - top_z)
    offsets = points[:, :2] - prior
    near = ((dz < .006) & (np.linalg.norm(offsets, axis=1) < search_radius + diameter/2))
    sample = offsets[near]
    if len(sample) < 55:
        return None
    radius = diameter / 2
    best = None
    for seed in (np.zeros(2), sample.mean(axis=0)):
        residual = lambda center: np.linalg.norm(sample-center, axis=1) - radius
        fit = least_squares(residual, seed, loss="soft_l1", f_scale=.002)
        delta = sample - fit.x
        inliers = abs(np.linalg.norm(delta, axis=1) - radius) < .0038
        support = np.count_nonzero(inliers)
        if (np.linalg.norm(fit.x) <= search_radius and support >= 55
                and support >= .52 * len(sample) and _sectors(delta[inliers]) >= 5):
            if best is None or support > best[0]:
                best = support, np.r_[prior + fit.x, np.median(points[near][inliers, 2])]
    return None if best is None else best[1]
