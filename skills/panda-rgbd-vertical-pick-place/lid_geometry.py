"""Verify a hinged lid from two fixed Panda RGB-D cameras."""
from dataclasses import dataclass

import numpy as np

from panda_public import cloud


@dataclass(frozen=True)
class BoxLid:
    axis: tuple
    front: tuple
    s_inside: tuple
    f_inside: tuple
    rim_z: float
    hinge: tuple
    open_face: tuple  # F = intercept + slope * z

    def project(self, points):
        points = np.asarray(points)
        return points @ self.axis, points @ self.front, points[..., 2]


def contact_path(box, contact, step_m=0.004, stop_deg=3.0):
    """Return a closing arc for a known hinge, in mount XYZ."""
    if step_m <= 0 or stop_deg < 0:
        raise ValueError("Positive step and nonnegative stopping angle required")
    axis, front, hinge = (np.asarray(v) for v in (box.axis, box.front, box.hinge))
    r = np.asarray(contact) - hinge
    offset = axis * (r @ axis)
    r -= offset
    radius = np.linalg.norm(r)
    if radius < 0.025:
        raise ValueError("Contact lies too close to the candidate axis")
    angle = np.arctan2(axis @ np.cross(r, front), r @ front)
    stop = max(0., angle - np.deg2rad(stop_deg))
    total = int(np.ceil(stop * radius / step_m))
    for t in np.linspace(0., stop, total + 1):
        rotated = np.cos(t) * r + np.sin(t) * np.cross(axis, r)
        yield float(t), hinge + offset + rotated, np.cross(axis, rotated) / radius


def _surface(coordinates, box, top_range, tolerance, min_subcell_points):
    s, f, z = coordinates
    a, b = box.s_inside
    c, d = box.f_inside
    window = ((s >= a) & (s < b) & (f >= c) & (f < d) &
              (z >= top_range[0]) & (z <= top_range[1]))
    values = z[window]
    if len(values) < 20:
        return dict(cells=0, top_m=None, tilt_deg=None)
    bins = np.floor((values - top_range[0]) / 0.002).astype(int)
    mode = top_range[0] + (np.argmax(np.bincount(bins)) + 0.5) * 0.002
    select = window & (np.abs(z - mode) <= tolerance)
    ss, ff, zz = s[select], f[select], z[select]
    ix = np.minimum(5, ((ss - a) * 6 / (b - a)).astype(int))
    iy = np.minimum(5, ((ff - c) * 6 / (d - c)).astype(int))
    grid = np.bincount(ix * 6 + iy, minlength=36).reshape(6, 6)
    covered = ((grid >= min_subcell_points).reshape(3, 2, 3, 2)
               .sum(axis=(1, 3)) >= 3)
    design = np.column_stack([ss - (a + b) / 2, ff - (c + d) / 2, np.ones(len(ss))])
    x, _, rank, _ = np.linalg.lstsq(design, zz, rcond=None)
    tilt = np.rad2deg(np.arctan(np.hypot(*x[:2]))) if rank == 3 else np.inf
    return dict(cells=int(covered.sum()), top_m=float(x[2]), tilt_deg=float(tilt))


def verify_closed(box, before, after, stable, top_range, *, min_stable_s=1.,
                  top_tolerance=.007, old_face_tolerance=.007, min_subcell_points=8):
    """Check coverage, horizontality and clearance of the original lid rays.

    Frames are camera dictionaries from PandaNode.snapshot. Measure box-wall
    registration and the front seam separately to confirm seating.
    """
    intercept, slope = box.open_face
    reports = {}
    frames_ok = True
    for name, min_cells in (("overhead", 9), ("oblique", 6)):
        original, first, last = (snap[name] for snap in (before, after, stable))
        frame_times = [int(frame["stamp_ns"]) for frame in (original, first, last)]
        fixed = all(np.allclose(frame[key], original[key], atol=1e-5, rtol=0)
                    for frame in (first, last) for key in ("k", "origin", "orient"))
        frames_ok &= (fixed and frame_times[0] < frame_times[1] and
                      frame_times[2] - frame_times[1] >= min_stable_s * 1e9)
        s, f, z = box.project(cloud(original))
        a, b = box.s_inside
        old = ((s > a) & (s < b) & (z > box.rim_z + .055) &
               (np.abs(f - (intercept + slope * z)) <= old_face_tolerance))
        old_depth = original["depth"][old]
        samples = []
        for frame in (first, last):
            stats = _surface(box.project(cloud(frame)), box, top_range,
                             top_tolerance, min_subcell_points)
            depth = frame["depth"][old]
            stats["old_visible"] = int(old.sum())
            stats["old_clear_fraction"] = float(
                np.mean(np.isfinite(depth) & (depth > old_depth + .012)) if len(depth) else 0.)
            stats["pass"] = (stats["cells"] >= min_cells and
                             stats["tilt_deg"] is not None and stats["tilt_deg"] <= 5. and
                             stats["old_visible"] >= 30 and stats["old_clear_fraction"] >= .65)
            samples.append(stats)
        reports[name] = samples
    tops = [v["top_m"] for samples in reports.values() for v in samples]
    pass_surfaces = all(v["pass"] for samples in reports.values() for v in samples)
    agreement = all(top is not None for top in tops) and max(tops) - min(tops) <= .006
    return dict(verified=bool(frames_ok and pass_surfaces and agreement),
                fixed_cameras_and_fresh=bool(frames_ok), views=reports)
