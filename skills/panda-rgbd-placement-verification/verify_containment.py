"""Verify visible tabletop-to-container placements in fixed public RGB-D frames."""
import numpy as np
from scipy.ndimage import label

from panda_public import cloud


def verify_containment(before, after, stable, *, source_xy, target_xy,
                       source_z, target_z, target_top_z, stable_ns=500_000_000,
                       support_tol=.004, min_change=.007, min_pixels=30,
                       min_clear_fraction=.65, min_iou=.40, max_drift=.010,
                       source_identity=None, target_identity=None):
    """Compare a source ROI and a destination ROI at two post-retreat times.

    ROI predicates receive mount XY arrays. Identity predicates receive a frame
    and the projected mount XYZ array. Scores are per camera and preserve missing
    visibility; inspect other views and the original RGB for identity.
    """
    stamps = [int(frame["stamp_ns"]) for frame in (before, after, stable)]
    if not stamps[0] < stamps[1] < stamps[2] or stamps[2] - stamps[1] < stable_ns:
        raise ValueError("Ordered captures with the requested post-release dwell are required")
    for frame in (after, stable):
        if (frame["depth"].shape != before["depth"].shape or
                any(not np.allclose(frame[key], before[key], atol=1e-5, rtol=0)
                    for key in ("k", "origin", "orient"))):
            raise ValueError("Fixed optical geometry is required")

    baseline = cloud(before)
    z0 = baseline[..., 2]
    source = source_xy(baseline[..., :2]) & (z0 > source_z + min_change)
    if source_identity is not None:
        source &= source_identity(before, baseline)
    source_pixels = int(source.sum())
    stats, additions, centers = [], [], []

    for frame in (after, stable):
        points = cloud(frame)
        z = points[..., 2]
        delta = z - z0
        valid = np.isfinite(z) & np.isfinite(z0)
        source_visible = source & valid & source_xy(points[..., :2])
        cleared = source_visible & (delta < -min_change) & (abs(z - source_z) <= support_tol)
        n_visible, n_cleared = int(source_visible.sum()), int(cleared.sum())
        enough_source = (source_pixels >= min_pixels and n_visible >= min_pixels
                         and n_visible >= min_clear_fraction * source_pixels)
        source_ok = n_cleared >= min_clear_fraction * source_pixels if enough_source else None

        target_visible = (valid & target_xy(points[..., :2])
                          & (z >= target_z - support_tol) & (z <= target_top_z))
        added = target_visible & (z > target_z + support_tol) & (delta > min_change)
        if target_identity is not None:
            added &= target_identity(frame, points)
        components, count = label(added)
        sizes = np.bincount(components[added], minlength=count + 1)
        component = (components == 1 + int(np.argmax(sizes[1:]))) if count else added
        n_added, n_target = int(component.sum()), int(target_visible.sum())
        center = np.median(points[component], axis=0) if n_added >= min_pixels else None
        stats.append(dict(source_cleared=source_ok,
                          destination_added=(n_added >= min_pixels) if n_target >= min_pixels else None,
                          source_visible=n_visible, cleared_pixels=n_cleared, target_visible=n_target,
                          added_pixels=n_added, destination_xyz_m=center.tolist() if center is not None else None,
                          destination_top_m=float(np.quantile(z[component], .95)) if center is not None else None))
        additions.append(component)
        centers.append(center)

    iou = drift = steady = None
    if all(center is not None for center in centers):
        first, second = additions
        iou = float((first & second).sum() / (first | second).sum())
        drift = float(np.linalg.norm(centers[1] - centers[0]))
        steady = iou >= min_iou and drift <= max_drift
    return dict(confirmed=bool(steady and all(s["source_cleared"] and s["destination_added"]
                                             for s in stats)),
                stable=steady, median_drift_m=drift, added_mask_iou=iou,
                source_baseline_pixels=source_pixels, first=stats[0], second=stats[1])
