"""KISS-ICP adapter for source-stamped instantaneous XYZ point clouds."""
from dataclasses import dataclass

from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
import numpy as np
from scipy.spatial import cKDTree


@dataclass
class Estimate:
    status: str
    pose: np.ndarray | None
    geometry_ratio: float
    points: int
    epoch: int


def translation_observability(xyz):
    """Screen for missing translational constraints before mutating the ICP map."""
    if len(xyz) < 100:
        return 0.
    distances, indices = cKDTree(xyz).query(xyz, k=14)
    offsets = xyz[indices] - xyz[indices].mean(axis=1, keepdims=True)
    covariance = np.einsum("nki,nkj->nij", offsets, offsets) / offsets.shape[1]
    eigenvalues, axes = np.linalg.eigh(covariance)
    planar = ((distances[:, -1] < .85) & (eigenvalues[:, 1] > 8e-5)
              & (eigenvalues[:, 0] < .08*eigenvalues[:, 1])
              & (eigenvalues[:, 1] > .065*eigenvalues[:, 2]))
    normals = axes[planar, :, 0]
    if len(normals) < 45:
        return 0.
    values = np.linalg.eigvalsh(normals.T @ normals)
    return float(values[0]/max(values[-1], 1.))


class OnboardLidar:
    def __init__(self, base_from_lidar=None, *, min_ratio=.03, min_range=.15, max_range=12.,
                 voxel_size=.30, max_gap_ns=700_000_000, max_increment_m=.55):
        if not (0 <= min_range < max_range and voxel_size > 0 and 0 < min_ratio <= 1
                and max_gap_ns > 0 and max_increment_m > 0):
            raise ValueError("Invalid range, voxel, observability, or motion bound")
        self.cfg = KISSConfig(data=dict(min_range=min_range, max_range=max_range, deskew=False),
                              mapping=dict(voxel_size=voxel_size, max_points_per_voxel=20),
                              registration=dict(max_num_iterations=100, max_num_threads=2),
                              adaptive_threshold=dict(initial_threshold=.45, min_motion_th=.025))
        self.base_from_lidar = np.eye(4) if base_from_lidar is None else np.array(base_from_lidar, dtype=float)
        if self.base_from_lidar.shape != (4, 4) or not np.isfinite(self.base_from_lidar).all():
            raise ValueError("Need a finite calibrated base_from_lidar transform")
        rotation = self.base_from_lidar[:3, :3]
        if (not np.allclose(self.base_from_lidar[3], [0., 0., 0., 1.])
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
            raise ValueError("Expected a rigid calibrated lidar extrinsic")
        self.lidar_from_base = np.linalg.inv(self.base_from_lidar)
        self.max_gap_ns = max_gap_ns
        self.max_increment_m = max_increment_m
        self.last_source = None
        self.epoch = 0
        self.min_ratio = min_ratio
        self._reset()

    def _reset(self):
        self.epoch += 1
        self.last_registration = None
        self.registered = 0
        self.core = KissICP(self.cfg)

    def update(self, stamp_ns, xyz):
        xyz = np.asarray(xyz, dtype=np.float64)
        if xyz.ndim != 2 or xyz.shape[1] != 3:
            raise ValueError("PointCloud2 decode must provide XYZ with shape N by 3")
        if self.last_source is not None and stamp_ns <= self.last_source:
            return Estimate("out_of_order", None, 0., 0, self.epoch)
        prior = self.last_registration if self.last_registration is not None else self.last_source
        gap = prior is not None and stamp_ns-prior > self.max_gap_ns
        self.last_source = stamp_ns
        if gap:
            self._reset()
            return Estimate("source_gap_new_epoch_required", None, 0., 0, self.epoch)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        ranges = np.linalg.norm(xyz, axis=1)
        xyz = np.ascontiguousarray(xyz[(ranges >= self.cfg.data.min_range) & (ranges < self.cfg.data.max_range)])
        ratio = translation_observability(xyz)
        if ratio < self.min_ratio:
            return Estimate("geometry_degenerate", None, ratio, len(xyz), self.epoch)
        self.core.register_frame(xyz, np.empty(0))
        pose = self.base_from_lidar @ self.core.last_pose @ self.lidar_from_base
        if not np.isfinite(pose).all() or np.linalg.norm(self.core.last_delta[:3, 3]) > self.max_increment_m:
            self._reset()
            return Estimate("invalid_increment_new_epoch_required", None, ratio, len(xyz), self.epoch)
        self.last_registration = stamp_ns
        self.registered += 1
        return Estimate("anchored" if self.registered == 1 else "registered", pose.copy(), ratio, len(xyz), self.epoch)
