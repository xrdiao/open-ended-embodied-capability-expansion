"""Screen Panda joint paths against boxes fitted to public scene observations."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from panda_public import ROOT


@dataclass(frozen=True)
class BoxObstacle:
    name: str
    center: tuple[float, float, float]
    half_sizes: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


class PandaObstacleClearance:
    """Measure clearance between public Panda collision geoms and scene boxes.

    The scene and hand opening describe one planning snapshot. Account for
    observation and tracking error when inflating boxes and choosing a margin.
    Check support-plane, carried-object and self-clearance separately.
    """

    def __init__(self, geometry, obstacles):
        obstacles = tuple(obstacles)
        spec = mujoco.MjSpec.from_file(str(ROOT / "robot/panda.xml"))
        for obstacle in obstacles:
            spec.worldbody.add_geom(
                name=obstacle.name,
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=obstacle.center,
                size=obstacle.half_sizes,
                quat=obstacle.quaternion_wxyz,
            )
        self.geometry = geometry
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.robot_geoms = [
            index
            for index in range(self.model.ngeom)
            if self.model.geom_group[index] == 3 and self.model.geom_bodyid[index] > 2
        ]
        if len(self.robot_geoms) != len(geometry.vertices):
            raise ValueError("Collision geometry differs from the public Panda model")
        self.geometry_hulls = []
        for geom, vertices in zip(self.robot_geoms, geometry.vertices.values(), strict=True):
            hull = ConvexHull(vertices)
            points = vertices[hull.vertices]
            normals = np.unique(np.round(hull.equations[:, :3], 9), axis=0)
            edges = (vertices[hull.simplices[:, [0, 1, 2]]] -
                     vertices[hull.simplices[:, [1, 2, 0]]]).reshape(-1, 3)
            lengths = np.linalg.norm(edges, axis=1)
            edges = edges[lengths > 1e-9] / lengths[lengths > 1e-9, None]
            leading = np.argmax(np.abs(edges), axis=1)
            edges *= np.sign(edges[np.arange(len(edges)), leading])[:, None]
            edges = np.unique(np.round(edges, 8), axis=0)
            radius = float(np.linalg.norm(points, axis=1).max())
            self.geometry_hulls.append((geom, points, normals, edges, radius))
        self.obstacle_geoms = {
            obstacle.name: self.model.geom(obstacle.name).id for obstacle in obstacles
        }

    def closest(self, q, width, *, ignore=(), distance_limit=0.07):
        """Return the closest distance within the limit and its link/box pair."""
        model = self.model
        data = self.data
        data.qpos[:7] = q
        data.qpos[7:9] = width / 2
        mujoco.mj_kinematics(model, data)

        closest = distance_limit
        pair = None
        for name, obstacle in self.obstacle_geoms.items():
            if name in ignore:
                continue
            for geom in self.robot_geoms:
                distance = mujoco.mj_geomDistance(
                    model, data, geom, obstacle, closest, None
                )
                if distance < closest:
                    closest = distance
                    pair = (model.body(model.geom_bodyid[geom]).name, name)
        return closest, pair

    def require_path_clearance(self, path, width, *, margin=0.01, ignore=()):
        """Check each supplied sample and return the observed minimum clearance."""
        limit = max(0.07, margin)
        distance, pair, sample = min(
            (
                (*self.closest(q, width, ignore=ignore, distance_limit=limit), index)
                for index, q in enumerate(path)
            ),
            key=lambda result: result[0],
        )
        if distance < margin:
            raise ValueError(
                f"Obstacle clearance {distance:.3f} m for {pair} at sample {sample}"
            )
        return distance

    def require_path_separation(self, path, width, *, margin=0.01, ignore=()):
        """Return a lower bound on clearance proven by separating projections.

        Project the public collision mesh vertices and each observed box onto
        the box axes. Where those axes are inconclusive, use the direction from
        the narrow-phase query as one more candidate axis and verify its
        projection gap independently. A rejected sample may still be clear.
        """
        if not np.isfinite(margin) or margin <= 0:
            raise ValueError("A positive separation margin is required")
        if not 0 <= width <= .08:
            raise ValueError("The hand width must be between 0 and 0.08 m")
        model, data = self.model, self.data
        obstacles = [(name, index) for name, index in self.obstacle_geoms.items()
                     if name not in ignore]
        smallest = max(margin, .07)
        witness = np.zeros(6)
        sample = -1
        for sample, q in enumerate(path):
            q = np.asarray(q, dtype=float)
            if q.shape != (7,) or not np.isfinite(q).all():
                raise ValueError(f"Invalid joint sample {sample}: expected seven finite joint positions")
            data.qpos[:7] = q
            data.qpos[7:9] = width / 2
            mujoco.mj_kinematics(model, data)
            for geom, vertices, normals, edges, radius in self.geometry_hulls:
                orient = data.geom_xmat[geom].reshape(3, 3)
                center = data.geom_xpos[geom]
                for name, obstacle in obstacles:
                    box_axes = data.geom_xmat[obstacle].reshape(3, 3)
                    half_sizes = model.geom_size[obstacle]
                    shift = center - data.geom_xpos[obstacle]
                    local_center = shift @ box_axes
                    sphere_gap = float(np.max(np.abs(local_center) - half_sizes)) - radius
                    if sphere_gap >= smallest:
                        continue
                    projected = vertices @ (orient.T @ box_axes) + local_center
                    gaps = np.maximum(projected.min(axis=0) - half_sizes,
                                      -half_sizes - projected.max(axis=0))
                    gap = float(gaps.max())
                    if not np.isfinite(gap):
                        raise ValueError(f"Nonfinite separation evidence at sample {sample}")
                    if gap < margin:
                        relative = vertices @ orient.T + shift
                        witness.fill(0.)
                        distance = mujoco.mj_geomDistance(model, data, geom, obstacle,
                                                          max(.07, margin), witness)
                        axis = witness[3:] - witness[:3]
                        norm = np.linalg.norm(axis)
                        if norm > 1e-9:
                            axis /= norm
                            extent = np.abs(axis @ box_axes) @ half_sizes
                            projected = relative @ axis
                            gap = max(gap, float(projected.min() - extent),
                                      float(-extent - projected.max()))
                    if gap < margin and abs(distance) < 1e-8:
                        # Zero distance can be a missing witness. Seek another separation axis.
                        for axes in (normals @ orient.T,
                                     np.cross((edges @ orient.T)[:, None, :], box_axes.T).reshape(-1, 3)):
                            norms = np.linalg.norm(axes, axis=1)
                            axes = axes[norms > 1e-9] / norms[norms > 1e-9, None]
                            if not len(axes):
                                continue
                            extent = np.abs(axes @ box_axes) @ half_sizes
                            projection = relative @ axes.T
                            gap = max(gap, float(np.maximum(projection.min(axis=0) - extent,
                                                           -extent - projection.max(axis=0)).max()))
                            if gap >= margin:
                                break
                    if gap < margin:
                        body = model.body(model.geom_bodyid[geom]).name
                        raise ValueError(f"Separation below {margin:.3f} m for "
                                         f"{(body, name)} at sample {sample} (bound {gap:.3f} m)")
                    smallest = min(smallest, gap)
        if sample == -1:
            raise ValueError("At least one joint sample is required")
        return smallest
