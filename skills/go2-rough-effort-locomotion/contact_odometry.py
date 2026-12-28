"""Contact-anchored local odometry from public kinematics and synchronized feedback."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


UP = np.array([0., 0., 1.])


@dataclass(frozen=True)
class Odometry:
    timestamp_s: float
    position: np.ndarray
    rotation: np.ndarray
    velocity_world: np.ndarray
    soles_world: np.ndarray
    loaded: np.ndarray
    continued_support_count: int
    max_anchor_disagreement_m: float | None

    @property
    def velocity_body(self):
        return self.rotation.T @ self.velocity_world


class ContactOdometry:
    """Keep one estimator per odometry epoch. Reset when the source clock restarts."""

    def __init__(self, *, force_on_n=9., force_off_n=4., max_gap_s=.10,
                 min_initial_support=2):
        if not 0 <= force_off_n < force_on_n or not 0 < max_gap_s:
            raise ValueError("Invalid contact thresholds or sample gap")
        if min_initial_support < 2:
            raise ValueError("Initialization requires multiple supporting feet")
        self.force_on = force_on_n
        self.force_off = force_off_n
        self.max_gap = max_gap_s
        self.min_initial_support = min_initial_support
        self.last = None
        self.rot = Rotation.identity()
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.anchors = None
        self.loaded = None

    def update(self, timestamp_s, *, feet_body, foot_radii_m, force_n,
               omega_body, accel_body, joint_velocity):
        """Update from one aligned sample; acceleration includes gravity at rest."""
        feet = np.asarray(feet_body, dtype=float)
        if feet.ndim != 2 or feet.shape[1] != 3 or len(feet) < self.min_initial_support:
            raise ValueError("Expected one body-frame xyz row per foot")
        radii = np.asarray(foot_radii_m, dtype=float)
        force = np.asarray(force_n, dtype=float)
        omega = np.asarray(omega_body, dtype=float)
        accel = np.asarray(accel_body, dtype=float)
        joints = np.asarray(joint_velocity, dtype=float)
        if force.shape != (len(feet),) or radii.shape != force.shape or np.any(radii < 0):
            raise ValueError("Force and radius vectors must match the foot order")
        if omega.shape != (3,) or accel.shape != (3,) or joints.ndim != 1:
            raise ValueError("Expected body IMU vectors and a joint-velocity vector")
        if not np.isfinite(timestamp_s) or not all(
            np.isfinite(x).all() for x in (feet, radii, force, omega, accel, joints)
        ):
            raise ValueError("Odometry inputs must be finite")

        stationary = np.linalg.norm(omega) < .35 and np.linalg.norm(joints) < 2.
        accel_norm = np.linalg.norm(accel)
        disagreement = None
        continued_count = 0

        if self.last is None:
            loaded = force > self.force_on
            if not stationary or not 8.5 < accel_norm < 11.2 or loaded.sum() < self.min_initial_support:
                raise ValueError("Initialize from quiet IMU feedback and multiple loaded feet")
            direction = accel / accel_norm
            axis = np.cross(direction, UP)
            angle = np.arctan2(np.linalg.norm(axis), direction @ UP)
            if np.linalg.norm(axis) < 1e-8 and direction @ UP < 0:
                raise ValueError("Initial body orientation must be upright enough to define gravity alignment")
            self.rot = Rotation.from_rotvec(angle * axis / max(1e-8, np.linalg.norm(axis)))
            offsets = self.rot.apply(feet)
            self.position[2] = -np.median((offsets[:, 2] - radii)[loaded])
            self.anchors = self.position + offsets
        else:
            if force.shape != self.loaded.shape:
                raise ValueError("Use a new estimator if the foot order or count changes")
            dt = timestamp_s - self.last
            if not 0 < dt <= self.max_gap:
                raise ValueError("Timestamp must increase within the configured sample gap")

            self.rot = self.rot * Rotation.from_rotvec(omega * dt)
            if stationary and 8.5 < accel_norm < 11.2:
                correction = np.cross(self.rot.apply(accel / accel_norm), UP)
                self.rot = Rotation.from_rotvec(.85 * dt * correction) * self.rot
            offsets = self.rot.apply(feet)
            loaded = np.where(self.loaded, force > self.force_off, force > self.force_on)
            continued = loaded & self.loaded
            continued_count = int(continued.sum())
            prior = self.position.copy()
            if continued_count:
                predictions = self.anchors[continued] - offsets[continued]
                errors = np.linalg.norm(predictions - np.median(predictions, axis=0), axis=1)
                weights = np.clip(force[continued], 10., 75.) / (1. + (errors / .030) ** 2)
                candidate = np.average(predictions, axis=0, weights=weights)
                self.position += np.clip(candidate - self.position, -.10, .10)
                if continued_count >= 2:
                    disagreement = float(np.max(errors))
                    predicted_anchors = self.position + offsets
                    slip = continued & (np.linalg.norm(self.anchors - predicted_anchors, axis=1) > .065)
                    self.anchors[slip] += .3 * (predicted_anchors[slip] - self.anchors[slip])
            else:
                self.position += dt * np.clip(self.velocity, -.8, .8)
            newly_loaded = loaded & ~self.loaded
            self.anchors[newly_loaded] = (self.position + offsets)[newly_loaded]
            raw_velocity = np.clip((self.position - prior) / dt, -3., 3.)
            self.velocity = .66 * self.velocity + .34 * raw_velocity

        self.loaded = loaded
        self.last = timestamp_s
        soles = self.position + offsets - radii[:, None] * UP
        return Odometry(timestamp_s, self.position.copy(), self.rot.as_matrix(),
                        self.velocity.copy(), soles, loaded.copy(), continued_count, disagreement)


class Go2FootKinematics:
    """Model-only FK for a public Go2 MJCF. The caller supplies verified names."""

    def __init__(self, model_path, joint_names, foot_geom_names):
        import mujoco

        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        if self.model.njnt == 0 or self.model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("The public model must have a free root as its first joint")
        joints = [self.model.joint(name).id for name in joint_names]
        if len(joints) != 12 or len(set(joints)) != 12:
            raise ValueError("Specify 12 unique Go2 joint names")
        if any(self.model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE for j in joints):
            raise ValueError("Go2 joint inputs must refer to hinge joints")
        self.addresses = self.model.jnt_qposadr[joints]
        self.geoms = [self.model.geom(name).id for name in foot_geom_names]
        if len(set(self.geoms)) != 4 or len(self.geoms) != 4:
            raise ValueError("Specify four unique foot geoms in force-sensor order")
        if any(self.model.geom_type[g] != mujoco.mjtGeom.mjGEOM_SPHERE for g in self.geoms):
            raise ValueError("Go2 foot adapter expects spherical foot geoms")
        self.radii_m = self.model.geom_size[self.geoms, 0].copy()
        self.data = mujoco.MjData(self.model)

    def feet_body(self, joint_position):
        q = np.asarray(joint_position, dtype=float)
        if q.shape != (12,) or not np.isfinite(q).all():
            raise ValueError("Expected 12 finite joint positions in the configured order")
        self.data.qpos[:7] = [0., 0., 0., 1., 0., 0., 0.]
        self.data.qpos[self.addresses] = q
        self.mj.mj_kinematics(self.model, self.data)
        return self.data.geom_xpos[self.geoms].copy()
