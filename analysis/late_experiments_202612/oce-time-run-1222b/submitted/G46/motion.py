"""Kinematic reconstruction and balance planning for the supplied G1 dance."""

from pathlib import Path

import mujoco
import numpy as np
from scipy import sparse
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from quadratic import QuadraticProgram

ROOT = Path(__file__).resolve().parent
FOOT_NAMES = ("left_ankle_roll_link", "right_ankle_roll_link")
SOLE_HEIGHT = 0.035
SOLE_CENTER = np.array([0.025, 0.0, -SOLE_HEIGHT])
SOLE_CORNERS = np.array([[-0.05, -0.025], [0.12, -0.03],
                         [0.12, 0.03], [-0.05, 0.025]])


def make_model():
    return mujoco.MjModel.from_xml_path(str(ROOT / "g1_model.xml"))


def rotation(quaternion):
    return Rotation.from_quat(quaternion[..., [1, 2, 3, 0]])


class Dance:
    def __init__(self, model):
        with np.load(ROOT / "reference.npz") as reference:
            self.time = reference["time"]
            self.xyz = reference["xyz"]
            self.quat = reference["wxyz"]
            self.body_ids = np.array([model.body(name).id for name in reference["body"]])
            self.foot_indices = [list(reference["body"]).index(name) for name in FOOT_NAMES]
        self.foot_ids = self.body_ids[self.foot_indices]
        self.stance = self.xyz[:, self.foot_indices, 2] <= SOLE_HEIGHT + 0.00001
        self.qpos = self.reconstruct(model)
        self.joints = CubicSpline(self.time, self.qpos[:, 7:], bc_type="clamped")
        self.pelvis = CubicSpline(self.time, self.xyz[:, 0], bc_type="clamped")
        self.heading = CubicSpline(self.time, rotation(self.quat[:, 0]).as_rotvec()[:, 2],
                                   bc_type="clamped")
        self.feet = CubicSpline(self.time, self.xyz[:, self.foot_indices], bc_type="clamped")
        foot_yaw = rotation(self.quat[:, self.foot_indices].reshape(-1, 4)).as_rotvec()[:, 2]
        self.foot_yaw = CubicSpline(self.time, foot_yaw.reshape(-1, 2), bc_type="clamped")
        self.com_points = self.calculate_com(model)
        self.com = CubicSpline(self.time, self.com_points, bc_type="clamped")

    def reconstruct(self, model):
        data = mujoco.MjData(model)
        target = np.empty((len(self.time), model.nq))
        jacp = np.empty((3, model.nv))
        jacr = np.empty_like(jacp)
        jac = np.empty((6 * (len(self.body_ids) - 1), 29))
        lower, upper = model.jnt_range[1:].T
        regularizer = np.eye(model.nv - 6) * 0.00002
        data.qpos[7:] = [
            -0.18, 0, 0, 0.52, -0.34, 0, -0.18, 0, 0, 0.52, -0.34, 0,
            0, 0, 0, 0, 0.52, 0, 1.1, 0, 0, 0, 0, -0.52, 0, 1.1, 0, 0, 0,
        ]
        body_weights = np.full(len(self.body_ids) - 1, 0.25)
        body_weights[[i - 1 for i in self.foot_indices]] = 1.0
        for frame, (xyz, quat) in enumerate(zip(self.xyz, self.quat)):
            data.qpos[:3] = xyz[0]
            data.qpos[3:7] = quat[0]
            goal_rotation = rotation(quat[1:])
            for _ in range(12):
                mujoco.mj_fwdPosition(model, data)
                rotation_error = (goal_rotation * rotation(data.xquat[self.body_ids[1:]]).inv()).as_rotvec()
                position_error = xyz[1:] - data.xpos[self.body_ids[1:]]
                error = np.hstack((position_error, rotation_error * 0.35))
                error = (error * body_weights[:, None]).ravel()
                if np.max(np.abs(error)) < 0.000002:
                    break
                for index, (body, weight) in enumerate(zip(self.body_ids[1:], body_weights)):
                    mujoco.mj_jacBody(model, data, jacp, jacr, body)
                    jac[6 * index:6 * index + 3] = weight * jacp[:, 6:]
                    jac[6 * index + 3:6 * index + 6] = 0.35 * weight * jacr[:, 6:]
                step = np.linalg.solve(jac.T @ jac + regularizer, jac.T @ error)
                data.qpos[7:] = np.clip(data.qpos[7:] + np.clip(step, -0.3, 0.3), lower, upper)
            target[frame] = data.qpos
        return target

    def calculate_com(self, model):
        data = mujoco.MjData(model)
        com = np.empty((len(self.time), 3))
        for index, qpos in enumerate(self.qpos):
            data.qpos[:] = qpos
            mujoco.mj_fwdPosition(model, data)
            com[index] = data.subtree_com[1]
        return gaussian_filter1d(com, 0.6, axis=0, mode="nearest")

    def prepare(self, model, initial_feet):
        """Place feet from the measured initial stance and plan a feasible CoM."""
        time = self.time
        count = len(time)
        dt = time[1] - time[0]
        feet = self.xyz[:, self.foot_indices].copy()
        yaw = self.foot_yaw(time)
        self.swings = []
        for foot in range(2):
            switches = np.flatnonzero(np.diff(self.stance[:, foot]))
            intervals = time[switches.reshape(-1, 2) + [0, 1]]
            self.swings.append(intervals)
            release, arrival = intervals[0]
            phase = np.clip((time - release) / (arrival - release), 0, 1)
            blend = 1 - phase**3 * (10 + phase * (-15 + phase * 6))
            feet[:, foot, :2] += blend[:, None] * (initial_feet[foot, :2] - feet[0, foot, :2])
        self.feet = CubicSpline(time, feet, bc_type="clamped")

        data = mujoco.MjData(model)
        momentum = np.empty((count, 3))
        for index, qpos in enumerate(self.qpos):
            start = max(0, index - 1)
            end = min(count - 1, index + 1)
            mujoco.mj_differentiatePos(model, data.qvel, time[end] - time[start],
                                        self.qpos[start], self.qpos[end])
            data.qpos[:] = qpos
            mujoco.mj_fwdPosition(model, data)
            mujoco.mj_fwdVelocity(model, data)
            mujoco.mj_subtreeVel(model, data)
            momentum[index] = data.subtree_angmom[1]
        moment_rate = gaussian_filter1d(momentum, 1.3, order=1, axis=0) / dt
        vertical_acc = np.clip(self.com(time, 2)[:, 2], -4, 4)
        effective_gravity = 9.81 + vertical_acc
        height_over_g = self.com_points[:, 2] / effective_gravity
        dd = sparse.diags([1, -2, 1], [-1, 0, 1], shape=(count, count), format="lil")
        dd[0, 0], dd[0, 1] = -2, 2
        dd[-1, -2], dd[-1, -1] = 2, -2
        dd = dd.tocsc() / dt**2
        jerk = dd[1:] - dd[:-1]
        response = sparse.eye(count) - sparse.diags(height_over_g) @ dd
        cop_nominal = self.com_points[:, :2] - height_over_g[:, None] * self.com(time, 2)[:, :2]
        cop_nominal += 0.4 * moment_rate[:, [1, 0]] * [-1, 1] / (
            model.body_mass.sum() * effective_gravity[:, None]
        )
        # The foot about to leave or land carries no load during contact transitions.
        support = np.ones((count, 2), dtype=bool)
        for foot, intervals in enumerate(self.swings):
            for release, arrival in intervals:
                support[(time >= release - 0.035) & (time <= arrival + 0.035), foot] = False
        yaw_vectors = np.zeros((count, 2, 3))
        yaw_vectors[:, :, 2] = yaw
        heading = Rotation.from_rotvec(yaw_vectors.reshape(-1, 3)).as_matrix()
        heading = heading.reshape(count, 2, 3, 3)
        centers = np.empty((count, 2))
        plane_rows, plane_cols, plane_values, plane_limit = [], [], [], []
        for index, active in enumerate(support):
            corners = (SOLE_CORNERS @ heading[index, active, :2, :2].transpose(0, 2, 1)
                       + feet[index, active, None, :2])
            hull = ConvexHull(corners.reshape(-1, 2))
            centers[index] = corners.mean(axis=(0, 1))
            for nx, ny, offset in hull.equations:
                row = len(plane_limit)
                plane_rows.extend([row, row])
                plane_cols.extend([index, count + index])
                plane_values.extend([nx, ny])
                plane_limit.append(-offset - 0.018 - np.dot([nx, ny], cop_nominal[index]))
        planes = sparse.csc_matrix((plane_values, (plane_rows, plane_cols)),
                                   shape=(len(plane_limit), 2 * count))
        constraints = planes @ sparse.block_diag((response, response), format="csc")
        cop_weight = np.where(support.sum(axis=1) == 1, 45.0, 0.9)
        cop_cost = sparse.diags(cop_weight)
        smoothness = sparse.eye(count) * 120 + 0.009 * (dd.T @ dd)
        smoothness += (0.000003 / dt**2) * (jerk.T @ jerk)
        hessian = sparse.triu(smoothness + response.T @ cop_cost @ response, format="csc")
        gradient = response.T @ (cop_weight[:, None] * (cop_nominal - centers))
        program = QuadraticProgram(
            sparse.block_diag((hessian, hessian), format="csc"), gradient.T.ravel(),
            constraints, np.full(len(plane_limit), -np.inf), np.array(plane_limit),
            tolerance=0.0001, iterations=4500, polish=True,
        )
        status, solution = program.solve()
        if status not in (1, 2):
            raise RuntimeError(f"CoM planning failed with solver status {status}")
        correction = solution.reshape(2, count).T
        com_target = self.com_points.copy()
        com_target[:, :2] += correction
        cop_target = cop_nominal + response @ correction
        self.com = CubicSpline(time, com_target, bc_type="clamped")
        self.cop = CubicSpline(time, cop_target, bc_type="clamped")
