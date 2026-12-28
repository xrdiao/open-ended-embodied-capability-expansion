"""Contact-constrained inverse dynamics for Unitree G1 motion tracking."""

from pathlib import Path

import mujoco as mj
import numpy as np
from scipy import sparse
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

# OSQP 1.0.4 native module from the May 2025 Linux CPython 3.10 wheel.
from solver import ext_builtin as osqp

ROOT = Path(__file__).resolve().parent
DT = 0.002
CONTROL_STEPS = 2
FEET = ["left_ankle_roll_link", "right_ankle_roll_link"]
SOLE = np.array([0.035, 0, -0.035])
TORQUE_LIMIT = np.array(
    [88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2
)


def optimizer(hessian, gradient, constraints, lower, upper, **settings):
    options = osqp.OSQPSettings()
    osqp.osqp_set_default_settings(options)
    options.verbose = False
    for key, value in settings.items():
        setattr(options, key, value)
    a = sparse.csc_matrix(constraints)
    p = sparse.csc_matrix(hessian)
    return osqp.OSQPSolver(
        osqp.CSC(p), gradient, osqp.CSC(a), lower, upper, *a.shape, options
    )


def quintic(x):
    x = np.clip(x, 0, 1)
    return x**3 * (10 + x * (-15 + 6 * x))


def interpolator(times, values):
    endpoint = np.zeros_like(values[0])
    return CubicSpline(times, values, bc_type=((1, endpoint), (1, endpoint)))


class Motion:
    def __init__(self, model, data, initial):
        with np.load(ROOT / "reference.npz") as reference:
            times = reference["time"]
            positions = reference["xyz"]
            orientations = reference["wxyz"]
            self.body_ids = np.array([model.body(body).id for body in reference["body"]])
        joints = np.load(ROOT / "reference_joints.npy")
        root_rotation = Rotation.from_quat(orientations[:, 0], scalar_first=True)
        self.body_rotation = RotationSpline(times, root_rotation)
        self.body_ids_feet = [model.body(name).id for name in FEET]
        self.motion_end = times[-1]
        self.joints = interpolator(times, joints)

        com = np.empty((len(times), 3))
        for i, (p, r, q) in enumerate(zip(positions[:, 0], orientations[:, 0], joints)):
            data.qpos[:] = np.r_[p, r, q]
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            com[i] = data.subtree_com[1]
        data.qpos[:] = initial[1:37]
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)
        initial_com = data.subtree_com[1].copy()

        foot_indices = [self.body_ids.tolist().index(body) for body in self.body_ids_feet]
        foot_quats = orientations[:, foot_indices].reshape(-1, 4)
        foot_offsets = Rotation.from_quat(foot_quats, scalar_first=True).apply(SOLE)
        feet = positions[:, foot_indices] + foot_offsets.reshape(-1, 2, 3)
        init_feet = (
            data.xpos[self.body_ids_feet]
            + Rotation.from_quat(data.xquat[self.body_ids_feet], scalar_first=True).apply(SOLE)
        )
        support = feet[:, :, 2] < 0.008
        self.swing_intervals = []
        flat_rotations = []
        reference_yaw = root_rotation.as_euler("xyz")[:, 2]
        for side in range(2):
            on_floor = support[:, side]
            lifts = np.flatnonzero(on_floor[:-1] & ~on_floor[1:]) + 1
            landings = np.flatnonzero(~on_floor[:-1] & on_floor[1:]) + 1
            takeoff = lifts[0]
            # The start state has a wider stance. Carry that foot offset until the
            # first lift, then blend to the original landing location in swing.
            initial_foot_offset = init_feet[side, :2] - feet[0, side, :2]
            blend = 1 - quintic((times - times[takeoff]) / 0.38)
            feet[:, side, :2] += blend[:, None] * initial_foot_offset
            self.swing_intervals.append(list(zip(times[lifts], times[landings])))
            foot_yaw = np.zeros_like(times)
            previous = 0
            for start, stop in zip(lifts, landings):
                target = reference_yaw[stop]
                swing_progress = (times - times[start]) / (times[stop] - times[start])
                foot_yaw += (target - previous) * quintic(swing_progress)
                previous = target
            flat_rotations.append(RotationSpline(times, Rotation.from_euler("z", foot_yaw)))
            # Keep support locations fixed and track the original lift profile.
            feet[:, side, 2] += (init_feet[side, 2] - feet[0, side, 2]) * (1 - quintic(times / 0.22))
            feet[:, side, 2] -= 0.001

        self.feet = interpolator(times, feet)
        self.foot_rotations = flat_rotations
        com[:, 2] += (initial_com[2] - com[0, 2]) * (1 - quintic(times / 0.27))
        com[:, :2] = self.plan_com(times, com, feet, support, initial_com)
        self.com = interpolator(times, com)

    @staticmethod
    def plan_com(times, com, feet, support, initial_com):
        """Project the horizontal CoM motion onto feasible ZMP trajectories."""
        n = len(times)
        dt = times[1] - times[0]
        identity = sparse.eye(n, format="csr")
        diff = sparse.diags([-np.ones(n - 1), np.ones(n - 1)], [0, 1], shape=(n - 1, n))
        accel = sparse.diags(
            [np.ones(n - 2), -2 * np.ones(n - 2), np.ones(n - 2)],
            [0, 1, 2], shape=(n - 2, n),
        ) / dt**2
        zmp = identity[1:-1] - sparse.diags(com[1:-1, 2] / 9.81) @ accel
        dzmp = diff.tocsc()[:-2, :-2] @ zmp
        hessian = sparse.triu(identity + 0.85 * (dzmp.T @ dzmp) + 0.002 * (zmp.T @ zmp))
        boundary = identity[[0, 1, n - 2, n - 1]]
        constraint = sparse.vstack([boundary, zmp]).tocsc()
        horizontal_com = []
        for coordinate, margin in enumerate([0.052, 0.014]):
            mid = feet[:, :, coordinate]
            low = np.where(support, mid, np.inf).min(axis=1) - margin
            high = np.where(support, mid, -np.inf).max(axis=1) + margin
            start, finish = initial_com[coordinate], com[-1, coordinate]
            low = np.r_[start, start, finish, finish, low[1:-1]]
            high = np.r_[start, start, finish, finish, high[1:-1]]
            qp = optimizer(hessian, -com[:, coordinate], constraint, low, high,
                           adaptive_rho=True, max_iter=10000, eps_abs=1e-5, eps_rel=1e-5)
            qp.solve()
            if not qp.info.status.startswith("solved"):
                raise RuntimeError(f"CoM plan failed: {qp.info.status}")
            horizontal_com.append(qp.solution.x.copy())
        return np.column_stack(horizontal_com)

    def sample(self, time):
        sample = min(time, self.motion_end)
        foot_load = np.ones(2)
        for side, intervals in enumerate(self.swing_intervals):
            for lift, land in intervals:
                if lift - 0.075 < sample < land + 0.08:
                    foot_load[side] = max(
                        1 - quintic((sample - lift + 0.075) / 0.075),
                        quintic((sample - land) / 0.08),
                    )
                    break
        return sample, foot_load


class WholeBody:
    def __init__(self, initial):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.motion = Motion(self.model, self.data, initial)
        self.mass = self.model.body_mass.sum()
        self.nv = self.model.nv
        self.n = self.nv + 12
        self.mass_matrix = np.empty((self.nv, self.nv))
        self.foot_jac = np.empty((2, 6, self.nv))
        self.foot_jacdot = np.empty_like(self.foot_jac)
        self.com_jac = np.empty((3, self.nv))
        self.last_com_jac = None
        self.joint_gain = np.r_[np.tile([35, 35, 45, 35, 25, 25], 2), [120, 100, 100], np.full(14, 135.0)]
        self.joint_weight = np.r_[np.full(12, .34), [1.4, 1.4, 1.4], np.full(14, 1.8)]
        self.wrench_map = np.zeros((self.nv, 12))
        self.p_rows, self.p_cols = np.triu_indices(self.n)
        perm = np.argsort(self.p_cols, kind="stable")
        self.p_rows, self.p_cols = self.p_rows[perm], self.p_cols[perm]
        self.contact_cones = sparse.block_diag([self.wrench_cone()] * 2).toarray()
        self.limits = np.r_[
            np.zeros(6), -TORQUE_LIMIT, np.tile(np.r_[0.0, np.full(10, -np.inf)], 2)
        ]
        self.upper = np.r_[np.zeros(6), TORQUE_LIMIT, np.zeros(22)]
        self.torque = np.zeros(29)
        self.qp = None
        self.stance = np.ones(2, dtype=bool)
        self.stance_xy = self.motion.feet(0)[:, :2].copy()

    @staticmethod
    def wrench_cone():
        # Bound friction, center of pressure, and yaw moment in terms of Fz.
        cone = np.zeros((11, 6))
        cone[0, 2] = 1
        for j, (coordinate, ratio) in enumerate(zip([0, 1, 3, 4, 5], [.45, .45, .024, .075, .018])):
            cone[2 * j + 1, coordinate] = 1
            cone[2 * j + 2, coordinate] = -1
            cone[2 * j + 1:2 * j + 3, 2] = -ratio
        return cone

    def step(self, state):
        tick = round(state[0] / DT)
        if tick % CONTROL_STEPS == 0:
            self.update(state)
        return self.torque

    def update(self, state):
        model, data, motion = self.model, self.data, self.motion
        time, load = motion.sample(state[0])
        data.qpos[:] = state[1:37]
        data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(model, data)
        mj.mj_fwdVelocity(model, data)
        mj.mj_fullM(model, self.mass_matrix, data.qM)
        bias = data.qfrc_bias - data.qfrc_passive
        mj.mj_jacSubtreeCom(model, data, self.com_jac, 1)
        vel = data.qvel
        if self.last_com_jac is None:
            self.last_com_jac = self.com_jac.copy()
        com_bias = (self.com_jac - self.last_com_jac) @ vel / (DT * CONTROL_STEPS)
        self.last_com_jac[:] = self.com_jac
        com = data.subtree_com[1]
        com_target = motion.com(time, 2) + np.array([110, 110, 150]) * (motion.com(time) - com)
        com_target += np.array([18, 18, 22]) * (motion.com(time, 1) - self.com_jac @ vel)
        com_target -= com_bias

        root_rotation = Rotation.from_quat(state[4:8], scalar_first=True)
        rotation_error = (root_rotation.inv() * motion.body_rotation(time)).as_rotvec()
        root_target = 155 * rotation_error + 20 * (motion.body_rotation(time, 1) - vel[3:6])
        qpos = data.qpos[7:]
        qvel = vel[6:]
        q_target = motion.joints(time, 2) + self.joint_gain * (motion.joints(time) - qpos)
        q_target += 1.7 * np.sqrt(self.joint_gain) * (motion.joints(time, 1) - qvel)
        q_target = np.clip(q_target, -130, 130)

        foot_des = motion.feet(time)
        foot_vel = motion.feet(time, 1)
        foot_acc = motion.feet(time, 2)
        tasks = [np.eye(self.nv)[6:], np.eye(self.nv)[3:6], self.com_jac]
        targets = [q_target, root_target, com_target]
        weights = [self.joint_weight, [15, 15, 10], [30, 30, 34]]
        for side, body in enumerate(motion.body_ids_feet):
            rotation = Rotation.from_quat(data.xquat[body], scalar_first=True)
            pos = data.xpos[body] + rotation.apply(SOLE)
            jac, jacdot = self.foot_jac[side], self.foot_jacdot[side]
            mj.mj_jac(model, data, jac[:3], jac[3:], pos, body)
            mj.mj_jacDot(model, data, jacdot[:3], jacdot[3:], pos, body)
            measured_vel = jac @ vel
            swing = any(lift <= time < land for lift, land in motion.swing_intervals[side])
            if not swing:
                if not self.stance[side]:
                    self.stance_xy[side] = pos[:2].copy()
                foot_des[side, :2] = self.stance_xy[side]
                foot_vel[side, :2] = 0
                foot_acc[side, :2] = 0
            self.stance[side] = not swing
            dpos = foot_des[side] - pos
            drot = (motion.foot_rotations[side](time) * rotation.inv()).as_rotvec()
            angular_vel = rotation.apply(motion.foot_rotations[side](time, 1))
            linear_target = foot_acc[side] + 230 * dpos + 27 * (foot_vel[side] - measured_vel[:3])
            angular_target = 185 * drot + 20 * (angular_vel - measured_vel[3:])
            tasks.append(jac)
            targets.append(np.r_[linear_target, angular_target] - jacdot @ vel)
            weights.append([35, 35, 48, 6, 6, 5] if swing else [240, 240, 300, 35, 35, 23])
            self.wrench_map[:, 6 * side:6 * side + 6] = jac.T * self.mass

        weight = np.concatenate(weights)
        design = np.vstack(tasks) * weight[:, None]
        desired = np.concatenate(targets) * weight
        hessian = np.zeros((self.n, self.n))
        hessian[:self.nv, :self.nv] = design.T @ design + .025 * np.eye(self.nv)
        hessian[self.nv:, self.nv:] = np.diag(np.tile([.10, .10, .025, .20, .20, .08], 2))
        gradient = np.r_[-design.T @ desired, np.zeros(12)]
        # M qdd + bias = joint torque + J.T wrench. The first six rows
        # are unactuated. The remaining rows bound the commanded torques.
        dynamics = np.column_stack([self.mass_matrix, -self.wrench_map])
        constraints = np.vstack([dynamics, np.c_[np.zeros((22, self.nv)), self.contact_cones]])
        self.limits[:6] = -bias[:6]
        self.upper[:6] = -bias[:6]
        self.limits[6:self.nv] = -TORQUE_LIMIT - bias[6:]
        self.upper[6:self.nv] = TORQUE_LIMIT - bias[6:]
        self.upper[self.nv::11] = load * 15.5
        if self.qp is None:
            # Keep a fixed sparsity pattern as the state and contact loads change.
            rows, cols = np.indices(constraints.shape)
            rows, cols = rows.ravel(order="F"), cols.ravel(order="F")
            p = sparse.csc_matrix((hessian[self.p_rows, self.p_cols],
                                   (self.p_rows, self.p_cols)), shape=hessian.shape)
            a = sparse.csc_matrix((constraints.ravel(order="F"), (rows, cols)), shape=constraints.shape)
            self.qp = optimizer(p, gradient, a, self.limits, self.upper,
                                eps_abs=.005, eps_rel=.001, max_iter=280, rho=.1)
        else:
            self.qp.update_data_vec(gradient, self.limits, self.upper)
            self.qp.update_data_mat(
                hessian[self.p_rows, self.p_cols], None, constraints.ravel(order="F"), None
            )
        self.qp.solve()
        value = self.qp.solution.x
        if np.all(np.isfinite(value)) and np.max(np.abs(value)) < 1e4:
            self.torque = np.clip(dynamics[6:] @ value + bias[6:], -TORQUE_LIMIT, TORQUE_LIMIT)
