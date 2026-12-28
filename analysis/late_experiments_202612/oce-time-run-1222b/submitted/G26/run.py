"""Follow the supplied G1 dance with contact-constrained torque control."""
import os
from pathlib import Path
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

from g1 import send, states

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "solver"))
from quadprog import solve_qp

LIMITS = np.array([88, 139, 88, 139, 50, 50] * 2
                  + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
SOLE_CENTER = np.array([.035, 0, -.035])
SOLE_POINTS = np.array([[-.05, .025, -.03], [-.05, -.025, -.03],
                        [.12, .03, -.03], [.12, -.03, -.03]])
FORCE_SCALE = np.array([100, 100, 100, 10, 10, 10])
JOINT_WEIGHT = np.array([.65, .65, .55, .65, .4, .4] * 2
                        + [.8] * 3 + [3.] * 4 + [.7] * 3
                        + [3.] * 4 + [.7] * 3)


def rotation_error(target, observed):
    return Rotation.from_matrix(target @ observed.T).as_rotvec()


def yaw_frame(matrix):
    angle = np.arctan2(matrix[1, 0], matrix[0, 0])
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def wrench_limits():
    # The contact wrench is expressed at the center of the sole.
    rows = []
    for axis, coefficient in [(0, .65), (1, .65), (3, .026), (4, .078), (5, .026)]:
        for sign in [-1, 1]:
            row = np.zeros(6)
            row[2] = coefficient
            row[axis] = sign
            rows.append(row * FORCE_SCALE)
    return np.array(rows)


class Dance:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.future = mj.MjData(self.model)
        self.foot_ids = [self.model.body(f"{side}_ankle_roll_link").id for side in ("left", "right")]
        self.body_ids = [self.model.body(name).id for name in ("pelvis", "torso_link")]
        self.mass = self.model.body_mass.sum()
        self.nv = self.model.nv
        self.mass_matrix = np.empty((self.nv, self.nv))
        self.coriolis = np.empty(self.nv)
        self.ground_contacts = np.zeros(2, dtype=bool)
        self.foot_anchor = np.zeros((2, 3))
        self.anchor_rotation = np.repeat(np.eye(3)[None], 2, axis=0)
        self.last_solution = np.zeros(29)
        self.infeasible = 0

        with np.load(ROOT / "motion.npz") as movement:
            time = movement["time"]
            self.duration = time[-1]
            # The pelvis and legs include the center-of-mass adjustment for the planned supports.
            qpos = movement["q"]
            foot_rot = movement["rotation"]
            foot_xyz = movement["foot"] + foot_rot @ SOLE_CENTER
            self.pose = CubicSpline(time, np.c_[qpos[:, :3], qpos[:, 7:]], bc_type="clamped")
            self.center = CubicSpline(time, movement["com"], bc_type="clamped")
            self.zmp = CubicSpline(time, movement["zmp"])
            self.soles = CubicSpline(time, foot_xyz, bc_type="clamped")
            self.rotations = [RotationSpline(time, Rotation.from_matrix(foot_rot[:, k]))
                              for k in range(2)]
            self.swing_intervals = []
            for foot in movement["swing"].T:
                edges = time[np.flatnonzero(np.diff(np.r_[False, foot, False]))]
                self.swing_intervals.append(edges.reshape(-1, 2))
            orientations = np.empty((len(time), 2, 3, 3))
            for i, pose in enumerate(qpos):
                self.data.qpos[:] = pose
                mj.mj_kinematics(self.model, self.data)
                orientations[i] = self.data.xmat[self.body_ids].reshape(2, 3, 3)
            self.body_rotation = [RotationSpline(time, Rotation.from_matrix(orientations[:, k]))
                                  for k in range(2)]
        self.friction_constraints = wrench_limits()

    def kinematics(self, data):
        mj.mj_kinematics(self.model, data)
        mj.mj_comPos(self.model, data)

    def foot_kinematics(self, data, body):
        xyz = data.xpos[body]
        rotation = data.xmat[body].reshape(3, 3)
        point = xyz + rotation @ SOLE_CENTER
        jacobian = np.empty((6, self.nv))
        mj.mj_jac(self.model, data, jacobian[:3], jacobian[3:], point, body)
        return point, rotation, jacobian

    def update(self, state):
        t = state[0]
        ref_time = min(t, self.duration)
        tracking = t < self.duration
        data = self.data
        data.qpos[:] = state[1:37]
        data.qvel[:] = state[37:72]
        v = data.qvel
        mj.mj_fwdPosition(self.model, data)
        mj.mj_comVel(self.model, data)
        mj.mj_rne(self.model, data, 0, self.coriolis)
        mj.mj_fullM(self.model, self.mass_matrix, data.qM)
        self.coriolis[6:] += (self.model.dof_damping[6:] * v[6:]
                             + self.model.dof_frictionloss[6:] * np.tanh(v[6:] / .3))
        # Differentiate the Jacobians along the observed generalized velocity.
        future = self.future
        future.qpos[:] = data.qpos
        epsilon = 1e-4
        mj.mj_integratePos(self.model, future.qpos, v, epsilon)
        self.kinematics(future)

        target = self.pose(ref_time)
        velocity = self.pose(ref_time, 1) if tracking else np.zeros_like(target)
        acceleration = self.pose(ref_time, 2) if tracking else np.zeros_like(target)
        joint_kp = np.r_[[90] * 12, [120] * 3, [195] * 14]
        # Bring the feet under the body during the initial drop onto the floor.
        if t < .12:
            joint_kp = joint_kp + (1 - min(t / .12, 1)) * 20000
        joint_accel = (acceleration[3:] + joint_kp * (target[3:] - data.qpos[7:])
                       + 1.75 * np.sqrt(joint_kp) * (velocity[3:] - v[6:]))
        tasks = [(np.eye(self.nv)[6:], joint_accel, JOINT_WEIGHT)]
        forces = []
        contact_points = []
        sole_target = self.soles(ref_time)
        sole_v = self.soles(ref_time, 1) if tracking else np.zeros((2, 3))
        sole_a = self.soles(ref_time, 2) if tracking else np.zeros((2, 3))

        height = []
        for side, body in enumerate(self.foot_ids):
            point, rotation, jacobian = self.foot_kinematics(data, body)
            next_jacobian = self.foot_kinematics(future, body)[2]
            drift = ((next_jacobian - jacobian) @ v) / epsilon
            speed = jacobian @ v
            min_height = np.min(SOLE_POINTS @ rotation[2] + data.xpos[body, 2]) - .005
            height.append(min_height)
            intervals = self.swing_intervals[side]
            in_swing = any(start - .012 <= t < end - .055 for start, end in intervals)
            contact = not in_swing and min_height < (.008 if self.ground_contacts[side] else .0030)
            ref_rotation = self.rotations[side](ref_time)
            goal_rotation = ref_rotation.as_matrix()
            if contact:
                if not self.ground_contacts[side]:
                    self.foot_anchor[side] = point
                    self.foot_anchor[side, 2] = 0
                    self.anchor_rotation[side] = yaw_frame(rotation)
                pos_error = self.foot_anchor[side] - point
                angle_error = rotation_error(self.anchor_rotation[side], rotation)
                desired = np.r_[100 * pos_error - 23 * speed[:3],
                                95 * angle_error - 20 * speed[3:]]
                frame = yaw_frame(rotation)
                contact_jacobian = np.r_[frame.T @ jacobian[:3], frame.T @ jacobian[3:]]
                forces.append(contact_jacobian.T * FORCE_SCALE)
                contact_points.append(point.copy())
                weights = np.array([100, 100, 140, 23, 23, 19])
            else:
                swing_target = sole_target[side].copy()
                if not in_swing:
                    swing_target[2] -= .003
                if t < .12:
                    swing_target[2] = max(swing_target[2], 0)
                goal_rate = goal_rotation @ self.rotations[side](ref_time, 1) if tracking else np.zeros(3)
                desired = np.r_[sole_a[side] + 220 * (swing_target - point)
                                + 27 * (sole_v[side] - speed[:3]),
                                115 * rotation_error(goal_rotation, rotation)
                                + 19 * (goal_rate - speed[3:])]
                weights = np.array([44, 44, 59, 12, 12, 10]) if t >= .12 else np.full(6, 2.)
            tasks.append((jacobian, desired - drift, weights))
            self.ground_contacts[side] = contact

        if forces:
            jacobian = np.empty((3, self.nv))
            next_jacobian = np.empty_like(jacobian)
            mj.mj_jacSubtreeCom(self.model, data, jacobian, 1)
            mj.mj_jacSubtreeCom(self.model, future, next_jacobian, 1)
            drift = ((next_jacobian - jacobian) @ v) / epsilon
            com_velocity = self.center(ref_time, 1) if tracking else np.zeros(3)
            com_accel = self.center(ref_time, 2) if tracking else np.zeros(3)
            desired = (com_accel + np.array([95., 95., 95.]) * (self.center(ref_time) - data.subtree_com[1])
                       + np.array([20., 20., 20.]) * (com_velocity - jacobian @ v))
            tasks.append((jacobian, desired - drift, np.array([88., 88., 32.])))
            pel_z = acceleration[2] + 105 * (target[2] - data.qpos[2]) + 19 * (velocity[2] - v[2])
            tasks.append((np.eye(self.nv)[2:3], np.array([pel_z]), np.array([11.])))
            for index, body in enumerate(self.body_ids):
                jacobian = np.empty((3, self.nv))
                next_jacobian = np.empty_like(jacobian)
                mj.mj_jacBody(self.model, data, None, jacobian, body)
                mj.mj_jacBody(self.model, future, None, next_jacobian, body)
                orientation = self.body_rotation[index](ref_time).as_matrix()
                target_rate = orientation @ self.body_rotation[index](ref_time, 1) if tracking else np.zeros(3)
                target_accel = orientation @ self.body_rotation[index](ref_time, 2) if tracking else np.zeros(3)
                desired = (target_accel + 100 * rotation_error(orientation, data.xmat[body].reshape(3, 3))
                           + 18 * (target_rate - jacobian @ v))
                tasks.append((jacobian, desired - ((next_jacobian - jacobian) @ v) / epsilon,
                              np.array([11., 11., 12.]) if index == 0 else np.array([11., 11., 14.])))

        return self.torques(tasks, forces, contact_points, ref_time), height

    def torques(self, tasks, forces, points, ref_time):
        n = len(forces)
        # M qdd + bias = tau + sum(J.T @ wrench). Floating-base tau is zero.
        dynamics = np.column_stack([self.mass_matrix] + [-force for force in forces])
        nvar = dynamics.shape[1]
        matrix = np.vstack([jacobian * weight[:, None] for jacobian, _, weight in tasks])
        goal = np.concatenate([desired * weight for _, desired, weight in tasks])
        hessian = np.eye(nvar) * .001
        hessian[:self.nv, :self.nv] += (matrix.T @ matrix)
        linear = np.zeros(nvar)
        linear[:self.nv] = matrix.T @ goal
        if n:
            force_weights = np.tile([.5, .5, 1.5, .8, .8, .8], n)
            hessian[self.nv:, self.nv:] += np.diag(force_weights)
            fractions = np.ones(n)
            if n == 2:
                direction = points[0][:2] - points[1][:2]
                left = np.clip((self.zmp(ref_time) - points[1][:2]) @ direction
                               / max(direction @ direction, .002), .01, .99)
                fractions = np.array([left, 1 - left])
            linear[self.nv + 2::6] = force_weights[2::6] * self.mass * 9.81 * fractions / 100

        # Impose the sole wrench and motor limits before computing torque.
        wrench_ineq = np.zeros((10 * n, nvar))
        for i in range(n):
            wrench_ineq[10 * i:10 * (i + 1), self.nv + 6 * i:self.nv + 6 * (i + 1)] = (
                self.friction_constraints)
        constraint = np.vstack((dynamics[:6], wrench_ineq, dynamics[6:], -dynamics[6:]))
        bound = np.r_[-self.coriolis[:6], np.zeros(10 * n),
                      -LIMITS - self.coriolis[6:], -LIMITS + self.coriolis[6:]]
        try:
            solution = solve_qp(hessian, linear, np.asfortranarray(constraint.T), bound, meq=6)[0]
            torques = dynamics[6:] @ solution + self.coriolis[6:]
        except ValueError:
            self.infeasible += 1
            torques = self.last_solution
        self.last_solution = np.clip(torques, -LIMITS, LIMITS)
        return self.last_solution


def main():
    dance = Dance()
    with np.load(ROOT / "reference.npz") as reference:
        reference_times = reference["time"]
        reference_xyz = reference["xyz"]
        reference_quat = reference["wxyz"]
        reference_ids = [dance.model.body(name).id for name in reference["body"]]

    reference_frame = 0
    position_error = 0.
    orientation_error = 0.
    peak_tilt = 0.
    min_z = float("inf")
    peak_hold_speed = 0.
    peak_hold_angular_speed = 0.
    hold_both_feet = True

    for step, state in enumerate(states()):
        if step % 2 == 0:
            tau, feet = dance.update(state)
        t = state[0]
        if reference_frame < len(reference_times) and t + 1e-8 >= reference_times[reference_frame]:
            delta = dance.data.xpos[reference_ids] - reference_xyz[reference_frame]
            position_error += np.linalg.norm(delta, axis=1).mean()
            quat_dot = np.sum(dance.data.xquat[reference_ids] * reference_quat[reference_frame], axis=1)
            orientation_error += np.degrees(2 * np.arccos(np.clip(abs(quat_dot), 0, 1))).mean()
            reference_frame += 1

        min_z = min(min_z, state[3])
        tilt = 2 * np.arcsin(np.clip(np.linalg.norm(state[5:7]), 0, 1))
        peak_tilt = max(peak_tilt, tilt)
        speed = np.linalg.norm(state[37:40])
        if t >= dance.duration - 1e-8:
            peak_hold_speed = max(peak_hold_speed, speed)
            peak_hold_angular_speed = max(peak_hold_angular_speed, np.linalg.norm(state[40:43]))
            hold_both_feet &= bool(np.all(dance.ground_contacts))

        if step % 500 == 0:
            print(f"{t:5.2f}s pelvis {state[1:4].round(3)} m, "
                  f"tilt {np.degrees(tilt):.2f} deg, sole clearance {np.round(feet, 3)} m, "
                  f"speed {speed:.4f} m/s", file=sys.stderr)

        if t >= dance.duration + 2. - 1e-8:
            print(f"Finished {t:.2f}s; tracked {reference_frame}/{len(reference_times)} reference frames; "
                  f"mean link errors {1000 * position_error / reference_frame:.1f} mm and "
                  f"{orientation_error / reference_frame:.2f} deg; "
                  f"minimum pelvis height {min_z:.3f} m; "
                  f"peak pelvis tilt {np.degrees(peak_tilt):.2f} deg; "
                  f"infeasible QPs {dance.infeasible}", file=sys.stderr)
            print(f"Standing hold {t - dance.duration:.2f}s; "
                  f"both feet down {hold_both_feet}; peak pelvis speed {peak_hold_speed:.5f} m/s "
                  f"and angular speed {peak_hold_angular_speed:.5f} rad/s", file=sys.stderr)
            break
        send(tau)


if __name__ == "__main__":
    main()
