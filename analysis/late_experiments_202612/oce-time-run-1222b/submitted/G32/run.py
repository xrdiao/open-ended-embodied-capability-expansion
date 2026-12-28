"""Torque-level whole-body tracking for the supplied G1 dance."""
import os
from pathlib import Path
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve, solve_banded
from scipy.spatial.transform import Rotation

import g1

ROOT = Path(__file__).resolve().parent
STANDING_SECONDS = 4.0
COM = slice(29, 32)
PELVIS_YAW = 40
TORQUE_LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2
                        + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
SOLE_CENTER = np.array([.035, 0, -.035])
WRENCH_SCALE = np.array([1., 1., 1., .1, .1, .1])
JOINT_WEIGHTS = np.array([.9, .9, .9, .9, .5, .5] * 2
                         + [5., 7., 5.] + [4., 4., 4., 4., 1.5, 1.5, 1.5] * 2)
JOINT_KP = np.r_[np.full(12, 135.), np.full(17, 270.)]
JOINT_KD = np.r_[np.full(12, 20.), np.full(17, 27.)]
POSTURE_WEIGHTS = np.r_[.3, .3, .3, 8.5, 6.0, 4.0, JOINT_WEIGHTS]


def factor(matrix):
    return cho_factor(matrix, lower=True, check_finite=False)


def solve(factored, rhs):
    return cho_solve(factored, rhs, check_finite=False)


def constrained_minimum(hessian, linear_target, rows, upper):
    """Minimize x'Hx/2 - linear_target'x subject to rows @ x <= upper."""
    inverse_rows = solve(factor(hessian), np.column_stack((linear_target, rows.T)))
    x = inverse_rows[:, 0].copy()
    inverse_rows = inverse_rows[:, 1:]
    # Dual active set, starting at the unconstrained optimum.
    active = []
    multipliers = np.empty(0)
    for _ in range(32):
        violation = rows @ x - upper
        violation[active] = -np.inf
        incoming = int(np.argmax(violation))
        if violation[incoming] < 1e-6:
            return x
        target_row = rows[incoming]
        incoming_multiplier = 0.
        for _ in range(len(x) + 1):
            direction = -inverse_rows[:, incoming]
            if active:
                active_rows = rows[active]
                inverse_active = inverse_rows[:, active]
                try:
                    reduction = solve(factor(active_rows @ inverse_active),
                                      -active_rows @ direction)
                except np.linalg.LinAlgError:
                    return None
                direction = direction + inverse_active @ reduction
                removable = reduction > 1e-10
                steps = np.full(len(active), np.inf)
                steps[removable] = multipliers[removable] / reduction[removable]
                leaving = int(np.argmin(steps))
                dual_step = steps[leaving]
            else:
                dual_step = np.inf
            slope = -target_row @ direction
            primal_step = np.inf
            if slope > 1e-12:
                primal_step = max(0., (target_row @ x - upper[incoming]) / slope)
            step = min(primal_step, dual_step)
            if not np.isfinite(step):
                return None
            x += step * direction
            incoming_multiplier += step
            if active:
                multipliers -= step * reduction
            if primal_step <= dual_step:
                active.append(incoming)
                multipliers = np.append(multipliers, incoming_multiplier)
                break
            active.pop(leaving)
            multipliers = np.delete(multipliers, leaving)
    return None


def local_wrench_limits():
    # Limits on normal force, friction, center of pressure and yaw moment.
    rows = [-np.eye(6)[2], np.eye(6)[2]]
    for axis, width in ((0, .48), (1, .48), (3, .0215), (4, .073), (5, .012)):
        for sign in (-1, 1):
            row = np.eye(6)[axis] * sign
            row[2] = -width
            rows.append(row)
    return np.array(rows) * WRENCH_SCALE


WRENCH_LIMITS = local_wrench_limits()


class Dance:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.advanced = mj.MjData(self.model)
        self.feet = [self.model.body(side + "_ankle_roll_link").id for side in ("left", "right")]
        self.mass = float(self.model.body_mass.sum())
        self.mass_matrix = np.zeros((35, 35))
        self.com_jacobian = np.empty((3, 35))
        self.next_com_jacobian = np.empty((3, 35))
        self.foot_jacobian = np.empty((6, 35))
        self.foot_jacobian_dot = np.empty((6, 35))
        self.contact_jacobian = np.empty((3, 35))

        with np.load(ROOT / "dance_plan.npz") as motion:
            t = motion["time"]
            pelvis_heading = Rotation.from_quat(motion["q"][:, 3:7], scalar_first=True).as_euler("xyz")[:, 2:]
            self.trajectory = CubicSpline(t, np.column_stack((
                motion["q"][:, 7:], motion["com"], motion["foot"].reshape(-1, 6),
                motion["foot_yaw"], pelvis_heading,
            )), bc_type="clamped")
            self.velocity = self.trajectory.derivative()
            self.acceleration = self.velocity.derivative()
            self.times = t
            self.load = motion["load"]
            self.cop = motion["cop"]
            self.foot_reference = motion["foot"]
            self.foot_yaw = motion["foot_yaw"]
        self.balance_shift = None
        self.failed_solves = 0


    def match_initial_contacts(self):
        # The initial stance is wider than the clip. Adjust the pressure path
        # through the planted feet until each foot has made its first step.
        nominal = self.foot_reference[:, :, :2] + .035 * np.stack(
            (np.cos(self.foot_yaw), np.sin(self.foot_yaw)), axis=-1)
        measured = np.array([self.data.xpos[body] + self.data.xmat[body].reshape(3, 3) @ SOLE_CENTER
                             for body in self.feet])[:, :2]
        offset = .72 * (measured - nominal[0])
        temporary = np.ones_like(self.load)
        for i in range(2):
            end = np.flatnonzero(self.load[:, i] < .8)[0]
            temporary[end:, i] = self.load[end:, i]
            temporary[np.flatnonzero(self.load[:, i] < .02)[0]:, i] = 0.
        line = nominal[:, 0] - nominal[:, 1]
        ratio = np.clip(np.sum((self.cop - nominal[:, 1]) * line, axis=1)
                        / np.sum(line * line, axis=1), 0., 1.)
        pressure_shift = (ratio[:, None] * temporary[:, 0:1] * offset[0]
                          + (1 - ratio[:, None]) * temporary[:, 1:2] * offset[1])
        # Invert the linear inverted-pendulum relation with zero endpoint speed.
        dt = self.times[1] - self.times[0]
        a = .70 / (9.81 * dt**2)
        matrix = np.broadcast_to(np.array([-a, 1 + 2*a, -a])[:, None],
                                 (3, len(self.times))).copy()
        matrix[1, [0, -1]] = 1 + a
        shift = solve_banded((1, 1), matrix, pressure_shift)
        self.balance_shift = CubicSpline(self.times, shift, bc_type="clamped")

    def target(self, time):
        t = min(time, self.times[-1])
        pose = self.trajectory(t)
        velocity = self.velocity(t)
        acceleration = self.acceleration(t) if time < self.times[-1] else np.zeros_like(pose)
        if self.balance_shift is not None:
            pose[29:31] += self.balance_shift(t)
            velocity[29:31] += self.balance_shift(t, 1)
            if time < self.times[-1]:
                acceleration[29:31] += self.balance_shift(t, 2)
        return pose, velocity, acceleration

    def command(self, state):
        m, d = self.model, self.data
        t = state[0]
        d.qpos[:] = state[1:37]
        d.qvel[:] = state[37:72]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        if self.balance_shift is None:
            self.match_initial_contacts()
        pose, speed, accel = self.target(t)
        mj.mj_fullM(m, self.mass_matrix, d.qM)

        jac = self.com_jacobian
        mj.mj_jacSubtreeCom(m, d, jac, 1)
        # Directional derivative of the CoM Jacobian along the current velocity.
        dt = 1e-4
        self.advanced.qpos[:] = d.qpos
        mj.mj_integratePos(m, self.advanced.qpos, d.qvel, dt)
        mj.mj_kinematics(m, self.advanced)
        mj.mj_comPos(m, self.advanced)
        mj.mj_jacSubtreeCom(m, self.advanced, self.next_com_jacobian, 1)
        com_bias = ((self.next_com_jacobian - jac) @ d.qvel) / dt
        com_error = pose[COM] - d.subtree_com[1]
        com_acceleration = accel[COM] + np.array([75, 108, 125]) * com_error
        com_acceleration += np.array([16, 20, 19]) * (speed[COM] - jac @ d.qvel)
        com_acceleration = np.clip(com_acceleration, [-9, -9, -10], [9, 9, 10]) - com_bias

        joint_acceleration = accel[:29] + JOINT_KP * (pose[:29] - d.qpos[7:])
        joint_acceleration += JOINT_KD * (speed[:29] - d.qvel[6:])
        pelvis = d.xmat[1].reshape(3, 3)
        pelvis_yaw = pose[PELVIS_YAW]
        desired_pelvis = Rotation.from_rotvec([0, 0, pelvis_yaw]).as_matrix()
        pelvis_error = Rotation.from_matrix(pelvis.T @ desired_pelvis).as_rotvec()
        pelvis_velocity = pelvis.T @ np.array([0, 0, speed[PELVIS_YAW]])
        pelvis_acceleration = pelvis.T @ np.array([0, 0, accel[PELVIS_YAW]])
        pelvis_acceleration += 150 * pelvis_error + 23 * (pelvis_velocity - d.qvel[3:6])
        posture_acceleration = np.r_[np.zeros(3), pelvis_acceleration, joint_acceleration]
        com_weights = np.array([78., 66., 52.])
        tasks = [np.diag(POSTURE_WEIGHTS), com_weights[:, None] * jac]
        targets = [POSTURE_WEIGHTS * posture_acceleration, com_weights * com_acceleration]

        load = np.array([np.interp(t, self.times, self.load[:, i]) for i in range(2)])
        wrench_map = []
        wrench_caps = []
        for i, body in enumerate(self.feet):
            pos = d.xpos[body]
            rotation = d.xmat[body].reshape(3, 3)
            sl = slice(32 + 3*i, 35 + 3*i)
            desired_yaw = pose[38+i]
            foot_rotation = Rotation.from_rotvec([0, 0, desired_yaw]).as_matrix()
            angle_error = Rotation.from_matrix(foot_rotation @ rotation.T).as_rotvec()
            jac = self.foot_jacobian
            jac_dot = self.foot_jacobian_dot
            mj.mj_jacBody(m, d, jac[:3], jac[3:], body)
            mj.mj_jacDot(m, d, jac_dot[:3], jac_dot[3:], pos, body)
            body_speed = jac @ d.qvel
            position_goal = pose[sl]
            foot_acceleration = np.r_[accel[sl], 0., 0., accel[38+i]]
            foot_acceleration += np.r_[
                np.array([260, 260, 390]) * (position_goal - pos),
                320 * angle_error,
            ]
            foot_acceleration += np.r_[
                np.array([29, 29, 35]) * (speed[sl] - body_speed[:3]),
                30 * (np.array([0, 0, speed[38+i]]) - body_speed[3:]),
            ]
            sole = pos + rotation @ SOLE_CENTER
            is_planted = (position_goal[2] < .036 and sole[2] < .007
                          and load[i] > .65)
            weights = np.array([30., 30., 40., 5.5, 5.5, 4.5])
            if is_planted:
                foot_acceleration[:] = 0.
                weights = np.array([500., 500., 650., 150., 150., 120.])
            tasks.append(weights[:, None] * jac.copy())
            targets.append(weights * (foot_acceleration - jac_dot @ d.qvel))

            # Limit modeled force on a foot that is being unloaded or still airborne.
            ground_factor = np.clip((.019 - sole[2]) / .015, 0., 1.)
            cap = 1.65 * self.mass * 9.81 * load[i] * ground_factor
            if cap > .15:
                mj.mj_jac(m, d, self.contact_jacobian, None, sole, body)
                # Express the wrench in flat, foot-heading coordinates.
                local_jac = np.vstack((foot_rotation.T @ self.contact_jacobian,
                                       foot_rotation.T @ jac[3:]))
                wrench_map.append(local_jac.T * WRENCH_SCALE)
                wrench_caps.append(cap)

        return self.inverse_dynamics(np.vstack(tasks), np.concatenate(targets),
                                     wrench_map, wrench_caps)

    def inverse_dynamics(self, tasks, targets, wrench_map, wrench_caps):
        # Solve the acceleration least squares problem subject to the six
        # unactuated equations of motion. Eliminating acceleration leaves a
        # small quadratic program in the active contact wrenches.
        task_cost = factor(tasks.T @ tasks)
        floating_mass = self.mass_matrix[:6]
        columns = solve(task_cost, np.column_stack((tasks.T @ targets, floating_mass.T)))
        free_acceleration = columns[:, 0]
        correction = columns[:, 1:]
        root_cost = factor(floating_mass @ correction)
        bias = self.data.qfrc_bias - self.data.qfrc_passive
        residual = bias[:6] + floating_mass @ free_acceleration
        root_solution = solve(root_cost, residual)
        qdd_unloaded = free_acceleration - correction @ root_solution
        torque = (self.mass_matrix @ qdd_unloaded + bias)[6:]
        if wrench_map:
            mapping = np.hstack(wrench_map)
            root_per_wrench = solve(root_cost, mapping[:6])
            acc_per_wrench = correction @ root_per_wrench
            torque_per_wrench = (self.mass_matrix @ acc_per_wrench - mapping)[6:]
            # Regularize loading and actuation in addition to motion tracking.
            cost = mapping[:6].T @ root_per_wrench
            for j in range(mapping.shape[1]):
                cost[j, j] += .003 if j % 6 == 2 else .025
            cost += .015 * (torque_per_wrench.T @ torque_per_wrench)
            linear_term = mapping[:6].T @ root_solution - .015 * torque_per_wrench.T @ torque
            bounds = np.zeros((len(wrench_map) * len(WRENCH_LIMITS), 6 * len(wrench_map)))
            upper = np.zeros(len(bounds))
            for i, cap in enumerate(wrench_caps):
                j = i * len(WRENCH_LIMITS)
                bounds[j:j+len(WRENCH_LIMITS), i*6:(i+1)*6] = WRENCH_LIMITS
                upper[j + 1] = cap
            limit_rows = np.vstack((bounds, torque_per_wrench, -torque_per_wrench))
            limit_upper = np.r_[upper, TORQUE_LIMIT - torque, TORQUE_LIMIT + torque]
            wrench = constrained_minimum(cost, linear_term, limit_rows, limit_upper)
            if wrench is None:
                self.failed_solves += 1
                wrench = constrained_minimum(cost, linear_term, bounds, upper)
            if wrench is not None:
                torque += torque_per_wrench @ wrench
        return np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT)


def main():
    dance = Dance()
    duration = dance.times[-1]
    stop_time = duration + STANDING_SECONDS
    with np.load(ROOT / "reference.npz") as reference:
        bodies = [dance.model.body(name).id for name in reference["body"]]
        ref_time = reference["time"]
        ref_positions = reference["xyz"]
        quaternions = reference["wxyz"].reshape(-1, 4)
    ref_rot = Rotation.from_quat(quaternions, scalar_first=True).as_matrix()
    ref_rot = ref_rot.reshape(-1, len(bodies), 3, 3)

    command = np.zeros(29)
    errors = []
    angles = []
    settle = []
    for step, state in enumerate(g1.states()):
        t = state[0]
        if step % 2 == 0:
            command = dance.command(state)
        if step % 10 == 0:
            if t <= duration + 1e-9:
                k = min(round(t / (ref_time[1] - ref_time[0])), len(ref_positions) - 1)
                errors.append(np.linalg.norm(dance.data.xpos[bodies] - ref_positions[k], axis=1))
                measured = dance.data.xmat[bodies].reshape(-1, 3, 3)
                delta = Rotation.from_matrix(ref_rot[k] @ measured.transpose(0, 2, 1))
                angles.append(np.rad2deg(delta.magnitude()))
            if t >= stop_time - 1.0:
                tilt = Rotation.from_quat(state[4:8], scalar_first=True).as_matrix()[2, 2]
                settle.append([np.linalg.norm(state[37:40]), np.linalg.norm(state[40:43]),
                               np.max(np.abs(state[43:72])), state[3],
                               np.rad2deg(np.arccos(np.clip(tilt, -1., 1.)))])
        g1.send(command)
        if t + 1e-9 >= stop_time:
            break

    if errors:
        print(f"Reference mean body position error {np.mean(errors):.4f} m, "
              f"mean orientation error {np.mean(angles):.2f} deg", file=sys.stderr)
    if settle:
        linear, angular, joint, height, tilt = np.max(settle, axis=0)
        print(f"Final second: maximum pelvis speed {linear:.5f} m/s, angular speed "
              f"{angular:.5f} rad/s, tilt {tilt:.2f} deg, joint speed {joint:.5f} rad/s, "
              f"pelvis height {np.min(settle, axis=0)[3]:.4f}–{height:.4f} m", file=sys.stderr)
    print(f"Wrench solver fallback count {dance.failed_solves}", file=sys.stderr)

if __name__ == "__main__":
    main()
