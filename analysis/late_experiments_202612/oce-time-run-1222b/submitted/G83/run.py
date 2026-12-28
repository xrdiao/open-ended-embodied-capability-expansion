"""Track the supplied G1 choreography with contact-constrained inverse dynamics."""
import os
from pathlib import Path
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from scipy import sparse
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve, solve
from scipy.spatial.transform import Rotation

from g1 import send, states
from qp_backend import ext_builtin as osqp


ROOT = Path(__file__).resolve().parent
LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
SOLE_CORNERS = np.array([[-.05, -.025, -.035], [-.05, .025, -.035],
                         [.12, -.03, -.035], [.12, .03, -.035]])


def smoothstep(x):
    x = np.clip(x, 0., 1.)
    return x * x * (3. - 2. * x)


def heading_matrix(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


class Dance:
    def __init__(self):
        with np.load(ROOT / "dance_targets.npz") as targets:
            t = targets["time"]
            self.time = t
            self.com = CubicSpline(t, targets["com"], bc_type="clamped")
            self.feet = CubicSpline(t, targets["foot"], bc_type="clamped")
            self.yaw = CubicSpline(t, targets["yaw"], bc_type="clamped")
            self.foot_yaw = CubicSpline(t, targets["foot_yaw"], bc_type="clamped")
            self.joint = CubicSpline(t, targets["joint"], bc_type="clamped")
            self.support = targets["availability"]
            self.initial_foot = targets["initial_foot"]
            self.initial_fraction = CubicSpline(t, targets["initial_fraction"], bc_type="clamped")
            self.zmp = CubicSpline(t, targets["zmp"], bc_type="clamped")


class ContactSolver:
    """Warm-started QP over two scaled six-axis ground wrenches."""

    def __init__(self, mass):
        self.scales = mass * np.tile([1., 1., 1., .1, .1, .1], 2)
        self.bound = 1.e20

        # Wrenches are expressed at the sole center in the foot's yaw frame.
        unit = self.scales[:6]
        rows = [np.eye(6)[2]]
        for i, negative, positive in [(0, .56, .56), (1, .56, .56), (3, .026, .026),
                                       (4, .088, .071), (5, .022, .022)]:
            for sign, slope in [(-1., negative), (1., positive)]:
                row = np.zeros(6)
                row[i] = sign * unit[i] / unit[2]
                row[2] = -slope
                rows.append(row)
        self.friction = sparse.block_diag((rows, rows)).toarray()
        self.axis = np.triu_indices(12)
        self.p_rows, self.p_cols = self.axis[0], self.axis[1]
        order = np.lexsort((self.p_rows, self.p_cols))
        self.p_rows, self.p_cols = self.p_rows[order], self.p_cols[order]
        self.lower = np.r_[np.full(22, -self.bound), -.975 * LIMIT]
        self.lower[[0, 11]] = 0.
        self.upper = np.r_[np.zeros(22), .975 * LIMIT]
        self.settings = osqp.OSQPSettings()
        osqp.osqp_set_default_settings(self.settings)
        self.settings.verbose = 0
        self.settings.eps_abs = 1.e-5
        self.settings.eps_rel = 1.e-5
        self.settings.check_termination = 10
        self.settings.max_iter = 240
        self.settings.adaptive_rho_interval = 50
        self.solver = None
        self.failures = 0

    def compute(self, hessian, linear, torque_map, torque_bias, normal_caps):
        bounds = self.upper.copy()
        bounds[[0, 11]] = normal_caps
        bounds[22:] -= torque_bias
        lower = self.lower.copy()
        lower[22:] -= torque_bias
        constraints = np.vstack((self.friction, torque_map))
        p_data = hessian[self.p_rows, self.p_cols]
        if self.solver is None:
            p = sparse.csc_matrix((p_data, (self.p_rows, self.p_cols)), shape=(12, 12))
            n = len(lower)
            indices = np.tile(np.arange(n), 12)
            pointers = np.arange(13) * n
            a = sparse.csc_matrix((constraints.ravel(order="F"), indices, pointers), shape=(n, 12))
            self.solver = osqp.OSQPSolver(osqp.CSC(p), linear, osqp.CSC(a), lower, bounds,
                                          n, 12, self.settings)
        else:
            self.solver.update_data_vec(q=linear, l=lower, u=bounds)
            self.solver.update_data_mat(P_x=p_data, P_i=None, A_x=constraints.ravel(order="F"), A_i=None)
        self.solver.solve()
        w = self.solver.solution.x
        status = self.solver.info.status_val
        if status in (1, 2) or (status == 7 and self.solver.info.prim_res < .035):
            return w

        self.failures += 1
        # Feasible contact wrench if a large transient makes the torque constraints infeasible.
        w = np.zeros(12)
        w[[2, 8]] = np.minimum(normal_caps, 9.81 * normal_caps / max(.1, sum(normal_caps)))
        return w


class Controller:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.dance = Dance()
        self.feet = [self.model.body(f"{side}_ankle_roll_link").id for side in ("left", "right")]
        self.mass = self.model.body_subtreemass[1]
        self.qp = ContactSolver(self.mass)
        self.mass_matrix = np.empty((35, 35))
        self.foot_offset = None
        self.initial_com_offset = np.zeros(3)
        self.joint_weight = np.r_[np.tile([.52, .46, .42, .55, .34, .32], 2),
                                  [1.15, 1.15, 1.15], np.tile([1.13, 1.13, .95, 1.10, .53, .53, .53], 2)]
        self.joint_kp = np.r_[np.full(12, 110.), np.full(3, 140.),
                              np.tile([190., 190., 165., 200., 125., 125., 125.], 2)]
        self.joint_kd = 2. * np.sqrt(self.joint_kp) * .87
        self.base_selector = np.eye(35)[3:6]
        self.joint_selector = np.eye(35)[6:]
        self.wrench_regularization = np.tile([.09, .09, .07, .12, .13, .11], 2)
        self.debug = {}

    def command(self, state):
        t = min(state[0], self.dance.time[-1])
        m, d = self.model, self.data
        v = d.qvel
        d.qpos[:] = state[1:37]
        v[:] = state[37:72]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_fullM(m, self.mass_matrix, d.qM)
        M = self.mass_matrix
        bias = d.qfrc_bias - d.qfrc_passive
        body_r = d.xmat[1].reshape(3, 3)
        foot_positions = d.xpos[self.feet]
        if self.foot_offset is None:
            self.foot_offset = foot_positions[:, :2] - self.dance.initial_foot
            self.initial_com_offset = d.subtree_com[1] - self.dance.com(0.)

        plan_i = min(int(t / .02), len(self.dance.support) - 2)
        frac = (t - self.dance.time[plan_i]) / .02
        support = (1. - frac)*self.dance.support[plan_i] + frac*self.dance.support[plan_i + 1]
        com_jac = M[:3] / self.mass
        com_bias = d.qfrc_bias[:3] / self.mass + m.opt.gravity
        com = d.subtree_com[1]
        com_vel = com_jac @ v
        com_goal = self.dance.com(t) + self.initial_com_offset*(1. - smoothstep(t/.4))
        com_target = (self.dance.com(t, 2)
                      + np.array([66., 75., 150.]) * (com_goal - com)
                      + np.array([16., 17., 22.]) * (self.dance.com(t, 1) - com_vel))
        com_target = np.clip(com_target, [-8., -8., -7.5], [8., 8., 8.])

        base_r = heading_matrix(self.dance.yaw(t))
        base_error = Rotation.from_matrix(body_r.T @ base_r).as_rotvec()
        base_angular = body_r.T @ np.array([0., 0., self.dance.yaw(t, 1)])
        base_target = (np.array([270., 255., 164.]) * base_error
                       + np.array([32., 31., 24.]) * (base_angular - v[3:6]))
        base_target += body_r.T @ np.array([0., 0., self.dance.yaw(t, 2)])

        joint_target = (self.dance.joint(t, 2)
                        + self.joint_kp * (self.dance.joint(t) - d.qpos[7:])
                        + self.joint_kd * (self.dance.joint(t, 1) - v[6:]))
        jacobians = [com_jac, self.base_selector, self.joint_selector]
        targets = [com_target - com_bias, base_target, np.clip(joint_target, -140., 140.)]
        weights = [np.array([12., 15., 10.]), np.array([2.7, 3.0, 2.0]), self.joint_weight]

        foot_goal = self.dance.feet(t)
        foot_goal[:, 2] -= .001
        foot_velocity = self.dance.feet(t, 1)
        foot_acc = self.dance.feet(t, 2)
        foot_goal[:, :2] += self.dance.initial_fraction(t)[:, None]*self.foot_offset
        foot_velocity[:, :2] += self.dance.initial_fraction(t, 1)[:, None]*self.foot_offset
        foot_acc[:, :2] += self.dance.initial_fraction(t, 2)[:, None]*self.foot_offset
        foot_yaw = self.dance.foot_yaw(t)
        foot_yaw_vel = self.dance.foot_yaw(t, 1)
        foot_yaw_acc = self.dance.foot_yaw(t, 2)
        contact_map = np.zeros((35, 12))
        contact_caps = np.zeros(2)
        centers = np.zeros((2, 3))
        heights = np.zeros(2)
        jac_dot = np.empty((6, 35))
        for k, foot in enumerate(self.feet):
            foot_jac = np.empty((6, 35))
            mj.mj_jacBody(m, d, foot_jac[:3], foot_jac[3:], foot)
            mj.mj_jacDot(m, d, jac_dot[:3], jac_dot[3:], foot_positions[k], foot)
            foot_r = d.xmat[foot].reshape(3, 3)
            p_error = foot_goal[k] - foot_positions[k]
            p_error[:2] = np.clip(p_error[:2], -.11, .11)
            r_error = Rotation.from_matrix(heading_matrix(foot_yaw[k]) @ foot_r.T).as_rotvec()
            actual_foot_vel = foot_jac @ v
            foot_ref_vel = np.r_[foot_velocity[k], 0., 0., foot_yaw_vel[k]]
            foot_ref_acc = np.r_[foot_acc[k], 0., 0., foot_yaw_acc[k]]

            # Scheduled contacts also require the measured sole to be close to the floor.
            height = np.min((SOLE_CORNERS @ foot_r.T)[:, 2]) + foot_positions[k, 2]
            heights[k] = height
            close = 1. - smoothstep((height - .004) / .028)
            contact_caps[k] = 19.0 * min(support[k], close)
            stance = support[k] * close

            kp = (1. - stance)*np.array([280., 300., 345., 240., 240., 185.]) + stance*np.array([90., 90., 185., 165., 165., 120.])
            kd = (1. - stance)*np.array([31., 32., 36., 26., 26., 24.]) + stance*np.array([16., 16., 21., 20., 20., 19.])
            goal = foot_ref_acc + kp*np.r_[p_error,r_error] + kd*(foot_ref_vel - actual_foot_vel)
            goal = np.clip(goal, -70., 70.)
            jacobians.append(foot_jac)
            targets.append(goal - jac_dot @ v)
            weights.append((1. - stance)*np.array([7., 9., 10., 1.8, 2.0, 1.7])
                           + stance*np.array([14., 14., 15., 4.5, 4.5, 3.0]))

            heading = heading_matrix(np.arctan2(foot_r[1, 0], foot_r[0, 0]))
            center = foot_positions[k] + heading @ np.array([.025, 0., -.035])
            centers[k] = center
            contact_jac = np.empty((6, 35))
            mj.mj_jac(m, d, contact_jac[:3], contact_jac[3:], center, foot)
            idx = slice(6*k, 6*k+6)
            contact_map[:, idx] = np.c_[contact_jac[:3].T @ heading,
                                         contact_jac[3:].T @ heading] * self.qp.scales[idx]

        # For each possible ground wrench eliminate the unactuated equations of
        # motion analytically. The remaining optimization has only 12 variables.
        weight = np.concatenate(weights)
        A = np.vstack(jacobians) * weight[:, None]
        y = np.concatenate(targets) * weight
        H = A.T @ A
        H.flat[::36] += .025
        E = M[:6] / np.array([self.mass]*3 + [4.5]*3)[:, None]
        dynamics_scaling = np.array([self.mass]*3 + [4.5]*3)
        free_bias = bias[:6] / dynamics_scaling
        force_map = contact_map[:6] / dynamics_scaling[:, None]
        result = cho_solve(cho_factor(H, check_finite=False),
                           np.column_stack((A.T @ y, E.T)), check_finite=False)
        qdd_free, response = result[:, 0], result[:, 1:]
        schur = E @ response
        residual = E @ qdd_free + free_bias
        multipliers = solve(schur, np.column_stack((residual, force_map)),
                            assume_a="pos", check_finite=False)
        accel_bias = qdd_free - response @ multipliers[:, 0]
        accel_map = response @ multipliers[:, 1:]
        torque_bias = M[6:] @ accel_bias + bias[6:]
        torque_map = M[6:] @ accel_map - contact_map[6:]

        qph = force_map.T @ multipliers[:, 1:]
        qph = (qph + qph.T) * .5
        qph.flat[::13] += self.wrench_regularization
        line = -force_map.T @ multipliers[:, 0]

        separation = centers[0, :2] - centers[1, :2]
        left_fraction = np.clip(np.dot(self.dance.zmp(t) - centers[1, :2], separation)
                                / max(.015, separation @ separation), 0., 1.)
        force_z = np.clip(9.81 + com_target[2], 3., 17.)
        line[[2, 8]] -= self.wrench_regularization[[2, 8]]*np.minimum(
            contact_caps, force_z*np.array([left_fraction, 1.-left_fraction]))
        w = self.qp.compute(qph, line, torque_map, torque_bias, contact_caps)
        tau = np.clip(torque_bias + torque_map @ w, -LIMIT, LIMIT)
        self.debug = {"com": com.copy(), "com_goal": com_goal, "feet": foot_positions.copy(),
                      "foot_goal": foot_goal, "contact": contact_caps, "heights": heights,
                      "force": w[[2, 8]] * self.mass, "angle": base_error, "velocity": v.copy()}
        return tau


def main():
    controller = Controller()
    with np.load(ROOT / "reference.npz") as ref:
        times, xyz, wxyz = ref["time"], ref["xyz"], ref["wxyz"]
        body_ids = [controller.model.body(name).id for name in ref["body"]]

    pos_error = []
    rot_error = []
    hold_speed = []
    hold_angular_speed = []
    hold_ankle_height = []
    min_height = np.inf
    sample = 0
    stop_time = controller.dance.time[-1]
    for i, state in enumerate(states()):
        t = state[0]
        if t >= stop_time:
            break
        if i % 2 == 0:
            tau = controller.command(state)
            if sample < len(times) and t + .0001 >= times[sample]:
                pos_error.extend(np.linalg.norm(controller.data.xpos[body_ids] - xyz[sample], axis=1))
                alignment = np.abs(np.sum(controller.data.xquat[body_ids] * wxyz[sample], axis=1))
                rot_error.extend(np.rad2deg(2. * np.arccos(np.clip(alignment, 0., 1.))))
                sample += 1
            if t >= stop_time - .5:
                hold_speed.append(np.linalg.norm(state[37:40]))
                hold_angular_speed.append(np.linalg.norm(state[40:43]))
                hold_ankle_height.extend(controller.data.xpos[controller.feet, 2])
        send(tau)
        min_height = min(min_height, state[3])
        if i % 500 == 0:
            dbg = controller.debug
            print(f"{t:.2f}s pelvis={np.round(state[1:4], 3)} "
                  f"ankles_z={np.round(dbg['feet'][:, 2], 3)} "
                  f"support_N={np.round(dbg['force']).astype(int)}", file=sys.stderr)
    if pos_error:
        print(f"reference frames tracked={sample}/{len(times)}, "
              f"mean link position error={np.mean(pos_error):.4f} m, "
              f"mean link angle error={np.mean(rot_error):.2f} deg", file=sys.stderr)
    if hold_speed:
        print(f"last 0.5 s maximum pelvis speed={max(hold_speed):.4f} m/s, "
              f"maximum pelvis angular speed={np.rad2deg(max(hold_angular_speed)):.3f} deg/s, "
              f"ankle heights={min(hold_ankle_height):.4f} to {max(hold_ankle_height):.4f} m",
              file=sys.stderr)
    print(f"min pelvis height={min_height:.4f} m, solver fallbacks={controller.qp.failures}", file=sys.stderr)


if __name__ == "__main__":
    main()
