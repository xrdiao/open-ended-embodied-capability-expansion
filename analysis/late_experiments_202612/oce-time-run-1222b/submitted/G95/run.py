"""Torque controller for the G1 dance and its final standing pose."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy import sparse
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve
from scipy.ndimage import gaussian_filter1d
from scipy.sparse.linalg import splu
from scipy.spatial.transform import Rotation, RotationSpline

from g1 import send, states
from reference_pose import fit_reference


HERE = Path(__file__).resolve().parent
RESET_SETTLE_SECONDS = 0.12
HOLD_SECONDS = 4.0
SOLE = np.array([0.035, 0.0, -0.035])
FOOT_CORNERS = np.array([
    [-0.05, -0.025, -0.030],
    [-0.05, 0.025, -0.030],
    [0.12, -0.030, -0.030],
    [0.12, 0.030, -0.030],
])
CORNER_RADIUS = 0.005
FEET = ("left_ankle_roll_link", "right_ankle_roll_link")
NV = 35
WRENCH_SCALE = np.array([150, 150, 300, 10, 20, 10])
# The center of the sole is 8.5 cm from the heel and toe contact points.
COP_X = 0.071
COP_Y = 0.023
# Bounds are in the frame of the sole, with the z axis normal to the floor.
WRENCH_BOUNDS = np.array([
    [0, 0, -1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [1, 0, -.52, 0, 0, 0],
    [-1, 0, -.52, 0, 0, 0],
    [0, 1, -.52, 0, 0, 0],
    [0, -1, -.52, 0, 0, 0],
    [0, 0, -COP_Y, 1, 0, 0],
    [0, 0, -COP_Y, -1, 0, 0],
    [0, 0, -COP_X, 0, 1, 0],
    [0, 0, -COP_X, 0, -1, 0],
    [0, 0, -.026, 0, 0, 1],
    [0, 0, -.026, 0, 0, -1],
])


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def preview_com(time, nominal, cam, foot_centers, support, initial_com, vertical_com):
    """Fit the reference CoM subject to support bounds on its zero-moment point."""
    n = len(time)
    dt = time[1] - time[0]
    second = sparse.diags((1, -2, 1), (-1, 0, 1), shape=(n, n), format="lil") / dt**2
    second[0, :] = 0
    second[-1, :] = 0
    second = second.tocsr()
    vertical_acc = np.clip(second @ vertical_com, -2.5, 2.5)
    g_eff = 9.81 + vertical_acc
    zmp_map = sparse.eye(n) - sparse.diags(vertical_com / g_eff) @ second
    directional_cam = np.column_stack((-cam[:, 1], cam[:, 0])) / g_eff[:, None]
    center_l, center_r = foot_centers.transpose(1, 0, 2)

    # Shrink the available area toward the loaded foot as the other one lifts.
    difference = center_l - center_r
    fractions_l = np.column_stack((1 - support[:, 1], support[:, 0]))
    interpolated = center_r[:, None, :] + fractions_l[:, :, None] * difference[:, None, :]
    lower = interpolated.min(axis=1) - [0.052, 0.014] - directional_cam
    upper = interpolated.max(axis=1) + [0.052, 0.014] - directional_cam

    delta = sparse.diags((-1, 1), (0, 1), shape=(n - 1, n), format="csr")
    zmp_delta = delta @ zmp_map
    fitting = np.ones(n)
    fitting[:10] = 4.0
    fitting[-15:] = 4.0
    target = nominal.copy()
    weight = np.exp(-time / .18)[:, None]
    target += weight * (initial_com - nominal[0])
    rho = 1.0
    lhs = (
        sparse.diags(fitting)
        + .014 * (second.T @ second) * dt**2
        + 4.0 * (zmp_delta.T @ zmp_delta)
        + rho * (zmp_map.T @ zmp_map)
    )
    factor = splu(lhs.tocsc())
    rhs = fitting[:, None] * target - 4.0 * (zmp_delta.T @ (delta @ directional_cam))
    projected = np.clip(zmp_map @ target, lower, upper)
    dual = np.zeros_like(projected)
    for _ in range(550):
        fitted = factor.solve(rhs + rho * (zmp_map.T @ (projected - dual)))
        zmp = zmp_map @ fitted
        relaxed = 1.55 * zmp - .55 * projected
        projected = np.clip(relaxed + dual, lower, upper)
        dual += relaxed - projected
    return fitted, projected + directional_cam


class Dance:
    def __init__(self, model, data, ref, qpos):
        time = ref["time"]
        xyz = ref["xyz"]
        rotation = Rotation.from_quat(ref["wxyz"].reshape(-1, 4), scalar_first=True)
        body_ids = [model.body(name).id for name in FEET]
        ref_feet = [np.flatnonzero(ref["body"] == name)[0] for name in FEET]
        ref_rotation = rotation.as_matrix().reshape(len(time), -1, 3, 3)

        self.end_time = time[-1]
        self.joints = CubicSpline(time, qpos[:, 7:], bc_type="clamped")
        self.pelvis_rotation = RotationSpline(
            time, Rotation.from_matrix(ref_rotation[:, 0])
        )
        self.feet_rotation = [
            RotationSpline(time, Rotation.from_matrix(ref_rotation[:, j]))
            for j in ref_feet
        ]
        foot_positions = xyz[:, ref_feet].copy()
        initial_com = data.subtree_com[1].copy()
        availability = np.ones((len(time), 2))
        desired_load = np.ones((len(time), 2))
        for j, bot_id in enumerate(body_ids):
            swing = foot_positions[:, j, 2] > .0355
            switches = np.diff(np.r_[False, swing, False].astype(int))
            for swing_start, swing_end in zip(time[switches[:-1] == 1], time[switches[:-1] == -1]):
                enter = smoothstep((time - (swing_start - .055)) / .048)
                leave = smoothstep((swing_end + .040 - time) / .060)
                availability[:, j] *= 1.0 - enter * leave
                enter = smoothstep((time - (swing_start - .090)) / .075)
                leave = smoothstep((swing_end + .075 - time) / .095)
                desired_load[:, j] *= 1.0 - enter * leave

            swing_indices = np.flatnonzero(swing)
            if len(swing_indices):
                start = swing_indices[0]
                stop = start + np.flatnonzero(~swing[start:])[0]
                correction = data.xpos[bot_id, :2] - foot_positions[0, j, :2]
                transition = 1.0 - smoothstep((time - time[start]) / (time[stop] - time[start]))
                foot_positions[:, j, :2] += transition[:, None] * correction

        # A slight preload on the floor keeps the stance-foot target inside the contact layer.
        foot_positions[:, :, 2] -= .0007
        self.feet = CubicSpline(time, foot_positions, bc_type="clamped")
        self.availability = CubicSpline(time, availability, bc_type="clamped")

        scratch = mj.MjData(model)
        mass = model.body_subtreemass[1]
        reference_com = np.empty((len(time), 3))
        angular_momentum = np.empty_like(reference_com)
        momentum_matrix = np.zeros((3, NV))
        for i, pose in enumerate(qpos):
            scratch.qpos[:] = pose
            lo, hi = max(0, i - 1), min(i + 1, len(time) - 1)
            mj.mj_differentiatePos(model, scratch.qvel, time[hi] - time[lo], qpos[lo], qpos[hi])
            mj.mj_kinematics(model, scratch)
            mj.mj_comPos(model, scratch)
            mj.mj_angmomMat(model, scratch, momentum_matrix, 1)
            reference_com[i] = scratch.subtree_com[1]
            angular_momentum[i] = momentum_matrix @ scratch.qvel
        cam_rate = gaussian_filter1d(angular_momentum, 1.8, axis=0, order=1)
        cam_rate /= (time[1] - time[0]) * mass
        smooth_z = gaussian_filter1d(reference_com[:, 2], 1.7)
        foot_centers = foot_positions + ref_rotation[:, ref_feet] @ SOLE
        xy, zmp = preview_com(time, reference_com[:, :2], cam_rate,
                              foot_centers[:, :, :2], desired_load, initial_com[:2], smooth_z)
        self.com = CubicSpline(time, np.column_stack((xy, smooth_z)), bc_type="clamped")
        self.zmp = CubicSpline(time, zmp, bc_type="clamped")

    def time(self, t):
        return np.clip(t, 0.0, self.end_time)


def project_wrenches(hessian, rhs, equality, target, inequalities, bounds):
    """Minimize a quadratic with the floating-base dynamics and contact inequalities."""
    factor = cho_factor(hessian, check_finite=False)
    solutions = cho_solve(factor, np.column_stack((rhs, equality.T, inequalities.T)), check_finite=False)
    w = solutions[:, 0]
    eq_response = solutions[:, 1:7]
    response = solutions[:, 7:]
    eq_factor = cho_factor(equality @ eq_response, check_finite=False)
    w += eq_response @ cho_solve(eq_factor, target - equality @ w, check_finite=False)
    response -= eq_response @ cho_solve(eq_factor, equality @ response, check_finite=False)

    gram = inequalities @ response
    violation = inequalities @ w - bounds
    # A small, warm-start-free dual active set enforces the force and CoP limits.
    normalizer = np.sqrt(np.maximum(gram.diagonal(), 1e-10))
    gram = gram / normalizer[:, None] / normalizer[None, :]
    violation /= normalizer
    active = []
    multipliers = np.empty(0)
    for _ in range(40):
        gaps = violation - gram[:, active] @ multipliers
        gaps[active] = -np.inf
        candidate = int(np.argmax(gaps))
        if gaps[candidate] <= 1e-5:
            break
        active.append(candidate)
        while active:
            system = gram[np.ix_(active, active)] + np.eye(len(active)) * 1e-9
            multipliers = np.linalg.solve(system, violation[active])
            least = int(np.argmin(multipliers))
            if multipliers[least] >= -1e-7:
                break
            active.pop(least)
        if not active:
            multipliers = np.empty(0)
    return w - response[:, active] @ (multipliers / normalizer[active])


class Controller:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(HERE / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.foot_ids = [self.model.body(name).id for name in FEET]
        self.mass = self.model.body_subtreemass[1]
        self.mass_matrix = np.zeros((NV, NV))
        self.jac = np.zeros((2, 6, NV))
        self.jac_dot = np.zeros_like(self.jac)
        self.wrench_jac = np.zeros((2, 3, NV))
        self.com_jac = np.zeros((3, NV))
        self.next_pos = mj.MjData(self.model)
        self.next_com_jac = np.zeros_like(self.com_jac)
        self.dance = None
        with np.load(HERE / "reference.npz") as archive:
            self.reference = {name: archive[name] for name in archive.files}
        ref = self.reference
        self.reference_joints = fit_reference(
            self.model, ref["time"], ref["body"], ref["xyz"], ref["wxyz"]
        )
        self.reset_target = self.reference_joints[0, 7:]

    def settle_from_reset(self):
        """Bring the feet inward while dropping onto the first dance pose."""
        d = self.data
        kp = np.array([155, 500, 110, 155, 75, 90] * 2 + [120] * 3
                      + [70, 70, 60, 70, 20, 20, 20] * 2)
        kd = np.array([9, 10, 6, 8, 4, 5] * 2 + [6] * 3
                      + [5, 5, 4, 4, 1, 1, 1] * 2)
        feedforward = d.qfrc_bias[6:].copy()
        for jacobian, foot in zip(self.wrench_jac, self.foot_ids):
            if d.xpos[foot, 2] < .041:
                sole = d.xpos[foot] + d.xmat[foot].reshape(3, 3) @ SOLE
                mj.mj_jac(self.model, d, jacobian, None, sole, foot)
                feedforward -= .5 * self.mass * 9.81 * jacobian[2, 6:]
        torque = feedforward + kp * (self.reset_target - d.qpos[7:]) - kd * d.qvel[6:]
        return np.clip(torque, *self.model.actuator_ctrlrange.T)

    def update(self, state):
        m, d = self.model, self.data
        d.qpos[:] = state[1:37]
        d.qvel[:] = state[37:72]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        if self.dance is None:
            if state[0] < RESET_SETTLE_SECONDS:
                return self.settle_from_reset()
            self.dance = Dance(m, d, self.reference, self.reference_joints)
        motion = self.dance
        t = motion.time(state[0])
        moving = t < motion.end_time
        mj.mj_fullM(m, self.mass_matrix, d.qM)
        bias = d.qfrc_bias - d.qfrc_passive
        vel = d.qvel
        com = d.subtree_com[1]
        mj.mj_jacSubtreeCom(m, d, self.com_jac, 1)
        com_vel = self.com_jac @ vel
        # Directional difference of the CoM Jacobian along the measured velocity.
        self.next_pos.qpos[:] = d.qpos
        mj.mj_integratePos(m, self.next_pos.qpos, vel, 1e-4)
        mj.mj_kinematics(m, self.next_pos)
        mj.mj_comPos(m, self.next_pos)
        mj.mj_jacSubtreeCom(m, self.next_pos, self.next_com_jac, 1)
        com_bias = (self.next_com_jac - self.com_jac) @ vel * 1e4

        a_com = moving * motion.com(t, 2) + [49, 49, 95] * (motion.com(t) - com)
        a_com += [13, 13, 17] * (motion.com(t, 1) - com_vel)
        a_com = np.clip(a_com, [-4.5, -5, -7], [4.5, 5, 7])
        goal_q = motion.joints(t)
        goal_v = motion.joints(t, 1)
        goal_a = moving * motion.joints(t, 2)
        joint_kp = np.array([195] * 12 + [425] * 3 + [530] * 14)
        joint_kd = np.array([26] * 12 + [35] * 3 + [37] * 14)
        joint_a = np.clip(goal_a + joint_kp * (goal_q - d.qpos[7:])
                          + joint_kd * (goal_v - vel[6:]), -240, 240)
        base = Rotation.from_quat(d.qpos[3:7], scalar_first=True)
        base_ref = motion.pelvis_rotation(t)
        base_a = base.inv().apply((base_ref * base.inv()).as_rotvec()) * [130, 105, 110]
        base_a += 19.0 * (base.inv().apply(base_ref.apply(motion.pelvis_rotation(t, 1))) - vel[3:6])
        base_a += base.inv().apply(base_ref.apply(moving * motion.pelvis_rotation(t, 2)))

        ref_foot = motion.feet(t)
        ref_foot_v = motion.feet(t, 1)
        ref_foot_a = moving * motion.feet(t, 2)
        availability = np.clip(motion.availability(t), 0, 1)
        zmp = motion.zmp(t)
        needed_force = np.r_[a_com[:2], a_com[2] + 9.81] * self.mass
        jacobians, desired, weights = [], [], []

        def task(jac, acc, weight):
            jacobians.append(jac)
            desired.extend(acc)
            weights.extend(np.broadcast_to(weight, len(acc)))

        identity = np.eye(NV)
        task(identity[6:], joint_a, [0.45] * 12 + [1.65] * 3 + [1.35] * 14)
        task(identity[3:6], np.clip(base_a, -70, 70), [2.9, 3.3, 3.0])
        task(self.com_jac, a_com - com_bias, [27, 34, 36])

        contacts = []
        sole_centers = []
        for i, body_id in enumerate(self.foot_ids):
            pos = d.xpos[body_id]
            foot_rotation = Rotation.from_quat(d.xquat[body_id], scalar_first=True)
            sole = pos + foot_rotation.apply(SOLE)
            yaw = foot_rotation.as_euler("xyz")[2]
            horizontal = Rotation.from_rotvec([0, 0, yaw]).as_matrix()
            low = pos[2] + np.min(FOOT_CORNERS @ foot_rotation.as_matrix()[2]) - CORNER_RADIUS
            capacity = availability[i] * np.clip((.013 - low) / .012, 0.0, 1.0)
            sole_centers.append(sole)
            if capacity > .015:
                contacts.append((i, body_id, capacity, horizontal))

            jac, jac_dot = self.jac[i], self.jac_dot[i]
            mj.mj_jac(m, d, jac[:3], jac[3:], pos, body_id)
            mj.mj_jacDot(m, d, jac_dot[:3], jac_dot[3:], pos, body_id)
            foot_ref_rot = motion.feet_rotation[i](t)
            angular_err = (foot_ref_rot * foot_rotation.inv()).as_rotvec()
            foot_vel = jac @ vel
            ang_vel = foot_ref_rot.apply(motion.feet_rotation[i](t, 1))
            ang_acc = foot_ref_rot.apply(moving * motion.feet_rotation[i](t, 2))
            linear = ref_foot_a[i] + [330, 330, 460] * (ref_foot[i] - pos)
            linear += [32, 32, 39] * (ref_foot_v[i] - foot_vel[:3])
            angular = ang_acc + 230 * angular_err + 28 * (ang_vel - foot_vel[3:])
            if availability[i] > .9 and low < .008:
                linear[:2] = np.clip(linear[:2], -2.5, 2.5)
                linear[2] = np.clip(linear[2], -4, 4)
            foot_a = np.r_[np.clip(linear, -30, 30), np.clip(angular, -90, 90)]
            task(jac, foot_a - jac_dot @ vel, [18, 22, 25, 5, 5, 4.25])

        if not contacts:
            # While falling from the reset pose, follow the landing pose in joint space.
            return np.clip(bias[6:] + 0.45 * joint_a, *m.actuator_ctrlrange.T)

        width = NV + 6 * len(contacts)
        rows = np.vstack(jacobians)
        weights = np.asarray(weights)
        desired = np.asarray(desired)
        hessian = np.zeros((width, width))
        hessian[:NV, :NV] = (rows.T * weights**2) @ rows + np.eye(NV) * .018
        rhs = np.zeros(width)
        rhs[:NV] = rows.T @ (weights**2 * desired)
        equality = np.zeros((6, width))
        equality[:, :NV] = self.mass_matrix[:6]
        constraints = np.zeros((len(contacts) * len(WRENCH_BOUNDS), width))
        bounds = np.zeros(len(constraints))
        force_jac = np.zeros((NV, width - NV))

        lateral_span = sole_centers[0][1] - sole_centers[1][1]
        fraction_left = np.clip((zmp[1] - sole_centers[1][1]) / max(.07, lateral_span), .015, .985)
        load = np.array([fraction_left, 1 - fraction_left])
        load *= [next((c[2] for c in contacts if c[0] == i), 0.0) for i in range(2)]
        load /= load.sum()
        sole_mid = load @ np.array(sole_centers)
        cop_offset = zmp - sole_mid[:2]
        for k, (i, foot_id, capacity, horizontal) in enumerate(contacts):
            sl = slice(NV + 6 * k, NV + 6 * (k + 1))
            const_sl = slice(k * len(WRENCH_BOUNDS), (k + 1) * len(WRENCH_BOUNDS))
            constraints[const_sl, sl] = WRENCH_BOUNDS * WRENCH_SCALE
            bounds[const_sl.start + 1] = capacity * self.mass * 9.81 * 1.48
            jp = self.wrench_jac[i]
            jr = self.jac[i, 3:]
            mj.mj_jac(m, d, jp, None, sole_centers[i], foot_id)
            matrix = np.column_stack((jp.T @ horizontal, jr.T @ horizontal)) * WRENCH_SCALE
            force_jac[:, 6*k:6*(k+1)] = matrix
            equality[:, sl] = -matrix[:6]
            force = horizontal.T @ (load[i] * needed_force)
            offset = horizontal.T @ np.r_[cop_offset, 0.0]
            offset[:2] = np.clip(offset[:2], [-COP_X, -COP_Y], [COP_X, COP_Y])
            moment = np.cross(offset, force)
            wrench_target = np.r_[force, moment] / WRENCH_SCALE
            wrench_weight = np.array([.65, .65, 1.7, .70, .75, .85])
            hessian[sl, sl] = np.diag(wrench_weight**2)
            rhs[sl] = wrench_weight**2 * wrench_target

        sol = project_wrenches(hessian, rhs, equality, -bias[:6], constraints, bounds)
        torque = self.mass_matrix[6:] @ sol[:NV] + bias[6:] - force_jac[6:] @ sol[NV:]
        friction = m.dof_frictionloss[6:]
        torque += friction * np.tanh(vel[6:] * 25 + joint_a * .018)
        return np.clip(torque, *m.actuator_ctrlrange.T)


def main():
    controller = Controller()
    ref = controller.reference
    duration = ref["time"][-1]
    positions = CubicSpline(ref["time"], ref["xyz"])
    body_ids = [controller.model.body(name).id for name in ref["body"]]

    error_pos = error_angle = 0.0
    frames = 0
    hold_speed = hold_tilt = 0.0
    min_z = np.inf
    data = controller.data
    for i, state in enumerate(states()):
        send(controller.update(state))
        t = state[0]
        min_z = min(min_z, state[3])
        if t < duration and i % 10 == 0:
            reference_frame = np.searchsorted(ref["time"], t - 1e-8)
            dot = np.sum(ref["wxyz"][reference_frame] * data.xquat[body_ids], axis=1)
            angles = 2 * np.arccos(np.clip(np.abs(dot), 0, 1))
            error_angle += np.mean(angles**2)
            error_pos += np.mean(np.sum((data.xpos[body_ids] - positions(t))**2, axis=1))
            frames += 1
        if t >= duration + HOLD_SECONDS - 1.0:
            hold_speed = max(hold_speed, np.linalg.norm(state[37:40]))
            hold_tilt = max(hold_tilt, np.rad2deg(np.arccos(np.clip(data.xmat[1, 8], -1, 1))))
        if t >= duration + HOLD_SECONDS:
            break

    if frames:
        print(f"tracking_rms_m={np.sqrt(error_pos / frames):.4f} "
              f"tracking_rms_deg={np.rad2deg(np.sqrt(error_angle / frames)):.2f} "
              f"min_pelvis_z_m={min_z:.4f} end_pelvis_z_m={state[3]:.4f} "
              f"final_second_max_pelvis_speed_m_s={hold_speed:.5f} "
              f"final_second_max_pelvis_tilt_deg={hold_tilt:.2f}",
              file=sys.stderr)


if __name__ == "__main__":
    main()
