"""Whole-body torque control for the supplied G1 dance reference."""
from itertools import chain
import os
from pathlib import Path
import sys

# Small matrices in the 500 Hz loop are faster on one BLAS thread.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt, gaussian_filter1d
from scipy.signal import convolve
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

import g1

DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(DIRECTORY / "vendor"))
try:
    from quadprog import solve_qp
except ImportError:
    from scipy.optimize import LinearConstraint, minimize

    def solve_qp(hessian, linear, constraints, bounds, equality_count):
        lower = bounds.copy()
        upper = np.full(lower.shape, np.inf)
        upper[:equality_count] = lower[:equality_count]
        initial = np.linalg.solve(hessian, linear)
        constraint = LinearConstraint(constraints.T, lower, upper)
        result = minimize(
            lambda x: 0.5 * x @ hessian @ x - linear @ x,
            initial,
            jac=lambda x: hessian @ x - linear,
            constraints=constraint,
            method="SLSQP",
            options={"maxiter": 35, "ftol": 1e-7},
        )
        if not result.success:
            raise ValueError(result.message)
        return (result.x,)

HOLD_TIME = 2.6
SOLE_HEIGHT = 0.035
SOLE_CENTER = np.array([0.035, 0.0, -SOLE_HEIGHT])
FOOT_NAMES = ("left_ankle_roll_link", "right_ankle_roll_link")
FORCE_SCALE = np.array([35, 35, 35, 4.2, 4.2, 4.2])
STANCE_CORNERS = np.array([[-.052, -.016], [-.052, .016], [.052, -.016], [.052, .016]])


def rotation_matrix(quaternions):
    return Rotation.from_quat(quaternions[..., [1, 2, 3, 0]])


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10.0 + x * (-15.0 + 6.0 * x))


def nearest_inside_polygon(point, corners):
    hull = ConvexHull(corners)
    if np.max(hull.equations[:, :2] @ point + hull.equations[:, 2]) <= 0.0:
        return point
    starts = corners[hull.vertices]
    sides = np.roll(starts, -1, axis=0) - starts
    along = np.sum((point - starts) * sides, axis=1) / np.sum(sides**2, axis=1)
    closest = starts + np.clip(along, 0.0, 1.0)[:, None] * sides
    return closest[np.argmin(np.sum((closest - point)**2, axis=1))]


def reproduce_joint_motion(model, reference):
    """Fit the actuated joints to the supplied link orientations."""
    data = mj.MjData(model)
    link_ids = np.array([model.body(name).id for name in reference["body"]])
    quats = reference["wxyz"]
    target = rotation_matrix(quats.reshape(-1, 4)).as_matrix().reshape(*quats.shape[:2], 3, 3)
    jacobian = np.zeros((len(link_ids), 3, model.nv))
    poses = np.empty((len(quats), model.nq))
    for i, xyz in enumerate(reference["xyz"]):
        data.qpos[:3] = xyz[0]
        data.qpos[3:7] = quats[i, 0]
        for _ in range(8):
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            actual = data.xmat[link_ids].reshape(-1, 3, 3)
            error = Rotation.from_matrix(target[i] @ actual.transpose(0, 2, 1)).as_rotvec()
            if np.max(np.abs(error)) < 2e-8:
                break
            for jac, body_id in zip(jacobian, link_ids):
                mj.mj_jacBody(model, data, None, jac, int(body_id))
            jac = jacobian.reshape(-1, model.nv)[:, 6:]
            data.qpos[7:] += np.linalg.lstsq(jac, error.ravel(), rcond=None)[0]
        poses[i] = data.qpos
    return poses


class Dance:
    def __init__(self, model, data, foot_ids):
        with np.load(DIRECTORY / "reference.npz") as file:
            ref = dict(file)
        time = ref["time"]
        self.end = time[-1]
        self.stop = self.end + HOLD_TIME
        poses = reproduce_joint_motion(model, ref)

        # The reference forearms intersect during the crossing gesture. Pass
        # the left palm above the right while retaining the crossing timing.
        crossing = smoothstep((time - 6.72) / .43) * smoothstep((8.16 - time) / .40)
        left_shoulder = model.joint("left_shoulder_pitch_joint").qposadr[0]
        right_shoulder = model.joint("right_shoulder_pitch_joint").qposadr[0]
        clearance = crossing[:, None] * np.array([-.09, .05, .05, -.20])
        poses[:, left_shoulder:left_shoulder + 4] += clearance
        poses[:, right_shoulder:right_shoulder + 4] -= clearance

        reference_yaw = rotation_matrix(poses[:, 3:7]).as_euler("xyz")[:, 2]
        foot_columns = [list(ref["body"]).index(name) for name in FOOT_NAMES]
        foot_xyz = ref["xyz"][:, foot_columns]
        rotations = rotation_matrix(ref["wxyz"][:, foot_columns].reshape(-1, 4))
        foot_yaw = rotations.as_euler("xyz").reshape(-1, 2, 3)[:, :, 2]

        step = 0.01
        clock = np.arange(0.0, self.stop + step, step)
        play = np.minimum(clock, self.end)
        feet = CubicSpline(time, foot_xyz)(play)
        yaws = CubicSpline(time, foot_yaw)(play)
        pelvis_yaw = CubicSpline(time, reference_yaw)(play)
        height = CubicSpline(time, poses[:, 2])(play)
        joints = CubicSpline(time, poses[:, 7:])(play)

        # Bring the initially airborne, wider feet into the opening stance.
        landing_time = .105
        closing = smoothstep(clock / landing_time)
        lift = .015 * np.sin(np.pi * np.clip(clock / landing_time, 0.0, 1.0))**2
        for leg, foot_id in enumerate(foot_ids):
            feet[:, leg] += (1.0 - closing[:, None]) * (data.xpos[foot_id] - foot_xyz[0, leg])
            feet[:, leg, 2] += lift
        initial_blend = smoothstep(clock / .22)
        joints += (1.0 - initial_blend[:, None]) * (data.qpos[7:] - poses[0, 7:])
        height += (1.0 - smoothstep(clock / .32)) * (data.qpos[2] - poses[0, 2])
        self.feet = CubicSpline(clock, feet)
        self.foot_yaws = CubicSpline(clock, yaws)
        self.pelvis_yaw = CubicSpline(clock, pelvis_yaw)
        self.height = CubicSpline(clock, height)
        self.joints = CubicSpline(clock, joints)

        # Use the multibody reference COM, then preview a horizontal trajectory
        # whose center of pressure fits inside the scheduled support polygon.
        work = mj.MjData(model)
        nominal = np.empty((len(time), 3))
        for i, pose in enumerate(poses):
            work.qpos[:] = pose
            mj.mj_kinematics(model, work)
            mj.mj_comPos(model, work)
            nominal[i] = work.subtree_com[1]
        nominal = CubicSpline(time, nominal)(play)
        nominal[:, :2] += (1.0 - initial_blend[:, None]) * (
            data.subtree_com[1, :2] - nominal[0, :2]
        )
        support_feet = feet.copy()
        support_feet[clock < .16, :, 2] = SOLE_HEIGHT
        self.center = self.preview_center(clock, support_feet, yaws, nominal)
        self.availability = CubicSpline(clock, self.contact_availability(clock, support_feet, .002, .13))
        self.reference_time = time
        self.reference_xyz = ref["xyz"]
        self.reference_rotations = rotation_matrix(
            ref["wxyz"].reshape(-1, 4)
        ).as_matrix().reshape(len(time), -1, 3, 3)
        self.reference_bodies = ref["body"]
        self.reference_ids = [model.body(name).id for name in self.reference_bodies]

    @staticmethod
    def contact_availability(clock, feet, elevation, transition):
        availability = np.ones(feet.shape[:2])
        for leg in range(2):
            airborne = feet[:, leg, 2] > SOLE_HEIGHT + elevation
            seconds = (clock[1] - clock[0]) * distance_transform_edt(~airborne)
            availability[:, leg] = smoothstep(seconds / transition)
        return availability

    def preview_center(self, clock, feet, yaws, nominal):
        step = clock[1] - clock[0]
        periods = self.contact_availability(clock, feet, .0015, .16)
        center = feet[:, :, :2] + SOLE_CENTER[0] * np.stack((np.cos(yaws), np.sin(yaws)), axis=-1)
        height = .67
        nominal_acc = gaussian_filter1d(nominal[:, :2], 5.0, order=2, axis=0) / step**2
        desired_pressure = nominal[:, :2] - height / 9.81 * nominal_acc
        pressure = desired_pressure.copy()
        for i, (weights, headings) in enumerate(zip(periods, yaws)):
            corners = []
            midpoint = np.average(center[i], axis=0, weights=np.maximum(weights, 1e-5))
            for side, heading in enumerate(headings):
                c, s = np.cos(heading), np.sin(heading)
                foot_corners = center[i, side] + STANCE_CORNERS @ np.array([[c, s], [-s, c]])
                corners.append(midpoint + weights[side] * (foot_corners - midpoint))
            pressure[i] = nearest_inside_polygon(desired_pressure[i], np.concatenate(corners))
        pressure = gaussian_filter1d(pressure, 2.5, axis=0, mode="nearest")
        omega = np.sqrt(9.81 / height)
        tail = int(2.2 / step)
        indices = np.arange(-tail, tail + 1) * step
        kernel = np.exp(-omega * np.abs(indices))
        kernel /= kernel.sum()
        filtered = convolve(np.pad(pressure, ((tail, tail), (0, 0)), mode="edge"), kernel[:, None], mode="valid")
        return CubicSpline(clock, filtered)


def contact_cone():
    """Rows mapping a local sole wrench to nonnegative contact margins."""
    rows = []
    friction, half_length, half_width = .47, .074, .023
    for sign in (-1, 1):
        rows.extend([
            [sign, 0, friction, 0, 0, 0],
            [0, sign, friction, 0, 0, 0],
            [0, 0, half_width, sign, 0, 0],
            [0, 0, half_length, 0, sign, 0],
        ])
    # Coupled torsional friction bound for a rectangular support patch.
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                rows.append([
                    sx * half_width, sy * half_length, friction * (half_length + half_width),
                    -sz * sx * friction, -sz * sy * friction, sz,
                ])
    return np.asarray(rows) * FORCE_SCALE


class Controller:
    def __init__(self, initial_observation):
        self.model = mj.MjModel.from_xml_path(str(DIRECTORY / "g1_model.xml"))
        self.data = mj.MjData(self.model)
        self.next_data = mj.MjData(self.model)
        self.nv = self.model.nv
        self.foot_ids = [self.model.body(name).id for name in FOOT_NAMES]
        self.base_id = self.model.body("pelvis").id
        self.read(initial_observation)
        self.dance = Dance(self.model, self.data, self.foot_ids)
        self.mass = np.empty((self.nv, self.nv))
        self.center_jac = np.zeros((3, self.nv))
        self.next_center_jac = np.zeros_like(self.center_jac)
        self.cone = contact_cone()
        self.torque_limits = self.model.actuator_ctrlrange[:, 1].copy()
        self.failures = 0
        self.last_control = np.zeros(29)

    def read(self, observation):
        self.data.qpos[:] = observation[1:37]
        self.data.qvel[:] = observation[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)

    def full_mass(self):
        mj.mj_fullM(self.model, self.mass, self.data.qM)

    def step(self, observation):
        model, data, plan = self.model, self.data, self.dance
        time = np.clip(observation[0], 0, plan.stop)
        self.read(observation)
        self.full_mass()
        velocity = data.qvel
        bias = data.qfrc_bias - data.qfrc_passive

        # The same kinematics describe both the task acceleration and
        # the generalized force produced by each contact wrench.
        next_data = self.next_data
        next_data.qpos[:] = data.qpos
        eps = 1e-4
        mj.mj_integratePos(model, next_data.qpos, velocity, eps)
        mj.mj_kinematics(model, next_data)
        mj.mj_comPos(model, next_data)
        mj.mj_jacSubtreeCom(model, data, self.center_jac, self.base_id)
        mj.mj_jacSubtreeCom(model, next_data, self.next_center_jac, self.base_id)
        center_bias = (self.next_center_jac - self.center_jac) @ velocity / eps

        center_target = plan.center(time, 2) + 80 * (plan.center(time) - data.subtree_com[self.base_id, :2])
        center_target += 16 * (plan.center(time, 1) - self.center_jac[:2] @ velocity)
        z_target = plan.height(time, 2) + 95 * (plan.height(time) - data.qpos[2])
        z_target += 18 * (plan.height(time, 1) - velocity[2])

        matrix = []
        targets = []

        def task(jacobian, target, weight):
            weighting = np.broadcast_to(weight, (jacobian.shape[0],))
            matrix.append(jacobian * weighting[:, None])
            targets.append(target * weighting)

        identity = np.eye(self.nv)
        task(self.center_jac[:2], np.clip(center_target, -9, 9) - center_bias[:2], [10, 11])
        task(identity[2:3], np.array([np.clip(z_target, -12, 12)]), 5.0)
        base_rotation = rotation_matrix(data.qpos[3:7]).as_matrix()
        desired_rotation = Rotation.from_rotvec([0, 0, plan.pelvis_yaw(time)]).as_matrix()
        base_error = Rotation.from_matrix(base_rotation.T @ desired_rotation).as_rotvec()
        yaw_speed = base_rotation.T @ [0, 0, plan.pelvis_yaw(time, 1)]
        yaw_accel = base_rotation.T @ [0, 0, plan.pelvis_yaw(time, 2)]
        base_acc = yaw_accel + 95 * base_error + 18 * (yaw_speed - velocity[3:6])
        task(identity[3:6], np.clip(base_acc, -50, 50), [1.4, 1.4, 1.2])

        joint_kp = np.r_[np.full(12, 85.), np.full(3, 180.), np.tile([230., 230, 220, 225, 120, 120, 120], 2)]
        joint_kd = 1.65 * np.sqrt(joint_kp)
        joint_acc = plan.joints(time, 2) + joint_kp * (plan.joints(time) - data.qpos[7:])
        joint_acc += joint_kd * (plan.joints(time, 1) - velocity[6:])
        weights = np.r_[np.full(12, .16), np.full(3, .7), np.tile([.7, .7, .6, .6, .12, .12, .12], 2)]
        task(identity[6:], np.clip(joint_acc, -250, 250), weights)

        foot_targets = plan.feet(time)
        foot_velocities = plan.feet(time, 1)
        foot_accelerations = plan.feet(time, 2)
        foot_yaws = plan.foot_yaws(time)
        foot_yaw_speeds = plan.foot_yaws(time, 1)
        foot_yaw_accels = plan.foot_yaws(time, 2)
        availability = np.clip(plan.availability(time), 0, 1)
        wrenches = []

        for leg, body_id in enumerate(self.foot_ids):
            jac = np.zeros((6, self.nv))
            next_jac = np.zeros_like(jac)
            mj.mj_jacBody(model, data, jac[:3], jac[3:], body_id)
            mj.mj_jacBody(model, next_data, next_jac[:3], next_jac[3:], body_id)
            jac_bias = (next_jac - jac) @ velocity / eps
            foot_rot = data.xmat[body_id].reshape(3, 3)
            target_rot = Rotation.from_rotvec([0., 0., foot_yaws[leg]]).as_matrix()
            foot_error = Rotation.from_matrix(target_rot @ foot_rot.T).as_rotvec()
            pose_error = foot_targets[leg] - data.xpos[body_id]
            desired_twist = np.r_[foot_velocities[leg], 0., 0., foot_yaw_speeds[leg]]
            desired_acc = np.r_[foot_accelerations[leg], 0., 0., foot_yaw_accels[leg]]
            in_swing = foot_targets[leg, 2] > SOLE_HEIGHT + .002
            corner_height = data.geom_xpos[1 + 4 * leg:5 + 4 * leg, 2].min() - .005
            near_scheduled_contact = not in_swing and corner_height < .010
            early_landing = time < .16 and corner_height < .003
            ground_contact = near_scheduled_contact or early_landing
            if ground_contact:
                # Suppress forces from accumulated placement error at a planted sole.
                pose_error[:2] *= .12
                pose_error[2] = min(pose_error[2], .002)
                force_jac = np.zeros_like(jac)
                point = data.xpos[body_id] + foot_rot @ SOLE_CENTER
                mj.mj_jac(model, data, force_jac[:3], force_jac[3:], point, body_id)
                heading = np.arctan2(foot_rot[1, 0], foot_rot[0, 0])
                sole_frame = Rotation.from_rotvec([0., 0., heading]).as_matrix()
                world_to_sole = sole_frame.T
                force_jac[:3] = world_to_sole @ force_jac[:3]
                force_jac[3:] = world_to_sole @ force_jac[3:]
                max_force = 500 * (.12 + .88 * availability[leg])
                wrenches.append((force_jac, max_force))
            foot_acc = desired_acc + np.array([200, 200, 260, 165, 165, 140]) * np.r_[pose_error, foot_error]
            foot_acc += np.array([26, 26, 30, 22, 22, 20]) * (desired_twist - jac @ velocity)
            task(jac, np.clip(foot_acc, -90, 90) - jac_bias, [10, 10, 13, 1.8, 1.8, 1.5])

        accel_cost = np.concatenate(matrix, axis=0)
        accel_targets = np.concatenate(targets)
        variable_count = self.nv + 6 * len(wrenches)
        objective = np.zeros((variable_count, variable_count))
        objective[:self.nv, :self.nv] = accel_cost.T @ accel_cost
        linear = np.zeros(variable_count)
        linear[:self.nv] = accel_cost.T @ accel_targets
        equation = np.zeros((self.nv, variable_count))
        equation[:, :self.nv] = self.mass
        inequalities = []
        inequality_bounds = []
        for index, (jac, max_force) in enumerate(wrenches):
            columns = slice(self.nv + index * 6, self.nv + (index + 1) * 6)
            equation[:, columns] = -jac.T * FORCE_SCALE
            objective[columns, columns] = np.diag([.10, .10, .025, .16, .16, .20])
            rows = np.zeros((len(self.cone) + 1, variable_count))
            rows[:-1, columns] = self.cone
            rows[-1, columns.start + 2] = -FORCE_SCALE[2]
            inequalities.append(rows)
            inequality_bounds.append(np.r_[np.zeros(len(self.cone)), -max_force])

        torque_equation = equation[6:]
        inequalities.extend((torque_equation, -torque_equation))
        inequality_bounds.extend((-self.torque_limits - bias[6:], -self.torque_limits + bias[6:]))
        constraints = np.concatenate([equation[:6], *inequalities], axis=0)
        bounds = np.concatenate([-bias[:6], *inequality_bounds])
        row_norm = np.maximum(np.linalg.norm(constraints, axis=1), 1e-8)
        try:
            solution = solve_qp(
                objective, linear, (constraints / row_norm[:, None]).T.copy(),
                bounds / row_norm, 6,
            )[0]
            torque = torque_equation @ solution + bias[6:]
        except ValueError:
            self.failures += 1
            torque = self.last_control
        self.last_control = np.clip(torque, -self.torque_limits, self.torque_limits)
        return self.last_control


def main():
    states = iter(g1.states())
    initial = next(states, None)
    if initial is None:
        return
    controller = Controller(initial)
    dance = controller.dance
    frame = 0
    position_error = 0.0
    angle_error = 0.0
    max_position_error = 0.0
    max_error_frame = 0
    max_error_body = 0
    peak_standing_speed = 0.0
    peak_standing_spin = 0.0
    for state in chain((initial,), states):
        time = state[0]
        base_speed = np.linalg.norm(state[37:40])
        base_spin = np.linalg.norm(state[40:43])
        if time >= dance.stop - 1.0:
            peak_standing_speed = max(peak_standing_speed, base_speed)
            peak_standing_spin = max(peak_standing_spin, base_spin)
        if time >= dance.stop:
            print(
                f"tracked_frames={frame}/{len(dance.reference_time)} "
                f"mean_link_position_error_m={position_error / frame:.4f} "
                f"mean_link_angle_error_deg={angle_error / frame:.2f} "
                f"max_link_position_error_m={max_position_error:.4f} "
                f"max_error_time={dance.reference_time[max_error_frame]:.2f} "
                f"max_error_body={dance.reference_bodies[max_error_body]}",
                file=sys.stderr,
            )
            print(
                f"finished t={time:.3f} pelvis_z={state[3]:.4f} "
                f"base_speed_mps={base_speed:.4f} base_spin_radps={base_spin:.4f} "
                f"last_second_peak_base_speed_mps={peak_standing_speed:.4f} "
                f"last_second_peak_base_spin_radps={peak_standing_spin:.4f} "
                f"joint_speed_rms={np.linalg.norm(state[43:72]) / np.sqrt(29):.4f} "
                f"qp_fallbacks={controller.failures}",
                file=sys.stderr,
                flush=True,
            )
            break
        torque = controller.step(state)
        if frame < len(dance.reference_time) and time + 1e-8 >= dance.reference_time[frame]:
            data = controller.data
            error = np.linalg.norm(data.xpos[dance.reference_ids] - dance.reference_xyz[frame], axis=1)
            position_error += error.mean()
            worst_body = int(error.argmax())
            if error[worst_body] > max_position_error:
                max_position_error = error[worst_body]
                max_error_frame = frame
                max_error_body = worst_body
            actual = data.xmat[dance.reference_ids].reshape(-1, 3, 3)
            residual = dance.reference_rotations[frame] @ actual.transpose(0, 2, 1)
            angle_error += np.rad2deg(Rotation.from_matrix(residual).magnitude()).mean()
            frame += 1
        g1.send(torque)


if __name__ == "__main__":
    main()
