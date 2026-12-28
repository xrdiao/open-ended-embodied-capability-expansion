"""Torque control entry point for the G1 dance."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import sys

import mujoco
import numpy as np
from scipy import sparse
from scipy.spatial.transform import Rotation

from g1 import send, states
from motion import Dance, SOLE_CENTER, make_model, rotation
from quadratic import QuadraticProgram

TORQUE_LIMIT = np.array(
    [88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2
)
GRAVITY = 9.81
INITIAL_ALIGNMENT_TIME = 0.08
FINAL_HOLD_TIME = 3.0
FIRST_ARM_JOINT = 15


def smoothstep(value):
    value = np.clip(value, 0.0, 1.0)
    return value * value * (3.0 - 2.0 * value)


class WholeBodyController:
    def __init__(self, model, dance, state):
        self.model = model
        self.dance = dance
        self.data = mujoco.MjData(model)
        self.preview = mujoco.MjData(model)
        self.nv = model.nv
        self.mass = model.body_mass.sum()
        self.mass_matrix = np.empty((self.nv, self.nv))
        self.com_jac = np.empty((3, self.nv))
        self.next_com_jac = np.empty_like(self.com_jac)
        self.foot_jac = np.empty((2, 6, self.nv))
        self.foot_jac_dot = np.empty_like(self.foot_jac)
        self.contact_jac = np.empty((2, 4, 3, self.nv))
        self.contact_offsets = np.array([[-0.045, -0.020, -0.030], [-0.045, 0.020, -0.030],
                                         [0.111, -0.024, -0.030], [0.111, 0.024, -0.030]])
        self.update_state(state)
        self.start_feet = self.data.xpos[dance.foot_ids].copy()
        # Align the suspended feet during their initial descent while the
        # opening pose of the reference is stationary.
        self.align_at_start = np.all(self.start_feet[:, 2] > 0.05)
        initial_support = dance.xyz[0, dance.foot_indices] if self.align_at_start else self.start_feet
        dance.prepare(model, initial_support)

        # Contact forces are expressed in body-mass units for numerical conditioning.
        self.variables = variables = self.nv + 24
        self.torque_map = np.empty((self.nv, variables))
        self.tasks = np.zeros((self.nv + 3 + 12 + 24, variables))
        self.goals = np.zeros(len(self.tasks))
        self.tasks[:self.nv, :self.nv] = np.eye(self.nv)
        self.tasks[-24:, -24:] = np.eye(24)
        # An inscribed friction pyramid at each foot corner couples yaw,
        # pressure distribution and translational friction.
        mu = 0.47
        pyramid = np.array([[1, 1, -mu], [1, -1, -mu],
                            [-1, 1, -mu], [-1, -1, -mu], [0, 0, 1]])
        self.constraint = np.zeros((self.nv + 42, variables))
        self.constraint[self.nv:self.nv + 40, self.nv:] = sparse.block_diag(
            [pyramid] * 8
        ).toarray()
        self.constraint[self.nv + 40, self.nv + 2:self.nv + 12:3] = 1
        self.constraint[self.nv + 41, self.nv + 14:self.nv + 24:3] = 1
        self.lower = np.full(len(self.constraint), -np.inf)
        self.upper = np.zeros(len(self.constraint))
        self.corner_limits = self.nv + np.arange(4, 40, 5)
        self.lower[self.corner_limits] = 0
        self.dynamics_scale = np.r_[np.full(3, 1 / self.mass),
                                   np.full(3, 5 / self.mass), 1 / TORQUE_LIMIT]
        self.foot_limits = np.array([self.nv + 40, self.nv + 41])
        self.hcols, self.hrows = np.tril_indices(variables)
        self.identity = np.eye(variables) * 0.00003
        self.program = None
        self.failures = 0
        self.max_clipping = 0.0
        self.task_weights = 0.1 * np.r_[
            [0.3, 0.2, 0.3, 1.9, 1.9, 1.7],
            [0.18, 0.20, 0.24, 0.28, 0.13, 0.12] * 2,
            [1.15, 1.0, 0.95],
            [1.15, 1.1, 0.88, 0.92, 0.35, 0.32, 0.32] * 2,
            [26.0, 42.0, 26.0],
            [0.0] * 12,
            [0.23, 0.23, 0.18] * 8,
        ]
        self.stance_weights = 0.1 * np.array([120, 120, 140, 18, 20, 12])
        self.swing_weights = 0.1 * np.array([38, 38, 44, 6, 6, 5])

    def update_state(self, state):
        self.data.qpos[:] = state[1:37]
        self.data.qvel[:] = state[37:72]
        mujoco.mj_fwdPosition(self.model, self.data)
        mujoco.mj_fwdVelocity(self.model, self.data)

    def targets(self, time):
        dance = self.dance
        time = min(time, dance.time[-1])
        capacity = np.ones(2)
        swing = np.zeros(2)
        for foot, intervals in enumerate(dance.swings):
            for release, arrival in intervals:
                unload = smoothstep((time - release + 0.070) / 0.055)
                reload = smoothstep((time - arrival + 0.010) / 0.060)
                capacity[foot] -= unload * (1 - reload)
                if release <= time < arrival:
                    swing[foot] = 1
        return time, capacity, swing

    def compute(self, state):
        model, data, dance = self.model, self.data, self.dance
        self.update_state(state)
        time, capacity, swing = self.targets(state[0])
        qvel = data.qvel
        prepare_stance = self.align_at_start and time < INITIAL_ALIGNMENT_TIME + 0.032
        if prepare_stance:
            capacity[:] = smoothstep((time - INITIAL_ALIGNMENT_TIME + 0.008) / 0.040)
            swing[:] = 1

        # Reference posture, including end-pose hold after the last frame.
        joint_position_error = dance.joints(time) - data.qpos[7:]
        joint_velocity_goal = dance.joints(time, 1)
        joint_acc = dance.joints(time, 2) + 105 * joint_position_error
        joint_acc += 18 * (joint_velocity_goal - qvel[6:])
        heading = dance.heading(time)
        base_goal = Rotation.from_rotvec([0.0, 0.0, heading])
        base_error = (rotation(data.qpos[3:7]).inv() * base_goal).as_rotvec()
        orientation_acc = 155 * base_error + 23 * (np.array([0.0, 0.0, dance.heading(time, 1)]) - qvel[3:6])
        orientation_acc[2] += dance.heading(time, 2)
        base_acc = 22 * (dance.pelvis(time) - data.qpos[:3]) + 7 * (dance.pelvis(time, 1) - qvel[:3])
        self.goals[:self.nv] = np.r_[base_acc, orientation_acc, joint_acc]

        # Center of mass velocity and the kinematic acceleration bias Jdot*qvel.
        mujoco.mj_jacSubtreeCom(model, data, self.com_jac, 1)
        preview_step = 0.0001
        self.preview.qpos[:] = data.qpos
        mujoco.mj_integratePos(model, self.preview.qpos, qvel, preview_step)
        mujoco.mj_kinematics(model, self.preview)
        mujoco.mj_comPos(model, self.preview)
        mujoco.mj_jacSubtreeCom(model, self.preview, self.next_com_jac, 1)
        self.tasks[self.nv:self.nv + 3, :self.nv] = self.com_jac
        com = data.subtree_com[1]
        com_velocity = self.com_jac @ qvel
        com_acc = dance.com(time, 2) + np.array([165, 165, 170]) * (dance.com(time) - com)
        com_acc += np.array([25, 25, 22]) * (dance.com(time, 1) - com_velocity)
        self.goals[self.nv:self.nv + 3] = (
            np.clip(com_acc, [-6, -6, -8], [6, 6, 9])
            - ((self.next_com_jac - self.com_jac) @ qvel) / preview_step
        )

        foot_goal = dance.feet(time)
        foot_goal[:, 2] -= 0.0015 * (1 - swing)
        foot_velocity = dance.feet(time, 1)
        foot_acceleration = dance.feet(time, 2)
        if prepare_stance:
            phase = np.clip(time / INITIAL_ALIGNMENT_TIME, 0, 1)
            blend = phase**3 * (10 + phase * (-15 + phase * 6))
            blend_d = 30 * phase**2 * (1 - phase)**2 / INITIAL_ALIGNMENT_TIME
            blend_dd = 60 * phase * (1 - phase) * (1 - 2 * phase) / INITIAL_ALIGNMENT_TIME**2
            delta = foot_goal - self.start_feet
            foot_goal[:] = self.start_feet + blend * delta
            foot_velocity[:] = blend_d * delta
            foot_acceleration[:] = blend_dd * delta
        foot_yaws = dance.foot_yaw(time)
        yaw_rates = dance.foot_yaw(time, 1)
        yaw_accelerations = dance.foot_yaw(time, 2)
        sole_positions = []
        for foot, body in enumerate(dance.foot_ids):
            pos = data.xpos[body]
            jac = self.foot_jac[foot]
            jac_dot = self.foot_jac_dot[foot]
            mujoco.mj_jacBody(model, data, jac[:3], jac[3:], body)
            mujoco.mj_jacDot(model, data, jac_dot[:3], jac_dot[3:], pos, body)
            actual_rotation = rotation(data.xquat[body])
            desired_rotation = Rotation.from_rotvec([0.0, 0.0, foot_yaws[foot]])
            rot_error = (desired_rotation * actual_rotation.inv()).as_rotvec()
            velocity = jac @ qvel
            track_acc = foot_acceleration[foot] + 285 * (foot_goal[foot] - pos)
            track_acc += 31 * (foot_velocity[foot] - velocity[:3])
            angular_acc = np.array([0.0, 0.0, yaw_accelerations[foot]]) + 260 * rot_error
            angular_acc += 29 * (np.array([0.0, 0.0, yaw_rates[foot]]) - velocity[3:])
            row = slice(self.nv + 3 + 6 * foot, self.nv + 9 + 6 * foot)
            self.tasks[row, :self.nv] = jac
            if swing[foot] == 0:
                track_acc[:2] = 16 * (foot_goal[foot, :2] - pos[:2]) - 26 * velocity[:2]
            limit = 90 if prepare_stance else 32
            self.goals[row] = np.r_[np.clip(track_acc, -limit, limit),
                                     np.clip(angular_acc, -85, 85)] - jac_dot @ qvel
            self.task_weights[row] = self.swing_weights if swing[foot] else self.stance_weights

            sole = pos + actual_rotation.apply(SOLE_CENTER)
            sole_positions.append(sole)
            contact_points = pos + actual_rotation.apply(self.contact_offsets)
            for point, jacobian in zip(contact_points, self.contact_jac[foot]):
                mujoco.mj_jac(model, data, jacobian, None, point, body)

        # Ground reaction load sharing follows the preview pressure point.
        baseline = np.array(sole_positions)
        span = baseline[0, :2] - baseline[1, :2]
        cop = dance.cop(time)
        left_share = np.clip(np.dot(cop - baseline[1, :2], span) / max(span @ span, 1e-5), 0, 1)
        shares = np.array([left_share, 1 - left_share]) * capacity + capacity * 0.015
        shares /= max(shares.sum(), 1e-9)
        force_goal = np.r_[com_acc[:2], np.clip(GRAVITY + com_acc[2], 3, 18)]
        for foot in range(2):
            self.goals[-24:].reshape(2, 4, 3)[foot] = 0.25 * shares[foot] * force_goal

        # Dynamics equality on the free base, actuator bounds on the joints.
        mujoco.mj_fullM(model, self.mass_matrix, data.qM)
        self.torque_map[:, :self.nv] = self.mass_matrix
        self.torque_map[:, self.nv:] = -self.contact_jac.reshape(24, self.nv).T * self.mass
        bias = data.qfrc_bias - data.qfrc_passive
        # Joint dry friction is a separate MuJoCo constraint. Use a smooth,
        # partial compensation to avoid posture offsets as the arms settle.
        arm_correction = joint_velocity_goal[FIRST_ARM_JOINT:] + 10 * joint_position_error[FIRST_ARM_JOINT:]
        bias[6 + FIRST_ARM_JOINT:] += 0.20 * np.tanh(arm_correction / 0.22)
        self.constraint[:self.nv] = self.torque_map * self.dynamics_scale[:, None]
        self.lower[:6] = self.upper[:6] = -bias[:6] * self.dynamics_scale[:6]
        self.lower[6:self.nv] = (-TORQUE_LIMIT - bias[6:]) * self.dynamics_scale[6:]
        self.upper[6:self.nv] = (TORQUE_LIMIT - bias[6:]) * self.dynamics_scale[6:]
        self.upper[self.foot_limits] = capacity * 1.75 * GRAVITY
        self.upper[self.corner_limits] = np.repeat(capacity * 1.25 * GRAVITY, 4)

        # Weighted acceleration tracking with linear contact feasibility limits.
        matrix = self.tasks * self.task_weights[:, None]
        hessian = matrix.T @ matrix + self.identity
        gradient = -matrix.T @ (self.goals * self.task_weights)
        hessian_values = hessian[self.hrows, self.hcols]
        constraint_values = self.constraint.T.ravel()
        if self.program is None:
            n = self.variables
            hessian_sparse = sparse.csc_matrix(
                (hessian_values, self.hrows, np.r_[0, np.cumsum(np.arange(1, n + 1))]),
                shape=(n, n),
            )
            rows = len(self.constraint)
            constraint_sparse = sparse.csc_matrix(
                (constraint_values, np.tile(np.arange(rows), n), rows * np.arange(n + 1)),
                shape=(rows, n),
            )
            self.program = QuadraticProgram(
                hessian_sparse, gradient, constraint_sparse, self.lower, self.upper,
                tolerance=0.0002, iterations=140,
            )
        else:
            self.program.update(hessian_values, gradient, constraint_values, self.lower, self.upper)
        status, result = self.program.solve()
        if status not in (1, 2, 7) or not np.isfinite(result).all() or np.max(np.abs(result)) > 3000:
            self.failures += 1
            return np.clip(bias[6:] + 1.2 * joint_acc, -TORQUE_LIMIT, TORQUE_LIMIT)
        torque = (self.torque_map @ result + bias)[6:]
        self.max_clipping = max(self.max_clipping, np.max(np.abs(torque) - TORQUE_LIMIT))
        return np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT)


def main():
    stream = iter(states())
    first = next(stream, None)
    if first is None:
        return
    model = make_model()
    dance = Dance(model)
    control = WholeBodyController(model, dance, first)
    state = first
    end_time = dance.time[-1]
    hold_until = end_time + FINAL_HOLD_TIME
    position_errors = np.zeros(len(dance.body_ids))
    orientation_errors = np.zeros(len(dance.body_ids))
    hold_peak_tilt = 0.0
    hold_peak_speed = 0.0
    frames = 0
    step = 0
    while state is not None and state[0] < hold_until:
        torque = control.compute(state)
        data = control.data
        time = state[0]
        if step % 10 == 0:
            tilt = np.degrees(np.arccos(np.clip(data.xmat[1, 8], -1, 1)))
            speed = np.linalg.norm(state[37:40])
            if time <= end_time + 1e-9:
                index = min(len(dance.time) - 1, int(round(time / dance.time[1])))
                position_errors += np.linalg.norm(data.xpos[dance.body_ids] - dance.xyz[index], axis=1)
                relative = rotation(dance.quat[index]) * rotation(data.xquat[dance.body_ids]).inv()
                orientation_errors += np.degrees(relative.magnitude())
                frames += 1
            if time >= end_time - 1e-9:
                hold_peak_tilt = max(hold_peak_tilt, tilt)
                hold_peak_speed = max(hold_peak_speed, speed)
            if step % 250 == 0:
                root = np.round(state[1:4], 3)
                feet = np.round(data.xpos[dance.foot_ids], 3)
                print(f"{time:5.2f} root {root} tilt {tilt:4.1f} feet {feet.ravel()} "
                      f"v {speed:.3f}", file=sys.stderr)
        send(torque)
        step += 1
        state = next(stream, None)
    if frames:
        print(f"Mean link error {position_errors.mean() / frames:.4f} m, "
              f"{orientation_errors.mean() / frames:.2f} degrees over {frames} frames.",
              file=sys.stderr)
    if frames == len(dance.time) and state is not None and state[0] >= hold_until:
        print(f"Final hold {FINAL_HOLD_TIME:.1f} s, peak pelvis tilt {hold_peak_tilt:.2f} degrees, "
              f"peak pelvis speed {hold_peak_speed:.4f} m/s.", file=sys.stderr)
    print(f"Solver fallbacks {control.failures}, peak torque clipping {control.max_clipping:.2f} Nm.",
          file=sys.stderr)


if __name__ == "__main__":
    main()
