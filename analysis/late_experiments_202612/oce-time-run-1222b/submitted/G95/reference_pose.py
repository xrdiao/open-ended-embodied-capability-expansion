"""Recover G1 joint angles from the supplied world-frame link transforms."""

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def fit_reference(model, time, body_names, poses, quaternions):
    data = mj.MjData(model)
    body_ids = [model.body(name).id for name in body_names]
    rotations = Rotation.from_quat(quaternions.reshape(-1, 4), scalar_first=True)
    jac_pos = np.zeros((len(body_ids), 3, model.nv))
    jac_rot = np.zeros_like(jac_pos)
    joint_pos = np.zeros((len(time), model.nq))
    joints = model.jnt_range[1:]
    damping = np.eye(model.nv - 6) * 1e-6
    data.qpos[[10, 16]] = 0.4

    for i, (pos, quat) in enumerate(zip(poses, quaternions)):
        data.qpos[:7] = np.r_[pos[0], quat[0]]
        target = rotations[i * len(body_ids):(i + 1) * len(body_ids)]
        for _ in range(12):
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            current = Rotation.from_quat(data.xquat[body_ids], scalar_first=True)
            error_rotation = (target * current.inv()).as_rotvec()
            error_position = pos - data.xpos[body_ids]
            error = np.r_[error_rotation.ravel(), 4 * error_position.ravel()]
            if np.max(np.abs(error)) < 1e-8:
                break
            for k, body in enumerate(body_ids):
                mj.mj_jacBody(model, data, jac_pos[k], jac_rot[k], body)
            jac = np.vstack((jac_rot.reshape(-1, model.nv),
                             4 * jac_pos.reshape(-1, model.nv)))[:, 6:]
            delta = np.linalg.solve(jac.T @ jac + damping, jac.T @ error)
            data.qpos[7:] = np.clip(data.qpos[7:] + np.clip(delta, -.2, .2), *joints.T)
        joint_pos[i] = data.qpos

    separate_crossing_arms(model, time, joint_pos)
    return joint_pos


def smootherstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10 + x * (-15 + 6*x))


def separate_crossing_arms(model, time, joint_pos):
    """Leave clearance between both rubber palms during the crossing gesture."""
    rest = mj.MjData(model)
    fit = mj.MjData(model)
    window = smootherstep((time - 6.72) / .37) * smootherstep((8.04 - time) / .28)
    sides = ("left", "right")
    # World-frame offsets in meters, applied only while the hands overlap.
    shifts = np.array([[.034, .024, .080], [.050, -.057, -.066]])
    # Soften the detour where the nominal palms already have partial separation.
    clearance_scale = CubicSpline(
        np.r_[6.72, np.arange(6.84, 8.05, .08)],
        [.073, .227, .492, .727, .846, .883, .889, .887, .878,
         .862, .839, .792, .712, .629, .552, .382, .168],
    )(np.clip(time, 6.72, 8.04))
    wrists = [model.body(f"{side}_wrist_yaw_link").id for side in sides]
    joints = []
    for side in sides:
        first = model.joint(f"{side}_shoulder_pitch_joint")
        last = model.joint(f"{side}_wrist_yaw_joint")
        joints.append((slice(first.qposadr[0], last.qposadr[0] + 1),
                       model.jnt_range[first.id:last.id + 1]))

    for i in np.flatnonzero(window > 0):
        rest.qpos[:] = joint_pos[i]
        mj.mj_kinematics(model, rest)
        for wrist, (arm, limits), shift in zip(wrists, joints, shifts):
            nominal = joint_pos[i, arm].copy()
            target = rest.xpos[wrist] + window[i] * shift
            orientation = Rotation.from_quat(rest.xquat[wrist], scalar_first=True)
            fit.qpos[:] = joint_pos[i]

            def residual(candidate):
                fit.qpos[arm] = candidate
                mj.mj_kinematics(model, fit)
                rotation = Rotation.from_quat(fit.xquat[wrist], scalar_first=True)
                return np.r_[16 * (fit.xpos[wrist] - target),
                             .45 * (rotation * orientation.inv()).as_rotvec(),
                             [0.55, 0.55, 0.55, 0.6, 0.4, 0.42, 0.5] * (candidate - nominal)]

            adjusted = least_squares(
                residual, nominal, bounds=limits.T, ftol=1e-7, xtol=1e-7
            ).x
            joint_pos[i, arm] = nominal + clearance_scale[i] * (adjusted - nominal)
