"""Convert the reference to joint and contact trajectories with a ZMP preview."""
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from model import FOOT_NAMES, SOLE_HEIGHT

REFERENCE = Path(__file__).with_name('reference.npz')
SAMPLE = .02
FINISH = 12.5

def smoothstep(x):
    x = np.clip(x, 0, 1)
    return x * x * (3 - 2 * x)

def joint_angles(rot):
    def relative(parent, child, axes, fixed=None):
        matrix = rot[:, parent].transpose(0, 2, 1) @ rot[:, child]
        if fixed is not None:
            matrix = fixed.T @ matrix
        return Rotation.from_matrix(matrix).as_euler(axes)

    angles = np.zeros((len(rot), 29))
    angles[:, 12:15] = relative(0, 1, 'ZXY')
    for side, hip, shoulder, leg_start, arm_start in ((1, 2, 5, 0, 15), (-1, 8, 11, 6, 22)):
        leg = angles[:, leg_start:leg_start+6]
        leg[:, :3] = relative(0, hip, 'YXZ')
        leg[:, 0] += np.pi / 18
        leg[:, 3] = relative(hip, hip+1, 'YXZ')[:, 0] - np.pi / 18
        leg[:, 4:] = relative(hip+1, hip+2, 'YXZ')[:, :2]
        arm = angles[:, arm_start:arm_start+7]
        fixed = Rotation.from_quat(
            [.990264, side*.139201, .0000138722, -side*.0000985353], scalar_first=True
        ).as_matrix()
        arm[:, :3] = relative(1, shoulder, 'YXZ', fixed)
        arm[:, 1] += side * 2 * np.arcsin(.139173)
        arm[:, 3] = relative(shoulder, shoulder+1, 'YXZ')[:, 0]
        arm[:, 4:] = relative(shoulder+1, shoulder+2, 'XYZ')
    return angles

def optimize_com(nominal, feet, yaw, swing_limits, initial_com):
    n = len(feet)
    # Discretize p - (h/g) p'' = zmp, with a measured start and a settled end.
    vert_ratio = .69 / 9.81 / SAMPLE**2
    diag = np.full(n-2, 1 + 2*vert_ratio)
    offdiag = np.full(n-3, -vert_ratio)
    matrix = np.diag(diag) + np.diag(offdiag, 1) + np.diag(offdiag, -1)
    factor = cho_factor(matrix, check_finite=False)
    preview = cho_solve(factor, np.eye(n-2), check_finite=False)
    fixed = np.zeros((n-2, 2))
    fixed[0] = vert_ratio * initial_com
    fixed[-1] = vert_ratio * nominal[-1]
    fixed = preview @ fixed
    centers = feet[:, :, :2] + .025 * np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)
    right = centers[1:-1, 1]
    separation = centers[1:-1, 0] - right
    denom = np.einsum('ij,ij->i', separation, separation)
    preferred = np.clip(np.einsum('ij,ij->i', nominal[1:-1] - right, separation) / denom,
                        swing_limits[1:-1, 0], swing_limits[1:-1, 1])
    m = len(right)
    starts = np.column_stack((preferred, np.zeros((m, 2)))).ravel()
    bounds = [(lo, hi) for pair in swing_limits[1:-1] for lo, hi in
              (tuple(pair), (-.05, .057), (-.013, .013))]

    def cost(values):
        values = values.reshape(m, 3)
        zmp = right + separation * values[:, :1] + values[:, 1:]
        estimate = fixed + preview @ zmp
        error = estimate - nominal[1:-1]
        delta = np.diff(zmp, axis=0)
        alpha_error = values[:, 0] - preferred
        rate_weight = .32
        offset_weight = .022
        alpha_weight = .00028
        value = (np.sum(error**2) + rate_weight*np.sum(delta**2)
                 + offset_weight*np.sum(values[:, 1:]**2) + alpha_weight*np.sum(alpha_error**2))
        gradient = preview @ error
        gradient[:-1] -= rate_weight*delta
        gradient[1:] += rate_weight*delta
        ga = np.einsum('ij,ij->i', gradient, separation) + alpha_weight*alpha_error
        go = gradient + offset_weight*values[:, 1:]
        return value, 2*np.column_stack((ga, go)).ravel()

    result = minimize(cost, starts, jac=True, method='L-BFGS-B', bounds=bounds,
                      options={'maxiter': 150, 'ftol': 1e-9})
    values = result.x.reshape(m, 3)
    com = fixed + preview @ (right + separation*values[:, :1] + values[:, 1:])
    return np.vstack((initial_com, com, nominal[-1])), np.r_[.5, values[:, 0], .5]

def separate_crossed_arms(model, time, base, quat, angles):
    """Pass the left palm above the right through the reference's arm crossing."""
    data = mj.MjData(model)
    jac = np.zeros((6, model.nv))
    orientation_weight = .105
    damping = .014**2
    envelope = smoothstep((time-6.80)/.32) * (1-smoothstep((time-7.76)/.30))
    arms = ((model.body('left_wrist_yaw_link').id, 15, np.array([.028,.012,.108])),
            (model.body('right_wrist_yaw_link').id, 22, np.array([.060,-.012,-.010])))
    def forward():
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)

    for step in np.flatnonzero(envelope):
        data.qpos[:] = np.r_[base[step], quat[step], angles[step]]
        for body, start, offset in arms:
            coordinates = slice(7+start,14+start)
            columns = slice(6+start,13+start)

            forward()
            original = data.qpos[coordinates].copy()
            target = data.xpos[body] + envelope[step]*offset
            orientation = data.xmat[body].reshape(3,3).copy()
            for _ in range(8):
                error = Rotation.from_matrix(
                    orientation @ data.xmat[body].reshape(3,3).T
                ).as_rotvec()
                residual = np.r_[target-data.xpos[body], orientation_weight*error]
                mj.mj_jacBody(model, data, jac[:3], jac[3:], body)
                j = jac[:,columns].copy()
                j[3:] *= orientation_weight
                regularization = damping*(original-data.qpos[coordinates])
                change = np.linalg.solve(j.T@j+damping*np.eye(7), j.T@residual+regularization)
                data.qpos[coordinates] += np.clip(change, -.15, .15)
                forward()
            angles[step,start:start+7] = data.qpos[coordinates]


class Trajectory:
    def __init__(self, model, initial):
        time = np.arange(round(FINISH / SAMPLE)+1) * SAMPLE
        with np.load(REFERENCE) as file:
            xyz = file['xyz']
            wxyz = file['wxyz']
            self.reference_names = file['body'].tolist()
            self.reference_time = file['time']
        self.reference_xyz = xyz
        self.reference_quat = wxyz
        n = len(xyz)
        last = len(time) - n

        def hold(values):
            return np.concatenate((values, np.repeat(values[-1:], last, axis=0)), axis=0)

        quat = hold(wxyz[:, 0])
        rot = Rotation.from_quat(wxyz.reshape(-1, 4), scalar_first=True)
        rot = rot.as_matrix().reshape(n, -1, 3, 3)
        angles = hold(joint_angles(rot))
        feet = hold(xyz[:, [4, 10]])
        feet[:, :, 2] = np.maximum(feet[:, :, 2], SOLE_HEIGHT)
        yaw = hold(np.arctan2(rot[:, [4,10], 1, 0], rot[:, [4,10], 0, 0]))
        initial_feet = np.array([initial.body(name).xpos.copy() for name in FOOT_NAMES])
        base_angles = Rotation.from_quat(initial.qpos[3:7], scalar_first=True).as_euler('xyz')
        swing_limits = np.tile([0., 1.], (len(time), 1))
        for side in range(2):
            moving = feet[:, side, 2] > SOLE_HEIGHT + .00005
            begins = time[np.where(~moving[:-1] & moving[1:])[0]]
            ends = time[np.where(moving[:-1] & ~moving[1:])[0] + 1]
            fade = 1 - smoothstep(time/.094)
            initial_offset = initial_feet[side, :2] - feet[0, side, :2]
            feet[:, side, :2] += fade[:, None] * initial_offset
            feet[:, side, 2] += (1-smoothstep((time-.028)/.079)) * (
                initial_feet[side,2] - SOLE_HEIGHT)
            yaw[:, side] += fade * base_angles[2]
            for start, end in zip(begins, ends):
                unload = smoothstep((time - (start-.07))/.085)
                reload = 1 - smoothstep((time - (end-.015))/.09)
                gate = unload*reload
                if side == 0:
                    swing_limits[:, 1] = np.minimum(swing_limits[:, 1], 1-gate)
                else:
                    swing_limits[:, 0] = np.maximum(swing_limits[:, 0], gate)

        approximate = mj.MjData(model)
        nominal = np.empty((len(time), 3))
        base = hold(xyz[:, 0])
        separate_crossed_arms(model, time, base, quat, angles)
        for index in range(len(time)):
            approximate.qpos[:] = np.r_[base[index], quat[index], angles[index]]
            mj.mj_kinematics(model, approximate)
            mj.mj_comPos(model, approximate)
            nominal[index] = approximate.subtree_com[1]
        nominal[:, 0] += .003
        initial_com = initial.subtree_com[1].copy()
        stable_com, alpha = optimize_com(nominal[:, :2], feet, yaw, swing_limits, initial_com[:2])
        estimated_base = base[:, :2] + stable_com - nominal[:, :2]
        nominal[:, :2] = stable_com
        base_yaw = np.arctan2(2*quat[:,0]*quat[:,3], 1-2*quat[:,3]**2)
        hip_lateral = .115 * np.column_stack((-np.sin(base_yaw), np.cos(base_yaw)))
        hip_xy = estimated_base[:, None] + hip_lateral[:, None]*np.array([1,-1])[None,:,None]
        leg_xy = np.linalg.norm(feet[:, :, :2] - hip_xy, axis=2)
        height_cap = feet[:, :, 2] + .132 + np.sqrt(np.maximum(.618**2 - leg_xy**2, .1))
        drop = np.maximum(0, base[:, 2] - height_cap.min(axis=1))
        nominal[:, 2] -= gaussian_filter1d(drop, 2.5)
        # Set the vertical target for the initial landing and subsequent recovery.
        initial_gap = np.maximum(0, initial_feet[:, 2].min() - SOLE_HEIGHT)
        nominal[:, 2] -= (.012+initial_gap*.28) * (1 - smoothstep((time-.08)/.29))
        base_rot = Rotation.from_quat(quat, scalar_first=True).as_euler('xyz')
        self.angles = CubicSpline(time, angles, bc_type='clamped')
        self.com = CubicSpline(time, nominal, bc_type='clamped')
        self.feet = CubicSpline(time, feet, bc_type='clamped')
        self.yaw = CubicSpline(time, yaw, bc_type='clamped')
        self.base_rot = CubicSpline(time, base_rot, bc_type='clamped')
        self.alpha = alpha
        self.limits = swing_limits
