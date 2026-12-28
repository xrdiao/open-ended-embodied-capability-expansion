"""Plan a wrist contact using the public G1 model and onboard torso pose."""
import mujoco
import numpy as np
from scipy.optimize import least_squares


class Wrist:
    def __init__(self, side):
        self.model = mujoco.MjModel.from_xml_path('robot/g1_29dof.xml')
        self.data = mujoco.MjData(self.model)
        self.slots = slice(22, 29) if side < 0 else slice(15, 22)
        label = 'right' if side < 0 else 'left'
        self.body = self.model.body(f'{label}_wrist_yaw_link').id
        self.torso = self.model.body('torso_link').id
        joints = [self.model.joint(f'{label}_{name}_joint').id for name in (
            'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
            'wrist_roll', 'wrist_pitch', 'wrist_yaw')]
        self.address = self.model.jnt_qposadr[joints]
        self.bounds = self.model.jnt_range[joints].T + np.array([[.025], [-.025]])
        self.bounds[:, 4] = [-.67, .67]
        mujoco.mj_kinematics(self.model, self.data)
        self.torso_origin = self.data.xpos[self.torso].copy()
        self.contact = np.array([.040, side*.0025, .002])

    def pose(self, angles):
        self.data.qpos[self.address] = angles
        mujoco.mj_kinematics(self.model, self.data)
        matrix = self.data.xmat[self.body].reshape(3, 3)
        return self.data.xpos[self.body] - self.torso_origin + matrix @ self.contact, matrix[:, 0]

    def solve(self, measured, previous, goal, inward):
        def residual(angles):
            tip, direction = self.pose(angles)
            return np.r_[(tip - goal), .085*(direction - inward),
                         .009*(angles - previous)]
        start = np.clip(measured if previous is None else previous, *self.bounds)
        previous = start if previous is None else previous
        return least_squares(residual, start, bounds=self.bounds, max_nfev=25,
                             ftol=1e-4).x

