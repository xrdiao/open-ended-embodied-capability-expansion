"""Local inertial and stance-leg odometry."""

import mujoco as mj
import numpy as np


class Attitude:
    def __init__(self):
        self.quat = np.array([1., 0., 0., 0.])
        self.rotation = np.eye(3)

    def update(self, gyro, accel, dt):
        corrected = gyro.copy()
        norm = np.linalg.norm(accel)
        if 7 < norm < 12:
            corrected += .4 * np.cross(accel / norm, self.rotation[2])
        mj.mju_quatIntegrate(self.quat, corrected, dt)
        mj.mju_quat2Mat(self.rotation.ravel(), self.quat)


class Estimate:
    def __init__(self, plant):
        self.p = plant
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.height = 0.
        self.jac = np.empty((3, plant.m.nv))
        self.rot_jac = self.jac.copy()
        self.feet = [plant.m.body(f"{side}_ankle_roll_link").id for side in ("left", "right")]
        self.rotation = plant.attitude.rotation
        self.quat = plant.attitude.quat

    def update(self, forces, dt):
        p = self.p
        gyro = p.d.sensor("imu_gyro").data
        candidates, heights = [], []
        base = p.d.body("pelvis")
        transpose = base.xmat.reshape(3, 3).T
        for foot, force in zip(self.feet, forces):
            if force < 35:
                continue
            link = p.d.body(foot)
            sole = link.xpos + link.xmat.reshape(3, 3) @ [0.035, 0, -0.035]
            relative = transpose @ (sole - base.xpos)
            mj.mj_jac(p.m, p.d, self.jac, self.rot_jac, sole, foot)
            joint_velocity = transpose @ (self.jac[:, p.vadr] @ p.dq)
            candidates.append(self.rotation @ (-joint_velocity - np.cross(gyro, relative)))
            heights.append(-(self.rotation @ relative)[2])
        if candidates:
            self.velocity += .35 * (np.mean(candidates, axis=0) - self.velocity)
            self.height = float(np.mean(heights))
        else:
            self.velocity *= .9
        self.position[:2] += self.velocity[:2] * dt
        self.position[2] = self.height
