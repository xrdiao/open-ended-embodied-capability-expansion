"""Feedback control of a G1 over measured planar stair treads."""

import json
import math
import os
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import numpy as np


# Unitree G1 geometry and inertial parameters from MuJoCo Menagerie.
# Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics)
# Model license: https://github.com/google-deepmind/mujoco_menagerie/blob/main/unitree_g1/LICENSE
# Joint name, parent index, axis index, offset, rotation (wxyz), mass,
# center of mass, inertial rotation (wxyz), principal moments of inertia.
LINKS = [
    ["pelvis", -1, 0, [0, 0, 0], [1, 0, 0, 0], 3.813, [0, 0, -0.07605], [1, 0, -0.000399148, 0], [0.010549, 0.0093089, 0.0079184]], 
    ["left_hip_pitch_joint", 0, 1, [0, 0.064452, -0.1027], [1, 0, 0, 0], 1.35, [0.002741, 0.047791, -0.02606], [0.954862, 0.293964, 0.0302556, 0.030122], [0.00181517, 0.00153422, 0.00116212]], 
    ["left_hip_roll_joint", 1, 0, [0, 0.052, -0.030465], [0.996179, 0, -0.0873386, 0], 1.52, [0.029812, -0.001045, -0.087934], [0.977808, -0.0000197119, 0.205576, -0.0403793], [0.00254986, 0.00241169, 0.00148755]], 
    ["left_hip_yaw_joint", 2, 2, [0.025001, 0, -0.12412], [1, 0, 0, 0], 1.702, [-0.057709, -0.010981, -0.15078], [0.600598, 0.15832, 0.223482, 0.751181], [0.00776166, 0.00717575, 0.00160139]], 
    ["left_knee_joint", 3, 1, [-0.078273, 0.0021489, -0.17734], [0.996179, 0, 0.0873386, 0], 1.932, [0.005457, 0.003964, -0.12074], [0.923418, -0.0327699, 0.0158246, 0.382067], [0.0113804, 0.0112778, 0.00146458]], 
    ["left_ankle_pitch_joint", 4, 1, [0, -0.000094445, -0.30001], [1, 0, 0, 0], 0.074, [-0.007269, 0, 0.011137], [0.603053, 0.369225, 0.369225, 0.603053], [0.0000189, 0.0000140805, 0.0000069195]], 
    ["left_ankle_roll_joint", 5, 0, [0, 0, -0.017558], [1, 0, 0, 0], 0.608, [0.026505, 0, -0.016425], [-0.000481092, 0.728482, -0.000618967, 0.685065], [0.00167218, 0.0016161, 0.000217621]], 
    ["right_hip_pitch_joint", 0, 1, [0, -0.064452, -0.1027], [1, 0, 0, 0], 1.35, [0.002741, -0.047791, -0.02606], [0.954862, -0.293964, 0.0302556, -0.030122], [0.00181517, 0.00153422, 0.00116212]], 
    ["right_hip_roll_joint", 7, 0, [0, -0.052, -0.030465], [0.996179, 0, -0.0873386, 0], 1.52, [0.029812, 0.001045, -0.087934], [0.977808, 0.0000197119, 0.205576, 0.0403793], [0.00254986, 0.00241169, 0.00148755]], 
    ["right_hip_yaw_joint", 8, 2, [0.025001, 0, -0.12412], [1, 0, 0, 0], 1.702, [-0.057709, 0.010981, -0.15078], [0.751181, 0.223482, 0.15832, 0.600598], [0.00776166, 0.00717575, 0.00160139]], 
    ["right_knee_joint", 9, 1, [-0.078273, -0.0021489, -0.17734], [0.996179, 0, 0.0873386, 0], 1.932, [0.005457, -0.003964, -0.12074], [0.923439, 0.0345276, 0.0116333, -0.382012], [0.011374, 0.0112843, 0.00146452]], 
    ["right_ankle_pitch_joint", 10, 1, [0, 0.000094445, -0.30001], [1, 0, 0, 0], 0.074, [-0.007269, 0, 0.011137], [0.603053, 0.369225, 0.369225, 0.603053], [0.0000189, 0.0000140805, 0.0000069195]], 
    ["right_ankle_roll_joint", 11, 0, [0, 0, -0.017558], [1, 0, 0, 0], 0.608, [0.026505, 0, -0.016425], [0.000481092, 0.728482, 0.000618967, 0.685065], [0.00167218, 0.0016161, 0.000217621]], 
    ["waist_yaw_joint", 0, 2, [0, 0, 0], [1, 0, 0, 0], 0.214, [0.003494, 0.000233, 0.018034], [0.289697, 0.591001, -0.337795, 0.672821], [0.000163531, 0.000107714, 0.000102205]], 
    ["waist_roll_joint", 13, 0, [-0.0039635, 0, 0.044], [1, 0, 0, 0], 0.086, [0, 0.000023, 0], [0.5, 0.5, -0.5, 0.5], [0.000008245, 0.000007079, 0.000006339]], 
    ["waist_pitch_joint", 14, 1, [0, 0, 0], [1, 0, 0, 0], 7.818, [0.00203158, 0.000339683, 0.184568], [0.999803, -0.0000603319, 0.0198256, 0.00131986], [0.121847, 0.109825, 0.0273735]], 
    ["left_shoulder_pitch_joint", 15, 1, [0.0039563, 0.10022, 0.24778], [0.990264, 0.139201, 0.0000138722, -0.0000986868], 0.718, [0, 0.035892, -0.011628], [0.654152, 0.0130458, -0.326267, 0.68225], [0.000465864, 0.000432842, 0.000406394]], 
    ["left_shoulder_roll_joint", 16, 0, [0, 0.038, -0.013831], [0.990268, -0.139172, 0, 0], 0.643, [-0.000227, 0.00727, -0.063243], [0.701256, -0.0196223, -0.00710317, 0.712604], [0.000691311, 0.000618011, 0.000388977]], 
    ["left_shoulder_yaw_joint", 17, 2, [0, 0.00624, -0.1032], [1, 0, 0, 0], 0.734, [0.010773, -0.002949, -0.072009], [0.716879, -0.0964829, -0.0679942, 0.687134], [0.00106187, 0.00103217, 0.000400661]], 
    ["left_elbow_joint", 18, 1, [0.015783, 0, -0.080518], [1, 0, 0, 0], 0.6, [0.064956, 0.004454, -0.010062], [0.541765, 0.636132, 0.388821, 0.388129], [0.000443035, 0.000421612, 0.000259353]], 
    ["left_wrist_roll_joint", 19, 0, [0.1, 0.00188791, -0.01], [1, 0, 0, 0], 0.085445, [0.0171394, 0.000537591, 4.8864e-7], [0.575338, 0.411667, -0.574906, 0.411094], [0.0000548211, 0.0000496646, 0.0000357798]], 
    ["left_wrist_pitch_joint", 20, 1, [0.038, 0, 0], [1, 0, 0, 0], 0.48405, [0.0229999, -0.00111685, -0.00111658], [0.249998, 0.661363, 0.293036, 0.643608], [0.000430353, 0.000429873, 0.000164648]], 
    ["left_wrist_yaw_joint", 21, 2, [0.046, 0, 0], [1, 0, 0, 0], 0.254576, [0.0708244, 0.000191745, 0.00161742], [0.510571, 0.526295, 0.468078, 0.493188], [0.000646113, 0.000559993, 0.000147566]], 
    ["right_shoulder_pitch_joint", 15, 1, [0.0039563, -0.10021, 0.24778], [0.990264, -0.139201, 0.0000138722, 0.0000986868], 0.718, [0, -0.035892, -0.011628], [0.68225, -0.326267, 0.0130458, 0.654152], [0.000465864, 0.000432842, 0.000406394]], 
    ["right_shoulder_roll_joint", 23, 0, [0, -0.038, -0.013831], [0.990268, 0.139172, 0, 0], 0.643, [-0.000227, -0.00727, -0.063243], [0.712604, -0.00710317, -0.0196223, 0.701256], [0.000691311, 0.000618011, 0.000388977]], 
    ["right_shoulder_yaw_joint", 24, 2, [0, -0.00624, -0.1032], [1, 0, 0, 0], 0.734, [0.010773, 0.002949, -0.072009], [0.687134, -0.0679942, -0.0964829, 0.716879], [0.00106187, 0.00103217, 0.000400661]], 
    ["right_elbow_joint", 25, 1, [0.015783, 0, -0.080518], [1, 0, 0, 0], 0.6, [0.064956, -0.004454, -0.010062], [0.388129, 0.388821, 0.636132, 0.541765], [0.000443035, 0.000421612, 0.000259353]], 
    ["right_wrist_roll_joint", 26, 0, [0.1, -0.00188791, -0.01], [1, 0, 0, 0], 0.085445, [0.0171394, -0.000537591, 4.8864e-7], [0.411667, 0.575338, -0.411094, 0.574906], [0.0000548211, 0.0000496646, 0.0000357798]], 
    ["right_wrist_pitch_joint", 27, 1, [0.038, 0, 0], [1, 0, 0, 0], 0.48405, [0.0229999, 0.00111685, -0.00111658], [0.643608, 0.293036, 0.661363, 0.249998], [0.000430353, 0.000429873, 0.000164648]], 
    ["right_wrist_yaw_joint", 28, 2, [0.046, 0, 0], [1, 0, 0, 0], 0.254576, [0.0708244, -0.000191745, 0.00161742], [0.493188, 0.468078, 0.526295, 0.510571], [0.000646113, 0.000559993, 0.000147566]], 
]

GRAVITY = np.array([0., 0., 9.81])
EYE = np.eye(3)
FOOT_LINKS = np.array([6, 12])
SOLE = np.array([0.035, 0., -0.035])
DOF = 35


def quaternion_matrix(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def skew(v):
    x, y, z = np.moveaxis(v, -1, 0)
    o = np.zeros_like(x)
    return np.stack([o, -z, y, z, o, -x, -y, x, o], axis=-1).reshape(v.shape[:-1] + (3, 3))


def rotation_about(axis, angle):
    generator = skew(EYE[axis])
    return EYE + math.sin(angle)*generator + (1 - math.cos(angle))*(generator @ generator)


def vee(rotation):
    return 0.5 * np.array([
        rotation[2, 1] - rotation[1, 2],
        rotation[0, 2] - rotation[2, 0],
        rotation[1, 0] - rotation[0, 1],
    ])


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return np.array([y*k - z*j, z*i - x*k, x*j - y*i])


class RobotModel:
    """Floating-base rigid-body dynamics in world coordinates."""

    def __init__(self, state):
        self.indices = [state["joints"].index(row[0]) for row in LINKS[1:]]
        self.inverse_indices = np.argsort(self.indices)
        self.bounds = np.array(state["bounds"])[self.indices]
        self.position = np.zeros((30, 3))
        self.rotation = np.zeros((30, 3, 3))
        self.axis = np.zeros((30, 3))
        self.omega = np.zeros((30, 3))
        self.alpha = np.zeros((30, 3))
        self.lin_bias = np.zeros((30, 3))
        self.parents = np.array([row[1] for row in LINKS])
        self.axes = [row[2] for row in LINKS]
        self.frames = np.array([quaternion_matrix(np.array(row[4])) for row in LINKS])
        self.offsets = np.array([row[3] for row in LINKS], dtype=float)
        self.masses = np.array([row[5] for row in LINKS])
        self.mass = self.masses.sum()
        self.centers = np.array([row[6] for row in LINKS])
        self.inertias = []
        for row in LINKS:
            frame = quaternion_matrix(np.array(row[7]))
            self.inertias.append((frame * np.array(row[8])) @ frame.T)
        self.inertias = np.array(self.inertias)
        self.ancestors = np.zeros((30, 30))
        for link in range(1, 30):
            self.ancestors[link] = self.ancestors[self.parents[link]]
            self.ancestors[link, link] = 1.
        self.joint_skews = np.array([skew(EYE[axis]) for axis in self.axes[1:]])
        self.joint_planes = self.joint_skews @ self.joint_skews
        self.armature = np.array([0.] * 6 + [0.01] * 29)
        self.update(state)

    def jacobians(self, points, links):
        axes = self.ancestors[links, 1:, None] * self.axis[None, 1:, :]
        jv = np.empty((len(links), 3, DOF))
        jw = np.zeros_like(jv)
        jv[:, :, :3] = EYE
        jv[:, :, 3:6] = -skew(points - self.position[0])
        jv[:, :, 6:] = np.cross(axes, points[:, None, :] - self.position[None, 1:, :]).transpose(0, 2, 1)
        jw[:, :, 3:6] = EYE
        jw[:, :, 6:] = axes.transpose(0, 2, 1)
        return jv, jw

    def update(self, state):
        q, v = np.array(state["q"]), np.array(state["v"])
        self.joint_position = q[7:][self.indices]
        self.velocity = np.r_[v[:3], quaternion_matrix(q[3:7]) @ v[3:6], v[6:][self.indices]]
        self.position[0] = q[:3]
        self.rotation[0] = quaternion_matrix(q[3:7])
        self.omega[0] = self.velocity[3:6]
        angles = self.joint_position[:, None, None]
        rotations = EYE + np.sin(angles) * self.joint_skews + (1 - np.cos(angles)) * self.joint_planes
        for link in range(1, 30):
            parent = self.parents[link]
            translation = self.rotation[parent] @ self.offsets[link]
            self.position[link] = self.position[parent] + translation
            pre_rotation = self.rotation[parent] @ self.frames[link]
            self.axis[link] = pre_rotation[:, self.axes[link]]
            self.rotation[link] = pre_rotation @ rotations[link - 1]
            parent_omega = self.omega[parent]
            relative_omega = self.axis[link] * self.velocity[link + 5]
            self.omega[link] = parent_omega + relative_omega
            self.alpha[link] = self.alpha[parent] + cross(parent_omega, relative_omega)
            self.lin_bias[link] = (self.lin_bias[parent] + cross(self.alpha[parent], translation)
                                  + cross(parent_omega, cross(parent_omega, translation)))

        com_offsets = (self.rotation @ self.centers[..., None])[..., 0]
        points = self.position + com_offsets
        jv, jw = self.jacobians(points, np.arange(30))
        self.com = self.masses @ points / self.mass
        self.com_jacobian = np.einsum("i,ijk->jk", self.masses, jv) / self.mass
        vbias = self.point_bias(np.arange(30), com_offsets)
        self.com_bias = self.masses @ vbias / self.mass
        inertia = self.rotation @ self.inertias @ self.rotation.transpose(0, 2, 1)
        flattened_v = jv.reshape(-1, DOF)
        flattened_w = jw.reshape(-1, DOF)
        self.mass_matrix = flattened_v.T @ (self.masses[:, None, None] * jv).reshape(-1, DOF)
        self.mass_matrix += flattened_w.T @ (inertia @ jw).reshape(-1, DOF)
        self.mass_matrix.flat[::DOF+1] += self.armature
        angular_momentum = (inertia @ self.omega[..., None])[..., 0]
        angular_bias = (inertia @ self.alpha[..., None])[..., 0] + np.cross(self.omega, angular_momentum)
        gravity_bias = self.masses[:, None] * (vbias + GRAVITY)
        self.bias = flattened_v.T @ gravity_bias.ravel() + flattened_w.T @ angular_bias.ravel()

        foot_offsets = self.rotation[FOOT_LINKS] @ SOLE
        self.feet = self.position[FOOT_LINKS] + foot_offsets
        self.foot_rotation = self.rotation[FOOT_LINKS]
        self.foot_jv, self.foot_jw = self.jacobians(self.feet, FOOT_LINKS)
        self.foot_vbias = self.point_bias(FOOT_LINKS, foot_offsets)
        self.foot_wbias = self.alpha[FOOT_LINKS]

    def point_bias(self, links, offsets):
        omega = self.omega[links]
        return (self.lin_bias[links] + np.cross(self.alpha[links], offsets)
                + np.cross(omega, np.cross(omega, offsets)))


class BalanceController:
    def __init__(self, robot):
        self.upper_target = robot.joint_position[12:].copy()
        self.home_feet = robot.feet.copy()
        self.home_feet[:, 2] = 0.
        self.home_com = robot.com.copy()
        self.home_com[:2] = self.home_feet.mean(axis=0)[:2]
        self.home_com[2] -= 0.04
        self.contact_moment_arm = np.array([0.024, 0.078, 0.018])

    def torque(self, robot, center, center_velocity, center_acceleration,
               feet, feet_velocity, feet_acceleration, support,
               pitch, pitch_velocity, pitch_acceleration, roll, roll_velocity, roll_acceleration):
        v = robot.velocity
        matrix = np.eye(DOF)
        rhs = np.zeros(DOF)
        matrix[:3] = robot.com_jacobian
        dv = center_velocity - robot.com_jacobian @ v
        dp = center - robot.com
        rhs[:3] = (center_acceleration + np.array([40., 45., 105.]) * dp
                   + np.array([12., 12., 17.]) * dv - robot.com_bias)
        rhs[:2] = np.clip(rhs[:2], -3., 3.)
        roll_error = vee(rotation_about(0, roll) @ robot.rotation[0].T)
        rhs[3:6] = (85. * roll_error - 16. * v[3:6]
                    + EYE[0] * (16. * roll_velocity + roll_acceleration))
        upper = self.upper_target - robot.joint_position[12:]
        rhs[18:] = 95. * upper - 15. * v[18:]
        for leg in range(2):
            row = 6 + 6 * leg
            jv, jw = robot.foot_jv[leg], robot.foot_jw[leg]
            matrix[row:row+3] = jv
            matrix[row+3:row+6] = jw
            dp = feet[leg] - robot.feet[leg]
            dv = feet_velocity[leg] - jv @ v
            rhs[row:row+3] = feet_acceleration[leg] + 180. * dp + 24. * dv - robot.foot_vbias[leg]
            reference_rotation = rotation_about(1, pitch[leg])
            rotation_error = vee(reference_rotation @ robot.foot_rotation[leg].T)
            rhs[row+3:row+6] = (170. * rotation_error - 22. * (jw @ v) - robot.foot_wbias[leg]
                                + EYE[1] * (22. * pitch_velocity[leg] + pitch_acceleration[leg]))
            if support[leg] < 0.2:
                matrix[row+3:row+6] *= 0.55
                rhs[row+3:row+6] *= 0.55
        # Solve for body, sole, and upper-joint accelerations together.
        regularizer = np.full(DOF, 0.001)
        regularizer[:6] = 1e-6
        accel = np.linalg.solve(matrix.T @ matrix + np.diag(regularizer), matrix.T @ rhs)
        forces = robot.mass_matrix @ accel + robot.bias
        # Use the unactuated base equations to distribute the ground wrench.
        ground_wrench, error = self.distribute(robot, forces[:6], support)
        for leg, wrench in enumerate(ground_wrench):
            forces -= robot.foot_jv[leg].T @ wrench[:3] + robot.foot_jw[leg].T @ wrench[3:]
        return np.clip(forces[6:], robot.bounds[:, 0], robot.bounds[:, 1]), error

    def distribute(self, robot, net, support):
        foot_arms = robot.feet - robot.position[0]
        force = net[:3].copy()
        force[2] = np.clip(force[2], 40, 650)
        force[:2] = np.clip(force[:2], -0.48 * force[2], 0.48 * force[2])
        moments = np.cross(foot_arms, force)
        desired = net[3:] - moments[1]
        difference = moments[0] - moments[1]
        weights = np.array([1., 0.35, 0.10])
        error_weight = weights * difference
        # Bias toward the scheduled load sharing while permitting balance feedback.
        sharing = 2.0
        fraction = (error_weight @ (weights * desired) + sharing * support[0]) / (error_weight @ error_weight + sharing)
        if support[0] == 0. or support[1] == 0.:
            fraction = support[0]
        else:
            fraction = np.clip(fraction, max(0., support[0] - 0.65), min(1., support[0] + 0.65))
        fractions = np.array([fraction, 1 - fraction])
        moment = desired - fraction * difference
        local_limit = self.contact_moment_arm * force[2]
        clipped = np.clip(moment, -local_limit, local_limit)
        return fractions[:, None] * np.r_[force, clipped], np.linalg.norm(moment - clipped)


STEP = 0.02


def curve(start, end, elapsed, duration):
    """Quintic trajectory with zero velocity and acceleration at both ends."""
    u = min(1., max(0., elapsed / duration))
    delta = end - start
    position = start + delta * (10*u**3 - 15*u**4 + 6*u**5)
    velocity = delta * (30*u**2 - 60*u**3 + 30*u**4) / duration
    acceleration = delta * (60*u - 180*u**2 + 120*u**3) / duration**2
    return position, velocity, acceleration


class Segment:
    def __init__(self, name, duration, center_start, center_end, feet_start,
                 feet_end, support_start, support_end, pitch_start, pitch_end, roll_start, roll_end):
        self.name = name
        self.ticks = int(round(duration / STEP))
        self.center_start = center_start.copy()
        self.center_end = center_end.copy()
        self.feet_start = feet_start.copy()
        self.feet_end = feet_end.copy()
        self.support_start = support_start.copy()
        self.support_end = support_end.copy()
        self.pitch_start = pitch_start.copy()
        self.pitch_end = pitch_end.copy()
        self.roll_start = roll_start
        self.roll_end = roll_end

    def sample(self, tick):
        elapsed = tick * STEP
        duration = self.ticks * STEP
        center = curve(self.center_start, self.center_end, elapsed, duration)
        feet = curve(self.feet_start, self.feet_end, elapsed, duration)
        support = curve(self.support_start, self.support_end, elapsed, duration)[0]
        pitch = curve(self.pitch_start, self.pitch_end, elapsed, duration)
        roll = curve(self.roll_start, self.roll_end, elapsed, duration)
        return (*center, *feet, support, *pitch, *roll)


class StairPlan:
    def __init__(self, initial, controller):
        self.feet = controller.home_feet.copy()
        self.center = controller.home_com.copy()
        self.support = np.array([0.5, 0.5])
        self.pitch = np.zeros(2)
        self.roll = 0.
        self.segments = []
        self.add("settle", 1.0)
        stairs = sorted(initial["terrain"])
        self.top = stairs[-1]
        target = max(3.72, self.top[0] + 0.28)
        pre_stair = stairs[0][0] - 0.135
        stations = []
        self.add_stations(stations, self.feet[:, 0].mean(), pre_stair, 0.)
        # Two positions on each usable tread keep riser-crossing steps short.
        for index, (edge, height) in enumerate(stairs):
            if index + 1 < len(stairs):
                next_edge = stairs[index+1][0]
                first = edge + 0.113
                last = next_edge - 0.149
                stations.append((first, height))
                if last - first > 0.07:
                    stations.append((last, height))
            else:
                stations.append((edge + 0.113, height))
        self.add_stations(stations, stations[-1][0], target, self.top[1])
        for station, (x, z) in enumerate(stations):
            for leg in range(2):
                self.step(leg, x, z, station)
        center = self.feet.mean(axis=0)
        center[2] += 0.655
        self.add("stand", 1.45, center=center, support=np.array([0.5, 0.5]), roll=0.)

    @staticmethod
    def add_stations(stations, start, end, height):
        count = max(1, math.ceil((end - start) / 0.285))
        for index in range(1, count+1):
            stations.append((start + (end-start) * index / count, height))

    def add(self, name, duration, center=None, feet=None, support=None, pitch=None, roll=None):
        new_center = self.center if center is None else center
        new_feet = self.feet if feet is None else feet
        new_support = self.support if support is None else support
        new_pitch = self.pitch if pitch is None else pitch
        new_roll = self.roll if roll is None else roll
        segment = Segment(name, duration, self.center, new_center, self.feet, new_feet,
                          self.support, new_support, self.pitch, new_pitch, self.roll, new_roll)
        self.segments.append(segment)
        self.center, self.feet, self.support = new_center, new_feet, new_support
        self.pitch, self.roll = new_pitch, new_roll

    def step(self, leg, x, z, station):
        stance = 1 - leg
        start = self.feet[leg]
        end = np.array([x, 0.104 if leg == 0 else -0.104, z])
        stance_foot = self.feet[stance]
        center = stance_foot.copy()
        swing_direction = x - stance_foot[0] + start[0] - stance_foot[0]
        center[0] += 0.030 * np.sign(swing_direction)
        center[1] *= 0.92
        center[2] += 0.628
        for foothold in (start, end):
            reach_squared = np.sum((center[:2] - foothold[:2])**2)
            center[2] = min(center[2], foothold[2] + 0.677 - 0.77 * reach_squared)
        horizontal_shift = np.linalg.norm(center[:2] - self.center[:2])
        shift_duration = max(1.45, 2.25 * np.sqrt(horizontal_shift / 0.42))
        support = np.array([0.5, 0.5])
        almost_single = np.array([0.035, 0.035])
        almost_single[stance] = 0.965
        single = np.zeros(2)
        single[stance] = 1.
        name = f"{station+1}{'L' if leg == 0 else 'R'}"
        self.add(f"{name} shift", shift_duration, center=center, support=support,
                 roll=-0.13 * np.sign(stance_foot[1]))
        self.add(f"{name} unload", 0.28, support=almost_single)

        # Lift before traversing a riser and flatten the sole during descent.
        travel_z = max(start[2], end[2]) + 0.072
        feet = self.feet.copy()
        feet[leg, 2] = travel_z
        pitch = np.zeros(2)
        pitch[leg] = 0.43 if leg == 1 else 0.30
        self.add(f"{name} lift", max(0.48, (travel_z - start[2]) * 4.3),
                 feet=feet, support=single, pitch=pitch)
        feet = self.feet.copy()
        feet[leg, :2] = end[:2]
        self.add(f"{name} swing", max(0.68, abs(end[0] - start[0]) * 2.35), feet=feet)
        feet = self.feet.copy()
        feet[leg] = end
        feet[leg, 2] -= 0.003
        self.add(f"{name} land", 0.53, feet=feet, pitch=np.zeros(2))
        self.add(f"{name} touch", 0.18, support=almost_single)


def emit(command):
    print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)


def finish(state, status, stable_seconds=0.):
    x, y, z = state["q"][:3]
    report = {
        "status": status,
        "x": x,
        "y": y,
        "z": z,
        "sim_seconds": state["t"],
        "stable_seconds": round(stable_seconds, 3),
    }
    print(json.dumps(report), file=sys.stderr)
    emit({"done": report})


def main():
    first_line = sys.stdin.readline()
    if not first_line:
        return
    initial = json.loads(first_line)
    robot = RobotModel(initial)
    controller = BalanceController(robot)
    plan = StairPlan(initial, controller)
    total = sum(segment.ticks for segment in plan.segments)
    print(f"planned {len(plan.segments)} segments in {total * STEP:.1f}s", file=sys.stderr)
    state = initial
    index = 0
    local_tick = 0
    stable_since = None
    while True:
        robot.update(state)
        segment = plan.segments[index]
        if local_tick >= segment.ticks and index < len(plan.segments) - 1:
            index += 1
            local_tick = 0
            segment = plan.segments[index]
        reference = segment.sample(local_tick)
        torque, error = controller.torque(robot, *reference)
        t = state["t"]
        p = robot.position[0]
        if local_tick == 0 and (segment.name.endswith("L shift") or segment.name == "stand"):
            print(f"{t:.2f}s {segment.name} x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f}",
                  file=sys.stderr)
        if error > 12. and round(t / STEP) % 25 == 0:
            print(f"{t:.2f}s {segment.name} contact moment limited by {error:.1f} Nm",
                  file=sys.stderr)
        top_x, top_z = plan.top
        stable = (index == len(plan.segments) - 1 and local_tick >= segment.ticks
                  and p[0] >= 3.4 and abs(p[1]) <= 0.75
                  and robot.rotation[0, 2, 2] >= 0.98
                  and np.linalg.norm(robot.velocity[:3]) < 0.06
                  and np.linalg.norm(robot.velocity[3:6]) < 0.25
                  and np.min(robot.feet[:, 0]) > top_x + 0.095
                  and np.max(np.abs(robot.feet[:, 2] - top_z)) < 0.022)
        if stable:
            if stable_since is None:
                stable_since = t
            if t - stable_since >= 1.10:
                finish(state, "success", t - stable_since)
                return
        else:
            stable_since = None
        if t >= 172 or robot.rotation[0, 2, 2] < 0.62:
            finish(state, "incomplete")
            return
        emit({"torque": torque[robot.inverse_indices].tolist()})
        line = sys.stdin.readline()
        if not line:
            return
        state = json.loads(line)
        local_tick += 1


if __name__ == "__main__":
    main()
