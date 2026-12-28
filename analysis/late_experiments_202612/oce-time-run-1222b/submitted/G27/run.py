"""Pick up, carry, and place the box using the G1 torque interface.

Locomotion weights: OpenHomie, revision 33071f79f1884bb122bd45631c8c60d61dac1eb8.
https://github.com/Sage-PhysicalAI/OpenHomie/blob/33071f79f1884bb122bd45631c8c60d61dac1eb8/HomieDeploy/deploy.onnx
"""
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from g1 import send, states

ROOT = Path(__file__).resolve().parent
DEFAULT_LEGS = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2)
POLICY_JOINTS = np.r_[0:13, 15:29]
KP = np.array([150, 150, 150, 300, 40, 40] * 2 + [180, 175, 175] + [72, 75, 50, 62, 26, 18, 18] * 2)
KD = np.array([2, 2, 2, 4, 2, 2] * 2 + [5, 5, 5] + [3.5, 3.5, 2.3, 2.2, 1.0, .75, .75] * 2)
LIMITS = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
TASK = json.loads((ROOT / "target.json").read_text())
GOAL = np.array(TASK["center_m"][:2])
BOX_HALF = np.array(TASK["box_dimensions_m"]) / 2
GRIP_HALF_WIDTH = BOX_HALF[1] - .010
REACH_HALF_WIDTH = BOX_HALF[1] + .110
OPEN_HALF_WIDTH = BOX_HALF[1] + .130
STAND_ARMS = np.array([0, .20, 0, 1, 0, 0, 0, 0, -.20, 0, 1, 0, 0, 0])


def smooth(t):
    u = np.clip(t, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def rotation(wxyz):
    return Rotation.from_quat(wxyz[[1, 2, 3, 0]]).as_matrix()


class Locomotion:
    """OpenHomie 50 Hz locomotion and pelvis-height controller."""
    def __init__(self):
        config = ort.SessionOptions()
        config.intra_op_num_threads = 1
        config.inter_op_num_threads = 1
        self.policy = ort.InferenceSession(str(ROOT / 'homie.onnx'), config,
                                           providers=['CPUExecutionProvider'])
        self.history = np.zeros((6, 76), dtype=np.float32)
        self.action = np.zeros(12)
        self.default = np.r_[DEFAULT_LEGS, np.zeros(15)]

    def targets(self, state, command, pelvis_rotation):
        q = state[8:37]
        dq = state[43:72]
        obs = np.r_[command * np.array([2, 2, .25, 1]),
                    state[40:43] * .5, -pelvis_rotation[2],
                    q[POLICY_JOINTS] - self.default,
                    dq[POLICY_JOINTS] * .05, self.action]
        self.history[:-1] = self.history[1:]
        self.history[-1] = obs
        self.action = np.clip(self.policy.run(None, {'input': self.history.reshape(1, -1)})[0][0], -100, 100)
        return DEFAULT_LEGS + 0.25 * self.action


class Arms:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / 'g1_kinematics.xml'))
        self.data = mj.MjData(self.model)
        self.palms = [self.model.site(side + '_palm').id for side in ('left', 'right')]
        self.jacobian_position = np.zeros((3, self.model.nv))
        self.jacobian_rotation = np.zeros_like(self.jacobian_position)
        self.targets = STAND_ARMS.copy()

    def solve(self, state, palm_positions, palm_rotation):
        d = self.data
        d.qpos[:] = state[1:37]
        d.qpos[22:36] = self.targets
        # Hold the observed floating base and waist fixed while the arms solve.
        for arm, palm in enumerate(self.palms):
            cols = slice(21 + 7*arm, 28 + 7*arm)
            q = d.qpos[22 + 7*arm:29 + 7*arm]
            lower, upper = self.model.jnt_range[16 + 7*arm:23 + 7*arm].T
            preference = STAND_ARMS[7*arm:7*arm+7].copy()
            preference[1] *= 2
            weights = np.array([.012, .013, .018, .015, .025, .035, .031])
            for _ in range(9):
                mj.mj_kinematics(self.model, d)
                mj.mj_comPos(self.model, d)
                current = d.site_xmat[palm].reshape(3, 3)
                angle_error = Rotation.from_matrix(palm_rotation @ current.T).as_rotvec()
                translation_error = palm_positions[arm] - d.site_xpos[palm]
                mj.mj_jacSite(self.model, d, self.jacobian_position, self.jacobian_rotation, palm)
                jacobian = np.vstack((self.jacobian_position[:, cols], .12*self.jacobian_rotation[:, cols]))
                error = np.r_[translation_error, .12*angle_error]
                penalty = np.diag(weights**2)
                lhs = jacobian.T @ jacobian + penalty + np.eye(7) * .00008
                rhs = jacobian.T @ error + penalty @ (preference - q)
                dq = np.linalg.solve(lhs, rhs)
                q[:] = np.clip(q + np.clip(dq, -.19, .19), lower + .012, upper - .012)
                if np.linalg.norm(dq) < .002:
                    break
        self.targets[:] = d.qpos[22:36]
        return self.targets


class Controller:
    def __init__(self):
        self.locomotion = Locomotion()
        self.arms = Arms()
        self.target = np.r_[DEFAULT_LEGS, np.zeros(3), STAND_ARMS]
        self.phase = 'approach'
        self.phase_time = 0.0
        self.box_start = None
        self.previous_box = None
        self.box_velocity = np.zeros(3)
        self.reached_since = None
        self.seated_since = None
        self.peak_box_height = 0.0
        self.done = False

    def begin(self, phase, t):
        print(f'{t:.2f} phase {phase}', file=sys.stderr, flush=True)
        self.phase = phase
        self.phase_time = t

    def update(self, state, index):
        t = state[0]
        if index % 10 == 0:
            rot = rotation(state[4:8])
            yaw = np.arctan2(rot[1, 0], rot[0, 0])
            base = state[1:4]
            velocity = state[37:40]
            box = state[79:82]
            box_rotation = rotation(state[82:86])
            self.peak_box_height = max(self.peak_box_height, box[2])
            if self.box_start is None:
                self.box_start = box.copy()
                self.pickup_yaw = np.arctan2(box_rotation[1, 0], box_rotation[0, 0])
            if self.previous_box is not None:
                self.box_velocity += .18 * ((box - self.previous_box) / .02 - self.box_velocity)
            self.previous_box = box.copy()
            dt = t - self.phase_time
            height = .74
            waist_pitch = 0
            speed = np.zeros(2)
            arm_blend = 0.0
            center = self.box_start.copy()
            width = REACH_HALF_WIDTH
            pitch = .54

            if self.phase == 'approach':
                desired_base = self.box_start[:2] - [.30, 0]
                e = desired_base - base[:2]
                speed = np.clip(1.8 * e - .23*velocity[:2], [-.29, -.26], [.39, .26])
                speed *= smooth((t - .35) / .55)
                # Finish on two feet before lowering the torso.
                close = abs(e[0]) < .035 and abs(e[1]) < .045 and np.linalg.norm(velocity[:2]) < .14
                if (t > 1.2 and close) or t > 6:
                    self.begin('settle', t)
            elif self.phase == 'settle':
                if dt > .8:
                    self.begin('reach', t)
            elif self.phase == 'reach':
                u = smooth(dt / 2.5)
                height = .74 - .36*u
                waist_pitch = .43*u
                center[2] = .255 + .34*(1-u)
                arm_blend = smooth(dt / 1.6)
                if dt > 2.9:
                    self.begin('grasp', t)
            elif self.phase == 'grasp':
                height = .38
                waist_pitch = .43
                center[2] = .255
                width = REACH_HALF_WIDTH - .112 * smooth(dt / 1.2)
                arm_blend = 1
                if dt > 1.6:
                    self.begin('lift', t)
            elif self.phase == 'lift':
                u = smooth(dt / 2.7)
                height = .38 + .34*u
                waist_pitch = .43 - .35*u
                center[2] = .255 + .51*u
                width = .176
                arm_blend = 1
                pitch = .54 - .39*u
                if dt > 3.4:
                    self.begin('carry', t)
                    self.carry_center = center.copy()
            elif self.phase == 'carry':
                height = .74
                waist_pitch = .08
                arm_blend = 1
                width = GRIP_HALF_WIDTH
                pitch = .15
                ahead = .39
                carry_target = np.r_[base[:2] + [ahead, 0], .765]
                carry_target[1] = .70 * base[1]
                self.carry_center += .20 * (carry_target - self.carry_center)
                center = self.carry_center.copy()
                e = GOAL - box[:2]
                if self.reached_since is None:
                    speed[0] = np.clip(1.5*(e[0] + .035), -.40, .45)
                    if abs(speed[0]) < .285 and abs(e[0] + .035) > .035:
                        speed[0] = np.copysign(.285, speed[0])
                    speed[1] = np.clip(2.0*e[1], -.24, .24)
                    speed *= smooth(dt / .8)
                    # The walking policy finishes its step after a zero command.
                    stop_margin = .025 + .34 * np.clip(self.box_velocity[0], 0, .60)
                    if e[0] <= stop_margin and abs(e[1]) < .10:
                        self.reached_since = t
                if self.reached_since is not None and t - self.reached_since > .82:
                    self.place_center = center.copy()
                    self.place_center[:2] += np.clip(.80*(GOAL - box[:2]), -.075, .075)
                    self.begin('lower', t)
                elif dt > 15:
                    self.place_center = center.copy()
                    self.begin('lower', t)
            elif self.phase == 'lower':
                u = smooth(dt / 3.3)
                height = .74 - .36*u
                waist_pitch = .08 + .35*u
                center = self.place_center.copy()
                center[0] -= .045 * u
                center[2] -= .53*u
                width = GRIP_HALF_WIDTH
                pitch = .15 + .39*u
                arm_blend = 1
                vertical_half_extent = np.abs(box_rotation[2]) @ BOX_HALF
                floor_supported = box[2] - vertical_half_extent < .010
                slow = np.linalg.norm(self.box_velocity) < .035
                if dt > 2.75 and floor_supported and slow and self.seated_since is None:
                    self.seated_since = t
                if self.seated_since is not None:
                    # Reduce side pressure while the box settles onto its base.
                    seat_time = t - self.seated_since
                    width += .022 * smooth(seat_time / .85)
                    # Guide the back edge down after the front edge takes weight.
                    level = smooth((seat_time - .9) / 1.1)
                    center[0] -= .045 * level
                    center[2] -= .028 * level
                flush = box[2] < BOX_HALF[2] + .004 and box_rotation[2, 2] > .998
                if dt > 2.8 and floor_supported and slow and (flush or dt > 5.8):
                    self.release_center = center.copy()
                    self.release_height = height
                    self.release_pitch = pitch
                    self.release_waist = waist_pitch
                    self.release_width = width
                    print(f'{t:.2f} seated center={box.round(4).tolist()} '
                          f'speed={np.linalg.norm(self.box_velocity):.4f}', file=sys.stderr)
                    self.begin('release', t)
            elif self.phase == 'release':
                center = self.release_center.copy()
                height = self.release_height
                waist_pitch = self.release_waist
                pitch = self.release_pitch
                arm_blend = 1
                width = self.release_width + (OPEN_HALF_WIDTH - self.release_width) * smooth(dt)
                if dt > 1.25:
                    self.begin('withdraw', t)
            elif self.phase == 'withdraw':
                center = self.release_center.copy()
                pitch = self.release_pitch
                u = smooth(dt / 2.7)
                height = self.release_height + (.74 - self.release_height)*u
                waist_pitch = self.release_waist*(1-u)
                center[0] -= .12*u
                center[2] += .37*u
                width = OPEN_HALF_WIDTH
                arm_blend = 1 - smooth((dt - .3) / 1.7)
                if dt > 3.9:
                    self.done = True

            heading = np.array([[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]])
            velocity_command = heading @ speed
            self.target[:12] = self.locomotion.targets(
                state, np.r_[velocity_command, np.clip(-1.8*yaw, -.6, .6), height], rot)
            self.target[12:15] = [0, 0, waist_pitch]
            self.target[15:] = STAND_ARMS
            if arm_blend > 0:
                heading_rotation = Rotation.from_euler('z', self.pickup_yaw).as_matrix()
                palm_rotation = heading_rotation @ Rotation.from_euler('y', pitch).as_matrix()
                across = heading_rotation[:, 1]
                positions = np.array([center + width*across, center - width*across])
                arms = self.arms.solve(state, positions, palm_rotation)
                self.target[15:] += arm_blend * (arms - STAND_ARMS)
        tau = KP * (self.target - state[8:37]) - KD * state[43:72]
        return np.clip(tau, -LIMITS, LIMITS)

    def log(self, state):
        data = self.arms.data
        data.qpos[:] = state[1:37]
        mj.mj_kinematics(self.arms.model, data)
        palm = data.site_xpos[self.arms.palms]
        print(f'{state[0]:.2f} B {state[1:4].round(3)} Q {state[4:8].round(3)} '
              f'X {state[79:82].round(3)} O {state[82:86].round(3)} '
              f'H {palm.round(3).tolist()} W {state[20:23].round(2)}', file=sys.stderr)

def main():
    controller = Controller()
    for index, state in enumerate(states()):
        if index % 250 == 0:
            controller.log(state)
        if controller.done or state[0] >= 44.8:
            controller.log(state)
            box = state[79:82]
            error = np.linalg.norm(box[:2] - GOAL)
            print(f'final center={box.round(5).tolist()} error={error:.5f} '
                  f'peak_height={controller.peak_box_height:.5f} '
                  f'speed={np.linalg.norm(controller.box_velocity):.5f} '
                  f'phase={controller.phase}', file=sys.stderr, flush=True)
            break
        send(controller.update(state, index))


if __name__ == '__main__':
    main()
