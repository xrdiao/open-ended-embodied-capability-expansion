"""Torque control for the simulated G1 box transfer."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from g1 import send, states
from homie_control import Homie
from walk_control import KD, KP, LIMIT, Walker
from whole_body import Robot, Stance, yaw_of


def smooth(value):
    value = float(np.clip(value, 0, 1))
    return value*value*(3-2*value)


def interpolate(a, b, fraction):
    return a+(b-a)*fraction


def planar_rotation(yaw):
    return Rotation.from_euler('z', yaw).as_matrix()


class Transfer:
    def __init__(self):
        self.robot = Robot()
        self.walker = Walker()
        with Path(__file__).with_name('target.json').open() as file:
            target = json.load(file)
        self.marker = np.array(target['center_m'][:2])
        self.radius = target['radius_m']
        self.box_dimensions = np.array(target['box_dimensions_m'])
        self.goal_height = self.box_dimensions[2]*.5
        self.phase = 'settle'
        self.phase_time = 0.
        self.stance = None
        self.reference = None
        self.walk_reference = np.zeros(29)
        self.previous_box = None
        self.box_velocity = np.zeros(3)
        self.stable_ground_time = 0.
        self.stable_feet_time = 0.
        self.rest_time = 0.
        self.frame = 0
        self.pick_height = .462
        self.pick_pitch = .52
        self.pick_waist = .48
        self.hold_height = .746
        self.hold_pitch = .018
        self.hold_waist = .025
        self.carry_z = .583
        self.carry_offset = .457
        self.rear_grip_offset = -.043
        self.grip_height = .057
        self.hold_grip_pitch = .57
        self.pick_grip_pitch = 1.30

    def start(self, phase, time):
        self.phase = phase
        self.phase_time = time
        print(f'{time:.2f} {phase}', file=sys.stderr, flush=True)

    def stand_policy(self, state, rotation, command):
        if self.frame % 10 == 0:
            self.walk_reference = self.walker.update(state, rotation, command)
        return KP*(self.walk_reference-state[8:37])-KD*state[43:72]

    def set_stance(self, state, time, phase):
        self.stance = Stance(self.robot)
        self.base_height = state[3]
        self.base_pitch = Rotation.from_quat(state[4:8],scalar_first=True).as_euler('xyz')[1]
        self.base_waist = state[22]
        self.base_com = self.robot.data.subtree_com[1,:2].copy()
        self.preferred_com = self.stance.com_xy.copy()
        self.stance.com_xy = self.base_com.copy()
        self.anchor = state[79:82].copy()
        self.anchor_yaw = yaw_of(Rotation.from_quat(state[82:86],scalar_first=True).as_matrix())
        self.start_palms = self.robot.data.site_xpos[self.robot.hands].copy()
        self.start_rotations = self.robot.data.site_xmat[self.robot.hands].reshape(2,3,3).copy()
        self.reference = state[23:37].copy()
        self.start_reference = self.reference.copy()
        self.start(phase,time)

    def hand_targets(self, center, yaw, pitch, gap, fraction=1.):
        rotation = planar_rotation(yaw)
        # The unloaded palm targets are inside the faces to preload the grasp.
        closed = self.box_dimensions[1]*.5-.021
        width = interpolate(closed+.095,closed,gap)
        offsets = np.array([[self.rear_grip_offset,width,self.grip_height],
                            [self.rear_grip_offset,-width,self.grip_height]])
        positions = center+offsets@rotation.T
        orientation = rotation@Rotation.from_euler('y',pitch).as_matrix()
        orientations = [orientation, orientation]
        if fraction < 1:
            positions = interpolate(self.start_palms, positions, fraction)
            for i in range(2):
                delta = Rotation.from_matrix(orientation@self.start_rotations[i].T).as_rotvec()
                orientations[i] = Rotation.from_rotvec(fraction*delta).as_matrix()@self.start_rotations[i]
        if self.frame % 5 == 0:
            preferred = np.array([-1.22,.22,1.34,.65,1.12,.25,-.80])
            preferred = np.r_[preferred,preferred*[1,-1,-1,1,-1,1,-1]]
            self.reference = self.robot.arm_ik(positions,orientations,self.reference,
                                               interpolate(self.start_reference,preferred,fraction))
        return rotation

    def hands(self, rotation, squeeze, lift):
        force = np.array([[0.,-squeeze,lift],[0.,squeeze,lift]])@rotation.T
        return self.robot.arm_command(self.reference,force)

    def carry_center(self, state, yaw):
        center = state[1:4]+planar_rotation(yaw)@np.array([self.carry_offset,0.,self.carry_z-self.hold_height])
        deviation = state[79:82]-center
        center[:2] += np.clip(.65*deviation[:2],-.035,.035)
        return center

    def update(self, state):
        time = state[0]
        elapsed = time-self.phase_time
        box = state[79:82]
        if self.previous_box is not None:
            self.box_velocity += .055*((box-self.previous_box)/.002-self.box_velocity)
        self.previous_box = box.copy()
        rot = Rotation.from_quat(state[4:8],scalar_first=True).as_matrix()
        yaw = yaw_of(rot)
        self.robot.observe(state)

        if self.phase == 'settle':
            torque = self.stand_policy(state, rot, np.array([0.,np.clip(-1.5*state[2],-.2,.2),
                                                    np.clip(-2*yaw,-.3,.3)]))
            if elapsed >= 2.:
                self.set_stance(state,time,'pick')

        elif self.phase == 'pick':
            down = smooth(elapsed/2.5)
            reach = smooth((elapsed-.25)/2.3)
            grip = smooth((elapsed-2.7)/.55)
            rise = smooth((elapsed-3.35)/2.85)
            straight = smooth((elapsed-4.8)/1.45)
            self.stance.com_xy = interpolate(self.base_com,self.preferred_com+[.024-.012*straight,0.],
                                             smooth(elapsed/.75))
            height = interpolate(interpolate(self.base_height,self.pick_height,down),self.hold_height,rise)
            pitch = interpolate(interpolate(self.base_pitch,self.pick_pitch,down),self.hold_pitch,rise)
            waist = interpolate(interpolate(self.base_waist,self.pick_waist,down),self.hold_waist,rise)
            center = self.anchor.copy()
            center[2] = interpolate(self.anchor[2],self.carry_z,rise)
            carry_world = state[1:4]+planar_rotation(self.stance.yaw)@np.array([self.carry_offset,0.,0.])
            center[:2] = interpolate(center[:2],carry_world[:2],straight)
            center[:2] += grip*np.clip(.22*(box[:2]-center[:2]),-.02,.02)
            orient = interpolate(self.pick_grip_pitch,self.hold_grip_pitch,rise)
            hand_frame = self.hand_targets(center,self.anchor_yaw,orient,grip,reach)
            arm,external = self.hands(hand_frame,21.*grip,5.*rise)
            torque = self.stance.control(height,pitch,np.r_[0.,0.,waist,self.reference],arm,external)
            if elapsed >= 6.75 and box[2] > self.goal_height+.15:
                self.homie = Homie()
                self.start('transfer',time)
            elif elapsed >= 8.5 and box[2] <= self.goal_height+.15:
                self.start('halt',time)

        elif self.phase in ('transfer','brake'):
            center = self.carry_center(state,yaw)
            hand_frame = self.hand_targets(center,yaw,self.hold_grip_pitch,1.)
            arm,external = self.hands(hand_frame,23.,5.5)
            offset = self.marker-box[:2]
            local = rot[:2,:2].T@offset
            blend = smooth(elapsed/.45) if self.phase == 'transfer' else 1.
            if self.phase == 'transfer':
                speed = np.clip(local[0]*1.3,.235,.28)*smooth((elapsed-.55)/1.25)
                lateral = np.clip(1.7*local[1],-.26,.26)
            else:
                speed, lateral = 0.,0.
            command = np.array([speed,lateral,np.clip(-1.9*yaw,-.33,.33)])
            if self.frame % 10 == 0:
                self.homie.update(state,rot,command)
            waist = np.array([100.,145.,148.])*(np.array([0.,0.,self.hold_waist])-state[20:23])-7.*state[55:58]
            walking = np.r_[self.homie.torque(state),waist,arm]
            if blend < 1.:
                stationary = self.stance.control(self.hold_height,self.hold_pitch,
                                                 np.r_[0.,0.,self.hold_waist,self.reference],arm,external)
                torque = interpolate(stationary,walking,blend)
            else:
                torque = walking
            # Allow for the change in the pelvis position when the gait stops.
            stop_offset = offset[0] - .12 * max(0., self.box_velocity[0])
            if self.phase == 'transfer' and (stop_offset < -.080 or elapsed > 13.):
                self.start('brake',time)
            elif self.phase == 'brake':
                feet_height = self.robot.data.site_xpos[self.robot.feet,2]
                if np.max(feet_height) < .014 and np.linalg.norm(state[37:39]) < .065:
                    self.stable_feet_time += .002
                else:
                    self.stable_feet_time = 0.
                if (elapsed > 1.30 and self.stable_feet_time > .23) or elapsed > 2.7:
                    self.set_stance(state,time,'lower')
                    self.lower_start_torque = walking.copy()

        elif self.phase == 'lower':
            down = smooth(elapsed/2.85)
            center = self.anchor.copy()
            desired_delta = np.clip(self.marker-self.anchor[:2],-.071,.071)
            center[:2] += down*desired_delta
            center[2] = interpolate(self.anchor[2],self.goal_height-.009,down)
            pitch = interpolate(self.base_pitch,self.pick_pitch,down)
            waist = interpolate(self.base_waist,self.pick_waist,down)
            height = interpolate(self.base_height,self.pick_height,down)
            self.stance.com_xy = interpolate(self.base_com,self.preferred_com+[.023,0.],smooth(elapsed/2.3))
            gap = 1.
            squeeze = 22.-7.*smooth((elapsed-2.4)/.65)
            lift = 4.*(1.-down)
            box_rotation = Rotation.from_quat(state[82:86],scalar_first=True).as_matrix()
            box_bottom = box[2] - np.abs(box_rotation[2])@(self.box_dimensions*.5)
            if elapsed > 2.15 and box_bottom < .013 and np.linalg.norm(self.box_velocity) < .075:
                self.stable_ground_time += .002
            else:
                self.stable_ground_time = 0.
            if self.stable_ground_time >= .15 or (elapsed > 3.0 and box_bottom < .012):
                self.lower_center = center.copy()
                self.lower_angles = (height,pitch,waist)
                self.start('release',time)
            hand_frame = self.hand_targets(center,self.anchor_yaw,interpolate(self.hold_grip_pitch,self.pick_grip_pitch,down),gap,smooth(elapsed/.7))
            arm,external = self.hands(hand_frame,squeeze,lift)
            torque = self.stance.control(height,pitch,np.r_[0.,0.,waist,self.reference],arm,external)
            torque = interpolate(self.lower_start_torque,torque,smooth(elapsed/.35))

        elif self.phase == 'release':
            release = smooth(elapsed/.65)
            retreat = smooth((elapsed-.7)/1.25)
            stand = smooth((elapsed-1.35)/1.9)
            center = self.lower_center.copy()
            center[0] -= .09*retreat
            center[2] += .34*retreat
            hand_frame = self.hand_targets(center,self.anchor_yaw,interpolate(self.pick_grip_pitch,.9,retreat),1.-release)
            arm,external = self.hands(hand_frame,16.*(1.-release),0.)
            height,pitch,waist = interpolate(np.array(self.lower_angles),np.array([self.hold_height,0.,0.]),stand)
            self.stance.com_xy = self.preferred_com+[.024*(1.-stand),0.]
            torque = self.stance.control(height,pitch,np.r_[0.,0.,waist,self.reference],arm,external)
            distance = np.linalg.norm(box[:2]-self.marker)
            upright = Rotation.from_quat(state[82:86],scalar_first=True).as_matrix()[2,2] > .995
            at_rest = (abs(box[2]-self.goal_height) < .006 and upright
                       and np.linalg.norm(self.box_velocity) < .02)
            self.rest_time = self.rest_time + .002 if at_rest else 0.
            if elapsed > 3.75 and self.rest_time >= .35 and distance <= self.radius:
                print(f'box at rest {box.tolist()}, marker distance {distance:.3f} m',
                      file=sys.stderr, flush=True)
                self.start('done', time)
            elif elapsed > 6.:
                print(f'placement not confirmed, marker distance {distance:.3f} m',
                      file=sys.stderr, flush=True)
                self.start('halt', time)

        else:
            return None

        if self.frame%250 == 0:
            print(f'{time:.2f}', self.phase, np.round(state[1:4],3), np.round(box,3),
                  file=sys.stderr,flush=True)
        self.frame += 1
        return np.clip(torque,-LIMIT,LIMIT)


def main():
    controller = Transfer()
    for state in states():
        torque = controller.update(state)
        if torque is None:
            break
        send(torque)


if __name__ == '__main__':
    main()
