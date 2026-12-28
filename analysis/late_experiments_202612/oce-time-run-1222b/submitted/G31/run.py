"""Torque controller for the G1 box pickup, carry, and placement simulation."""

import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import json
from pathlib import Path
import sys
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from g1 import states, send

HERE = Path(__file__).resolve().parent
TARGET = json.loads((HERE / "target.json").read_text())
BOX_HALF = np.array(TARGET["box_dimensions_m"]) / 2
MASS_BOX = TARGET["box_mass_kg"]
SIDES = np.array([1., -1.])
Q0 = np.array([-.2, .15, 0, .4, -.2, -.15,
               -.2, -.15, 0, .4, -.2, .15, 0, 0, 0,
               0, .2, 0, 1, 0, 0, 0, 0, -.2, 0, 1, 0, 0, 0])
TORQUE_MAX = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
I3 = np.eye(3)


def ramp(x):
    x = np.clip(x, 0., 1.)
    return x*x*x*(10 + x*(-15 + 6*x))


def ramp_rate(x):
    x = np.clip(x, 0., 1.)
    return 30*x*x*(1-x)*(1-x)


def rot_y(angle):
    return Rotation.from_rotvec([0., angle, 0.]).as_matrix()


def orient_error(desired, current):
    return Rotation.from_matrix(desired @ current.T).as_rotvec()


def quat_matrix(wxyz):
    return Rotation.from_quat(wxyz[[1, 2, 3, 0]]).as_matrix()


class Robot:
    def __init__(self):
        self.m = mj.MjModel.from_xml_path(str(HERE / "g1_model.xml"))
        self.d = mj.MjData(self.m)
        self.next = mj.MjData(self.m)
        self.feet = [self.m.site(f"{s}_sole").id for s in ("left", "right")]
        self.hands = [self.m.site(f"{s}_palm").id for s in ("left", "right")]
        self.tau = np.zeros(29)
        self.ft_jac = np.empty((2, 6, 35))
        self.h_jac = np.empty((2, 6, 35))
        self.sub_jac = np.empty((3, 35))
        self.mass_matrix = np.empty((35, 35))
        self.pelvis = self.m.body("pelvis").id

    def update(self, obs):
        d, m = self.d, self.m
        d.qpos[:] = obs[1:37]
        d.qvel[:] = obs[37:72]
        mj.mj_forward(m, d)
        for i, site in enumerate(self.feet):
            mj.mj_jacSite(m, d, self.ft_jac[i,:3], self.ft_jac[i,3:], site)
        for i, site in enumerate(self.hands):
            mj.mj_jacSite(m, d, self.h_jac[i,:3], self.h_jac[i,3:], site)
        mj.mj_jacSubtreeCom(m, d, self.sub_jac, self.pelvis)
        mj.mj_fullM(m, self.mass_matrix, d.qM)
        self.com = d.subtree_com[self.pelvis]
        self.R = d.xmat[self.pelvis].reshape(3, 3)
        self.foot_pos = d.site_xpos[self.feet]
        self.foot_rot = d.site_xmat[self.feet].reshape(2, 3, 3)
        self.hand_pos = d.site_xpos[self.hands]
        self.hand_rot = d.site_xmat[self.hands].reshape(2, 3, 3)

    def control(self, com_xy, height, base_pitch, waist_pitch, feet, support,
                palms, hand_pitch, squeeze, load, palm_velocity=None, foot_velocity=None, com_velocity=None, lean=0., grounded=False, settling=False):
        m, d = self.m, self.d
        v = d.qvel
        q = d.qpos[7:]
        if palm_velocity is None:
            palm_velocity = np.zeros((2, 3))
        if foot_velocity is None:
            foot_velocity = np.zeros((2, 3))
        if com_velocity is None:
            com_velocity = np.zeros(2)
        A = np.zeros((18, 18))
        b = np.zeros(18)
        A[:12] = self.ft_jac.reshape(12, 35)[:, :18]
        self.next.qpos[:] = d.qpos
        mj.mj_integratePos(m, self.next.qpos, v, .001)
        mj.mj_kinematics(m, self.next)
        mj.mj_comPos(m, self.next)
        jf = np.empty((6, 35))
        for i, site in enumerate(self.feet):
            mj.mj_jacSite(m, self.next, jf[:3], jf[3:], site)
            jdv = (jf - self.ft_jac[i]) @ v * 1000
            vel = self.ft_jac[i] @ v
            rot_error = orient_error(I3, self.foot_rot[i])
            if support[i]:
                b[i*6:i*6+3] = -2.0 * vel[:3]
                b[i*6+3:i*6+6] = 26 * rot_error - 6 * vel[3:]
            else:
                b[i*6:i*6+3] = 170 * (feet[i] - self.foot_pos[i]) + 22 * (foot_velocity[i] - vel[:3])
                b[i*6+3:i*6+6] = 100 * rot_error - 16 * vel[3:]
            b[i*6:i*6+6] -= jdv
        # The payload shifts the projected center of mass toward the hands.
        payload_mass = load * MASS_BOX
        robot_mass = m.body_subtreemass[self.pelvis]
        composite = (robot_mass * self.com + payload_mass * self.hand_pos.mean(axis=0)) / (robot_mass + payload_mass)
        composite_jac = (robot_mass * self.sub_jac + payload_mass * self.h_jac[:,:3].mean(axis=0)) / (robot_mass + payload_mass)
        A[12:14] = composite_jac[:2, :18]
        A[14, 2] = 1.
        A[15:18, 3:6] = self.R
        b[12:14] = np.clip(85 * (com_xy - composite[:2]) - 18*(composite_jac[:2] @ v - com_velocity), -3., 3.)
        b[14] = np.clip(110*(height - d.qpos[2]) - 20*v[2], -6., 6.)
        b[15:18] = 110 * orient_error(Rotation.from_euler("xy", [-.035*lean, base_pitch]).as_matrix(), self.R) - 19 * (self.R @ v[3:6])

        accel = np.zeros(35)
        waist_goal = np.array([0., -.30*lean, waist_pitch])
        accel[18:21] = np.clip(190 * (waist_goal - q[12:15]) - 24*v[18:21], -120, 120)
        b[12:14] -= composite_jac[:2, 18:21] @ accel[18:21]
        w = np.array([1., 1., 1., .19, .19, .19]*2 + [1.5, 1.5, .8, .25, .25, .25])
        a = A * w[:,None]
        penalty = np.r_[[.0002]*6, [.0004,.0005,.0005,.0014,.0004,.0007]*2]
        hessian = a.T@a + np.diag(penalty)
        rhs = a.T @ (b*w)
        desired_acc = np.linalg.solve(hessian, rhs)
        # A short-horizon position bound keeps the swing knee out of singular extension.
        lower = np.r_[[-90.]*6, [-100.]*12]
        upper = -lower
        lo_pos = m.jnt_range[1:13,0] + .012
        hi_pos = m.jnt_range[1:13,1] - .012
        lo_pos[[3,9]] = .27
        lower[6:] = np.maximum(lower[6:], np.minimum(85., 190*(lo_pos-q[:12])-25*v[6:18]))
        upper[6:] = np.minimum(upper[6:], np.maximum(-85., 190*(hi_pos-q[:12])-25*v[6:18]))
        # Fix active joint bounds and resolve the coupled floating-base acceleration.
        active = np.zeros(18, dtype=bool)
        for _ in range(5):
            violates = (desired_acc < lower) | (desired_acc > upper)
            new = violates & ~active
            if not np.any(new):
                break
            desired_acc[new] = np.clip(desired_acc[new], lower[new], upper[new])
            active |= new
            free = ~active
            desired_acc[free] = np.linalg.solve(hessian[np.ix_(free,free)],
                rhs[free] - hessian[np.ix_(free,active)] @ desired_acc[active])
        accel[:18] = np.clip(desired_acc, lower, upper)

        generalized = self.mass_matrix @ accel + d.qfrc_bias - d.qfrc_passive
        if load > 0:
            generalized += self.h_jac[:,:3].sum(axis=0).T @ [0., 0., payload_mass * 9.81 * .5]
        force = generalized[:3].copy()
        moment_base = self.R @ generalized[3:6]
        pos = self.foot_pos.copy()
        pos[:,2] = 0.
        if support[0] and support[1]:
            moment_ground = moment_base + np.cross(d.qpos[:3], force)
            cop_y = moment_ground[0] / max(75., force[2])
            span = max(.10, pos[0,1] - pos[1,1])
            left = np.clip((cop_y - pos[1,1]) / span, .035, .965)
            fractions = np.array([left, 1.-left])
        else:
            fractions = np.asarray(support, dtype=float)
        center = fractions @ pos
        moment = moment_base - np.cross(center - d.qpos[:3], force)
        for i in range(2):
            # Express the residual support moment at the sole site.
            sub_moment = moment + np.cross(pos[i] - self.foot_pos[i], force)
            wrench = fractions[i] * np.r_[force, sub_moment]
            generalized -= self.ft_jac[i].T @ wrench

        tau = generalized[6:].copy()
        if palms is None:
            tau[15:] += np.tile([55, 45, 35, 35, 14, 12, 10], 2) * (Q0[15:] - q[15:]) - np.tile([4, 3, 2.5, 2.5, .9, .7, .7],2)*v[21:]
        else:
            for i in range(2):
                start = 21 + 7*i
                joint = slice(start, start+7)
                motor = slice(start-6, start+1)
                jac = self.h_jac[i][:, joint]
                hv = self.h_jac[i] @ v
                force = np.clip(np.array([470., 510., 530.]) * (palms[i] - self.hand_pos[i]) +
                                np.array([19., 20., 19.])*(palm_velocity[i]-hv[:3]), -65, 65)
                if grounded:
                    force[2] = np.clip(force[2], -3., 1.)
                if settling:
                    force[:2] = np.clip(force[:2], -5., 5.)
                    force[2] = min(force[2], .35)
                force[1] -= SIDES[i] * squeeze
                desired = rot_y(hand_pitch) if np.isscalar(hand_pitch) else hand_pitch[i]
                moment = np.array([8., 7., 7.]) * orient_error(desired, self.hand_rot[i]) - np.array([.55, .45, .45]) * hv[3:]
                if grounded:
                    moment *= .42
                if settling:
                    moment *= .42
                null = np.eye(7) - jac.T @ np.linalg.solve(jac@jac.T + .0003*np.eye(6), jac)
                regularize = np.clip(np.array([4., 5., 4., 4., 2., 2., 2.]) * (Q0[motor]-q[motor]), -3., 3.)
                tau[motor] += jac.T @ np.r_[force, moment] + null @ regularize
        self.tau[:] = np.clip(tau, -TORQUE_MAX, TORQUE_MAX)
        return self.tau


class Walk:
    TRANSFER = 1.68
    SWING = 1.06

    def __init__(self, feet, distance):
        self.vertices = [feet.copy()]
        self.shifts = [feet[:,:2].mean(axis=0)]
        self.leans = [0.]
        self.starts = [0.]
        for i, distance_fraction in enumerate([.14, .29, .44, .59, .74, .89, 1., 1.]):
            swing = i % 2
            stance = 1 - swing
            last = self.vertices[-1]
            new = last.copy()
            new[swing, 0] = feet[swing, 0] + distance * distance_fraction
            new[swing, 1] = SIDES[swing] * (.088 if i < 2 else .107)
            self.vertices.append(new)
            shift = last[stance,:2].copy()
            shift[1] -= SIDES[stance] * .006
            self.shifts.append(shift)
            self.leans.append(SIDES[stance])
            self.starts.append(self.starts[-1] + self.TRANSFER + self.SWING)
        self.shifts.append(self.vertices[-1][:,:2].mean(axis=0))
        self.leans.append(0.)
        self.duration = self.starts[-1] + self.TRANSFER

    def sample(self, time):
        i = int(np.clip(np.searchsorted(self.starts, time, side="right")-1, 0, len(self.vertices)-1))
        elapsed = time - self.starts[i]
        feet = self.vertices[i].copy()
        foot_velocity = np.zeros((2, 3))
        support = [True, True]
        shift = self.shifts[i+1] - self.shifts[i]
        fraction = elapsed / self.TRANSFER
        com = self.shifts[i] + shift*ramp(fraction)
        com_velocity = shift*ramp_rate(fraction) / self.TRANSFER
        if elapsed > self.TRANSFER and i+1 < len(self.vertices):
            swing = i%2
            travel = self.SWING - .20
            u = np.clip((elapsed-self.TRANSFER)/travel, 0., 1.)
            delta = self.vertices[i+1][swing] - feet[swing]
            feet[swing] += delta*ramp(u)
            feet[swing,2] += .072*np.sin(np.pi*u)**2 - .013*ramp(u)
            foot_velocity[swing] = delta*ramp_rate(u)/travel
            foot_velocity[swing,2] += (.072*np.pi*np.sin(2*np.pi*u) - .013*ramp_rate(u))/travel
            support[swing] = False
        lean = self.leans[i] + (self.leans[i+1] - self.leans[i])*ramp(fraction)
        return feet, support, foot_velocity, com, com_velocity, lean


class Task:
    def __init__(self, obs):
        self.robot = Robot()
        self.robot.update(obs)
        self.initial_box = obs[79:82].copy()
        self.feet = self.robot.foot_pos.copy()
        self.feet[:,2] = 0.
        self.cop = self.feet[:,:2].mean(axis=0)
        self.initial_hand = self.robot.hand_pos.copy()
        self.next_log = 0.
        self.peak_box_height = self.initial_box[2]
        self.final_time = 44.7
        self.walk = None
        self.touchdown = None
        self.release_time = None
        self.release_palms = None
        self.settled_since = None
        self.box_previous = self.initial_box.copy()
        self.box_speed = np.zeros(3)

    def command(self, obs):
        r = self.robot
        t = obs[0]
        r.update(obs)
        if t < .17:
            self.feet = r.foot_pos.copy()
            self.feet[:,2] = 0.
            self.cop = self.feet[:,:2].mean(axis=0)
        if self.walk is None and t >= 9.0:
            self.feet = r.foot_pos.copy()
            self.feet[:,2] = 0.
            self.walk = Walk(self.feet, TARGET["center_m"][0] - self.initial_box[0])
        squat = ramp((t-1.4)/2.6)
        close = ramp((t-4.)/1.0)
        lift = ramp((t-5.6)/3.0)
        feet, support, fv, com, cv = self.feet, [True, True], np.zeros((2,3)), self.cop, np.zeros(2)
        lean = 0.
        placement = 0.
        extra = -1.
        if self.walk is not None:
            feet, support, fv, com, cv, lean = self.walk.sample(t-9.0)
            extra = t-9.0-self.walk.duration
            placement = ramp((extra-.25)/3.1)

        crouch = squat*(1-lift) + placement
        carry = lift*(1-placement)
        z = .757 + (.428-.757)*crouch - .079*carry
        pitch = .05+.31*crouch+.035*carry
        waist = .03+.46*crouch+.12*carry
        box = self.initial_box.copy()
        box[:2] += (com-self.cop)*np.array([1., .88])
        box[2] += .430*(lift-placement)
        palm = np.tile(box + np.array([-.035, 0, .117]), (2,1))
        palm[:,1] += SIDES * (.245-.037*close)
        arm_start = ramp((t-1.4)/2.6)
        palm = self.initial_hand + (palm - self.initial_hand)*arm_start
        hand_angle = .52 + .48*crouch
        palm_velocity = np.zeros((2,3))
        palm_velocity[:,:2] = cv * np.array([1.,.88])
        squeeze = 21. * close
        load = close * lift

        measured_box = obs[79:82]
        self.peak_box_height = max(self.peak_box_height, measured_box[2])
        # Follow the box side planes as the payload shifts between steps.
        follow = ramp((t-7.0)/1.9)
        if follow > 0. and self.touchdown is None:
            rotation = quat_matrix(obs[82:86])
            if measured_box[2] > .23:
                normal = I3[:,1] + .76 * follow * (rotation[:,1] - I3[:,1])
                normal /= np.linalg.norm(normal)
                palm += ((normal - I3[:,1]) * (.245-.037*close))[None,:] * SIDES[:,None]
                palm[:,1] += .55 * follow * np.clip(measured_box[1] - box[1], -.045, .045)
                palm[:,2] -= .80 * follow * np.clip(palm[:,2] - measured_box[2] - .139, 0., .085)
                x_axis = rot_y(hand_angle)[:,0]
                x_axis -= (x_axis @ normal) * normal
                x_axis /= np.linalg.norm(x_axis)
                hand_angle = np.tile(np.column_stack((x_axis, normal, np.cross(x_axis, normal))), (2,1,1))
        self.box_speed += .05*((measured_box - self.box_previous)/.002 - self.box_speed)
        self.box_previous[:] = measured_box
        if extra > .8:
            box_rotation = quat_matrix(obs[82:86])
            clearance = measured_box[2] - np.abs(box_rotation[2]) @ BOX_HALF
            in_zone = np.linalg.norm(measured_box[:2] - TARGET["center_m"][:2]) < TARGET["radius_m"]
            if self.touchdown is None and clearance < .010 and in_zone:
                local_palms = (r.hand_pos - measured_box) @ box_rotation
                local_hand_rotation = box_rotation.T @ r.hand_rot
                self.touchdown = (t, local_palms, local_hand_rotation, obs[3], pitch, waist)
                print(f"{t:.2f} touchdown at {np.round(measured_box,3)}", file=sys.stderr, flush=True)
        if self.touchdown is not None:
            # Stop the descent and follow the box as its full base settles onto the floor.
            contact_t, local_palms, local_rot, contact_z, pitch, waist = self.touchdown
            after = t-contact_t
            palm = measured_box + local_palms @ box_rotation.T
            palm[:,2] -= .012*ramp(after/.30)
            hand_angle = box_rotation @ local_rot
            z = contact_z + .012*ramp(after/.55)
            load = 1.-ramp(after/.22)
            squeeze *= 1.-.85*ramp(after/.37)
            settled = (clearance < .004 and measured_box[2] < BOX_HALF[2]+.008
                       and box_rotation[2,2] > .996 and np.linalg.norm(self.box_speed) < .035)
            if settled:
                if self.settled_since is None:
                    self.settled_since = t
            else:
                self.settled_since = None
            if self.release_time is None and self.settled_since is not None and t-self.settled_since > .33:
                self.release_time = t
                self.release_palms = r.hand_pos.copy()
                print(f"{t:.2f} releasing settled box at {np.round(measured_box,3)}", file=sys.stderr, flush=True)
            if self.release_time is not None:
                palm = self.release_palms.copy()
                elapsed = t-self.release_time
                release = ramp(elapsed/.72)
                squeeze *= 1.-release
                palm[:,1] += SIDES * .114*release
                retract = ramp((elapsed-.78)/1.4)
                palm[:,0] -= .145*retract
                palm[:,2] += .22*retract
                stand = ramp((elapsed-.95)/2.6)
                z += (.757-z)*stand
                pitch += (.05-pitch)*stand
                waist += (.03-waist)*stand
                if retract == 1.:
                    palm = None
                self.final_time = min(self.final_time, self.release_time+5.0)

        tau = r.control(com, z, pitch, waist, feet, support,
                        palm if t >= 1.4 else None, hand_angle,
                        squeeze, load, palm_velocity, fv, cv, lean,
                        grounded=self.touchdown is not None,
                        settling=self.touchdown is not None and self.release_time is None)
        reg = np.array([140,120,90,170,55,55]*2+[95,70,70]+[50,45,40,35,18,15,15]*2)
        dam = np.array([6.,5.,4.,7.,3.,3.]*2+[5.,4.,4.]+[3.,3.,2.5,2.5,1.,.8,.8]*2)
        start = ramp((t-.06)/.24)
        tau = start*tau + (1-start)*(reg*(Q0-obs[8:37])-dam*obs[43:72])
        if t >= self.next_log:
            self.next_log += 2.0
            print(f"{t:5.2f} s, pelvis {np.round(obs[1:4],3)}, box {np.round(measured_box,3)}",
                  file=sys.stderr, flush=True)
        return np.clip(tau, -TORQUE_MAX, TORQUE_MAX)


def main():
    task = None
    for obs in states():
        if task is None:
            task = Task(obs)
        if obs[0] >= task.final_time or obs[3] < .24:
            task.robot.update(obs)
            center = obs[79:82]
            distance = np.linalg.norm(center[:2] - TARGET["center_m"][:2])
            box_rotation = quat_matrix(obs[82:86])
            local_palms = (task.robot.hand_pos - center) @ box_rotation
            clearances = np.linalg.norm(np.maximum(np.abs(local_palms) - BOX_HALF, 0.), axis=1)
            lift = task.peak_box_height - task.initial_box[2]
            print(f"Final box {np.round(center, 5)}, marker error {distance:.3f} m, "
                  f"peak lift {lift:.3f} m, palm clearances {np.round(clearances, 3)} m, "
                  f"box speed {np.linalg.norm(task.box_speed):.4f} m/s",
                  file=sys.stderr, flush=True)
            break
        send(task.command(obs))


if __name__ == "__main__":
    main()
