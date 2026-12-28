"""Torque controller for bimanual pickup, transport, and placement in the G1 scene."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

from pathlib import Path
import json
import sys

import mujoco as mj
import numpy as np
from scipy.linalg import solve
from scipy.spatial.transform import Rotation

from g1 import states, send
from walking import Walking


HERE = Path(__file__).resolve().parent
TARGET = json.loads((HERE / "target.json").read_text())
SIDE = np.array([1, -1])
DT = 0.002
CONTROL_DT = 0.006
EFFORT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + ([25] * 5 + [5, 5]) * 2)
IDENTITY = np.eye(3)


def smooth(x):
    x = np.clip(x, 0., 1.)
    return x**3 * (10. + x * (-15. + 6. * x))


def blend(a, b, f):
    return a + (b - a) * f


def ori_error(desired, actual):
    return Rotation.from_matrix(desired @ actual.T).as_rotvec()


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


class Kinematics:
    def __init__(self, m):
        self.m = m
        self.d = mj.MjData(m)
        self.feet = [m.site(side + "_sole").id for side in ("left", "right")]
        self.hands = [m.site(side + "_palm").id for side in ("left", "right")]
        self.torso = m.body("torso_link").id

    def update(self, pose, velocity=None):
        self.d.qpos[:] = pose
        if velocity is None:
            mj.mj_kinematics(self.m, self.d)
            mj.mj_comPos(self.m, self.d)
        else:
            self.d.qvel[:] = velocity
            mj.mj_fwdPosition(self.m, self.d)
            mj.mj_fwdVelocity(self.m, self.d)

    def site(self, site):
        d = self.d.site(site)
        return d.xpos, d.xmat.reshape(3, 3)

    def site_jac(self, site):
        jac = np.empty((6, self.m.nv))
        mj.mj_jacSite(self.m, self.d, jac[:3], jac[3:], site)
        return jac

    def site_bias(self, site):
        jac = np.empty((6, self.m.nv))
        mj.mj_jacDot(self.m, self.d, jac[:3], jac[3:], self.d.site(site).xpos, self.m.site_bodyid[site])
        return jac @ self.d.qvel

    def com_jac(self):
        jac = np.empty((3, self.m.nv))
        mj.mj_jacSubtreeCom(self.m, self.d, jac, 1)
        return jac


class Reference:
    """Damped whole-body IK with fixed feet, COM, and hand pose targets."""

    def __init__(self, m, s):
        self.k = Kinematics(m)
        self.pose = s[1:37].copy()
        self.rest = self.pose[7:].copy()
        self.lower = m.jnt_range[1:, 0] + .012
        self.upper = m.jnt_range[1:, 1] - .012

    def step(self, feet, com_xy, z, lean, pitch, hands, hand_weight):
        k, m = self.k, self.k.m
        base_rot = rot_y(lean)
        torso_rot = rot_y(pitch)
        rest = self.rest.copy()
        rest[14] = pitch - lean
        rest[1:12:6] = [.08, -.08]
        eye = np.eye(m.nv)
        damping = eye * .002
        for _ in range(3):
            k.update(self.pose)
            mats, vals = [], []

            def add(jac, error, weight):
                mats.append(jac * weight)
                vals.append(error * weight)

            for site, target in zip(k.feet, feet):
                p, r = k.site(site)
                jac = k.site_jac(site)
                add(jac[:3], target - p, 12.)
                add(jac[3:], ori_error(IDENTITY, r), 2.4)
            add(k.com_jac()[:2], com_xy - k.d.subtree_com[1, :2], 4.5)
            add(eye[2:3], np.array([z - self.pose[2]]), 1.5)
            current_base = Rotation.from_quat(self.pose[3:7], scalar_first=True).as_matrix()
            add(eye[3:6], current_base.T @ ori_error(base_rot, current_base), .42)
            jac = np.empty((3, m.nv))
            mj.mj_jacBody(m, k.d, None, jac, k.torso)
            add(jac, ori_error(torso_rot, k.d.xmat[k.torso].reshape(3, 3)), .85)
            if hands is not None:
                for site, (target, target_r) in zip(k.hands, hands):
                    p, r = k.site(site)
                    jac = k.site_jac(site)
                    add(jac[:3], target - p, 4.5 * hand_weight)
                    add(jac[3:], ori_error(target_r, r), .6 * hand_weight)
            reg = np.r_[np.full(12, .035), [.05, .18, .14], np.tile([.055, .055, .05, .045, .06, .065, .06], 2)]
            add(eye[6:] * reg[:, None], (rest - self.pose[7:]) * reg, 1.)
            A, b = np.concatenate(mats), np.concatenate(vals)
            dq = solve(A.T @ A + damping, A.T @ b, assume_a="pos", check_finite=False)
            limited = (self.pose[7:] + dq[6:] < self.lower) | (self.pose[7:] + dq[6:] > self.upper)
            if limited.any():
                fixed = np.flatnonzero(limited) + 6
                free = np.flatnonzero(np.r_[np.ones(6, dtype=bool), ~limited])
                dq[fixed] = np.clip(self.pose[7:][limited] + dq[fixed], self.lower[limited], self.upper[limited]) - self.pose[7:][limited]
                An = A[:, free]
                dq[free] = solve(An.T @ An + np.eye(len(free)) * .002, An.T @ (b - A[:, fixed] @ dq[fixed]), assume_a="pos", check_finite=False)
            scale = min(1., .12 / max(np.max(np.abs(dq)), .001))
            mj.mj_integratePos(m, self.pose, dq * scale, 1.)
            self.pose[7:] = np.clip(self.pose[7:], self.lower, self.upper)
        return self.pose.copy()


class Balance:
    """Track the reference with inverse dynamics and two supporting feet."""

    def __init__(self, m, s):
        self.k = Kinematics(m)
        self.ref = Reference(m, s)
        self.qref_last = s[1:37].copy()
        self.vref = np.zeros(m.nv)
        self.prev_cj = None
        self.prev_com_target = None
        self.prev_com_vel = np.zeros(2)
        self.com_acc = np.zeros(2)
        self.qacc_ref = np.zeros(m.nv)

    def act(self, s, feet, com, z, lean, pitch, hands=None, hand_weight=1., grip=0., load=1.):
        k, d, m = self.k, self.k.d, self.k.m
        pose, vel = s[1:37], s[37:72]
        qref = self.ref.step(feet, com, z, lean, pitch, hands, hand_weight)
        raw_vref = np.empty(m.nv)
        mj.mj_differentiatePos(m, raw_vref, CONTROL_DT, self.qref_last, qref)
        vref = .64 * self.vref + .36 * np.clip(raw_vref, -5., 5.)
        self.qacc_ref = .70 * self.qacc_ref + .30 * np.clip((vref - self.vref) / CONTROL_DT, -28., 28.)
        self.vref = vref
        self.qref_last = qref
        com_vel = np.zeros(2) if self.prev_com_target is None else (com - self.prev_com_target) / CONTROL_DT
        self.com_acc = .72 * self.com_acc + .28 * (com_vel - self.prev_com_vel) / CONTROL_DT
        self.prev_com_target = com.copy()
        self.prev_com_vel = com_vel

        k.update(pose, vel)
        cjac = k.com_jac()
        cbd = np.zeros(3) if self.prev_cj is None else (cjac - self.prev_cj) @ vel / CONTROL_DT
        self.prev_cj = cjac
        cv = cjac @ vel
        com_des = self.com_acc + 38. * (com - d.subtree_com[1, :2]) + 12. * (com_vel - cv[:2])
        com_des = np.clip(com_des, -4., 4.) - cbd[:2]

        pos_error = np.empty(m.nv)
        mj.mj_differentiatePos(m, pos_error, 1., pose, qref)
        kp = np.r_[[22, 22, 125, 95, 95, 100], np.full(12, 85.), np.full(3, 160.), np.tile([200, 200, 180, 200, 150, 180, 170], 2)]
        kd = 1.65 * np.sqrt(kp)
        accel = np.clip(self.qacc_ref + kp * pos_error + kd * (vref - vel), -160., 160.)
        reg = np.r_[[.1, .1, 1.7, 1.5, 1.5, 1.7], np.full(12, .28), np.full(3,.68), np.full(14, .70)]
        mats = [np.diag(reg), cjac[:2] * 10.]
        vals = [reg * accel, com_des * 10.]
        foot_jacobians = []
        for site, foot_target in zip(k.feet, feet):
            p, r = k.site(site)
            jac = k.site_jac(site)
            foot_jacobians.append(jac)
            error = np.r_[foot_target - p, ori_error(IDENTITY, r)]
            ad = np.r_[np.clip(error[:3] * [35., 35., 75.], -5., 5.),
                       np.clip(error[3:] * 32., -6., 6.)]
            ad -= np.clip((jac @ vel) * 11., -10., 10.) + k.site_bias(site)
            weight = np.array([32., 32., 35., 7., 7., 7.])
            mats.append(jac * weight[:, None])
            vals.append(np.clip(ad, -100., 100.) * weight)

        ext = np.zeros(m.nv)
        if hands is not None:
            for i, site in enumerate(k.hands):
                p, _ = k.site(site)
                J = k.site_jac(site)
                target, target_r = hands[i]
                e = target - p
                ad = J[:3] @ self.qacc_ref + np.clip(e * [250., 320., 260.], -38., 38.) + 23. * J[:3] @ (vref - vel) - k.site_bias(site)[:3]
                wt = np.array([1.8, 1.8, 1.8]) * hand_weight
                mats.append(J[:3] * wt[:, None])
                vals.append(ad[:3] * wt)
                if grip:
                    outward = target_r[:, 1] * SIDE[i]
                    near = np.clip(1. - abs(e @ outward) / .063, 0., 1.)
                    f = grip * near * (19. * outward + np.array([0., 0., -4.9 * load]))
                    ext += J[:3].T @ f

        A, b = np.concatenate(mats), np.concatenate(vals)
        Hess = A.T @ A
        rhs = A.T @ b
        Qdd = solve(Hess, rhs, assume_a="pos", check_finite=False)
        mass = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, mass, d.qM)
        dyn = mass @ Qdd + d.qfrc_bias - d.qfrc_passive - ext
        Jc = np.concatenate(foot_jacobians)
        wrench = self.allocate(dyn[:6])
        balance_error = Jc[:, :6].T @ wrench - dyn[:6]
        if np.linalg.norm(balance_error) > .04:
            # Preserve the achievable floating-base dynamics when the desired CoP leaves the feet.
            correction = solve(Hess, mass[:6].T, assume_a="pos", check_finite=False)
            Qdd += correction @ solve(mass[:6] @ correction, balance_error, assume_a="pos", check_finite=False)
            dyn = mass @ Qdd + d.qfrc_bias - d.qfrc_passive - ext
        tau = (dyn - Jc.T @ wrench)[6:]
        return np.clip(tau, -EFFORT, EFFORT)

    def allocate(self, wrench_base):
        k = self.k
        # Base wrench is represented at the pelvis, with torque expressed in its local axes.
        world_rot = k.d.xmat[1].reshape(3, 3)
        f = wrench_base[:3].copy()
        f[2] = np.clip(f[2], 75., 570.)
        f[:2] = np.clip(f[:2], -.55 * f[2], .55 * f[2])
        mom = world_rot @ wrench_base[3:6]
        feet = [k.site(site)[0] for site in k.feet]
        p0 = k.d.qpos[:3]
        cop = (p0 + np.array([-mom[1], mom[0], 0.]) / f[2] - (p0[2] / f[2]) * f)[:2]
        line = (feet[0] - feet[1])[:2]
        weight = np.clip(np.dot(cop - feet[1][:2], line) / max(line @ line, .0001), 0., 1.)
        weights = [weight, 1. - weight]
        forces = [f * w for w in weights]
        mt = mom - sum(np.cross(p - p0, g) for p, g in zip(feet, forces))
        wrenches = []
        for g, weight in zip(forces, weights):
            torque = mt * weight
            torque = np.clip(torque, g[2] * np.array([-.024, -.077, -.037]),
                             g[2] * np.array([.024, .077, .037]))
            wrenches.append(np.r_[g, torque])
        return np.concatenate(wrenches)


class Task:
    def __init__(self, model, s):
        self.control = Balance(model, s)
        k = self.control.k
        k.update(s[1:37])
        self.feet = np.array([k.site(f)[0] for f in k.feet])
        self.feet[:, 2] = .001
        self.com0 = k.d.subtree_com[1, :2].copy()
        self.box0 = s[79:82].copy()
        self.goal = np.array(TARGET["center_m"], dtype=float)
        self.box_half = np.array(TARGET["box_dimensions_m"], dtype=float) / 2.
        self.radius = float(TARGET["radius_m"])
        yaw = Rotation.from_quat(s[82:86], scalar_first=True).as_euler("xyz")[2]
        self.box_r = Rotation.from_euler("z", yaw).as_matrix()
        self.stage = "settle"
        self.stage_t = s[0]
        self.com = self.feet[:, :2].mean(0)
        self.start_z = s[3]
        self.box_goal = np.r_[self.com + np.array([.315, 0.]), .745]
        self.box_pitch = 0.
        self.box_pitch_v = 0.
        self.box_yaw_r = self.box_r.copy()
        self.box_last = self.box0.copy()
        self.box_vel = np.zeros(3)
        self.stable_since = None
        self.max_z = self.box0[2]
        self.hold_until = float("inf")
        self.walker = Walking()
        self.arm_ref = None
        self.walk_end = False
        self.stop_since = None
        self.target_carry_x = self.goal[0] - .095

    def enter(self, name, t):
        self.stage = name
        self.stage_t = t
        print(f"{t:.2f} {name}", file=sys.stderr)

    def hands(self, center, extra=0., angle=.36):
        r = self.box_r @ rot_y(angle)
        return [(center + self.box_r @ np.array([.018, sign * (self.box_half[1] + extra), .021]), r)
                for sign in SIDE]

    def leveling_moment(self):
        return self.box_yaw_r[:, 1] * np.clip(-3.5 * self.box_pitch - .24 * self.box_pitch_v, -2.5, 2.5)

    def step(self, s):
        t = s[0]
        br = Rotation.from_quat(s[82:86], scalar_first=True).as_matrix()
        yaw = np.arctan2(br[1, 0], br[0, 0])
        self.box_yaw_r = Rotation.from_euler("z", yaw).as_matrix()
        bp = np.arctan2(self.box_yaw_r[:,0] @ br[:,2], br[2,2])
        self.box_pitch_v = .72 * self.box_pitch_v + .28 * (bp - self.box_pitch) / CONTROL_DT
        self.box_pitch = bp
        box = s[79:82]
        self.box_vel = .87 * self.box_vel + .13 * (box - self.box_last) / CONTROL_DT
        self.box_last = box.copy()
        self.max_z = max(self.max_z, s[81])
        elapsed = t - self.stage_t
        feet = self.feet.copy()
        com = self.com.copy()
        height, lean, pitch = .755, 0., 0.
        hands, hand_weight, grip, load = None, 1., 0., 1.
        low = .52
        low_lean, low_pitch = .51, 1.08
        carry = self.box_goal
        if self.stage == "settle":
            f = smooth(elapsed / 1.35)
            # Begin from the measured COM and lower the initially unloaded soles.
            height = blend(self.start_z, .755, f)
            com = blend(self.com0, self.com, f)
            if elapsed >= 1.4:
                self.enter("reach", t)
        elif self.stage == "reach":
            f = smooth(elapsed / 2.5)
            height, lean, pitch = blend(.755, low, f), low_lean * f, low_pitch * f
            center = blend(self.box0 + np.array([-.12, 0., .43]), self.box0, f)
            hands = self.hands(center, .060, angle=blend(.23, .49, f))
            hand_weight = .25 + .75 * smooth(elapsed / .65)
            if elapsed >= 2.6:
                self.enter("close", t)
        elif self.stage == "close":
            f = smooth(elapsed / .95)
            height, lean, pitch = low, low_lean, low_pitch
            hands = self.hands(self.box0, blend(.060, -.010, f), angle=.49)
            grip = smooth((elapsed - .49) / .45)
            if elapsed >= 1.05:
                self.enter("lift", t)
        elif self.stage == "lift":
            f = smooth(elapsed / 2.55)
            height, lean, pitch = blend(low, .735, f), blend(low_lean, .02, f), blend(low_pitch, .13, f)
            hands = self.hands(blend(self.box0, carry, f), -.010, angle=blend(.49, .16, f))
            grip = 1.
            if elapsed >= 2.7:
                self.enter("carry_hold", t)
        elif self.stage == "carry_hold":
            height, lean, pitch = .735, .02, .13
            hands, grip = self.hands(carry, -.010, angle=.16), 1.
            if elapsed >= .6:
                if self.max_z > .35:
                    self.arm_ref = s[23:37].copy()
                    self.enter("walk", t)
                else:
                    self.hold_until = t
        elif self.stage == "walk":
            k = self.control.k
            k.update(s[1:37], s[37:72])
            yaw = Rotation.from_quat(s[4:8], scalar_first=True).as_euler("xyz")[2]
            yaw_r = Rotation.from_euler("z", yaw).as_matrix()
            progress = self.target_carry_x - s[79]
            command_xy = np.array([np.clip(.95 * progress, -.16, .34),
                                   np.clip(-.75 * (s[80] - self.goal[1]), -.15, .15)])
            command = np.r_[(yaw_r.T @ np.r_[command_xy, 0.])[:2], np.clip(-1.35 * yaw, -.40, .40)]
            command *= smooth((elapsed - .65) / .65)
            if abs(progress) < .045 and abs(s[80] - self.goal[1]) < .075 and elapsed > 2.:
                self.walk_end = True
            if self.walk_end:
                command *= 0.
                if self.stop_since is None:
                    self.stop_since = t
            walking_tau = self.walker.step(s, command)
            moment = self.leveling_moment()
            arm_kp = np.tile([85., 95., 75., 95., 58., 50., 50.], 2)
            arm_kd = np.tile([4.2, 4., 3., 4., 2.4, 2., 2.], 2)
            walking_tau[15:] = (arm_kp * (self.arm_ref - s[23:37]) - arm_kd * s[58:72]
                                + k.d.qfrc_bias[21:])
            for i, site in enumerate(k.hands):
                J = k.site_jac(site)
                inward = -yaw_r[:, 1] * SIDE[i]
                walking_tau[15:] += (J[:3, 21:].T @ (33. * inward + np.array([0., 0., 5.]))
                                     + J[3:, 21:].T @ moment)
            if elapsed < .65:
                amount = smooth(elapsed / .65)
                static_tau = self.control.act(s, feet, com, .735, .02, .13,
                                              self.hands(carry, -.010, angle=.16), grip=1.)
                tau = blend(static_tau, walking_tau, amount)
            else:
                tau = walking_tau
            if self.stop_since is not None and t - self.stop_since > 1.3:
                self.feet = np.array([k.site(site)[0] for site in k.feet])
                self.feet[:, 2] = .001
                self.com = self.feet[:, :2].mean(0)
                self.box_goal = s[79:82].copy() + np.array([0., 0., .04])
                self.box_r = yaw_r
                self.lower_initial_z = s[3]
                self.control = Balance(k.m, s)
                self.enter("lower", t)
            if round(t / DT) % 300 == 0:
                self.log(s)
            return np.clip(tau, -EFFORT, EFFORT)
        elif self.stage in ("lower", "release", "stand"):
            ground = np.r_[self.goal[:2], self.box_half[2]]
            if self.stage == "lower":
                f = smooth(elapsed / 2.65)
                height, lean, pitch = blend(self.lower_initial_z, low, f), blend(.02, low_lean, f), blend(.13, low_pitch, f)
                center = blend(self.box_goal, ground, f)
                # Verify floor contact from the box's oriented extent and wait for it to settle.
                bottom = box[2] - np.abs(br[2]) @ self.box_half
                grounded = abs(bottom) < .014
                quiet = np.linalg.norm(self.box_vel) < .022 and abs(self.box_pitch_v) < .12
                upright = br[2, 2] > .985
                centered = np.linalg.norm(box[:2] - self.goal[:2]) < self.radius
                rested = grounded and quiet and upright and centered
                if rested:
                    if self.stable_since is None:
                        self.stable_since = t
                else:
                    self.stable_since = None
                if elapsed >= 2.9 and self.stable_since is not None and t - self.stable_since >= .30:
                    self.enter("release", t)
                # If a corner lands first, transfer the weight to the floor while the palms guide it.
                seat = smooth((elapsed - 2.9) / 1.3)
                center[2] -= .025 * seat
                grip = 1. - .44 * seat
                load = 1. - seat
                hands = self.hands(center, -.010, angle=blend(.16, .49, f))
            elif self.stage == "release":
                f = smooth(elapsed / .95)
                height, lean, pitch = low, low_lean, low_pitch
                hands = self.hands(ground, blend(-.010, .103, f), angle=.49)
                grip = 1. - smooth(elapsed / .52)
                if elapsed >= 1.05:
                    self.enter("stand", t)
            else:
                f = smooth(elapsed / 2.6)
                height, lean, pitch = blend(low, .755, f), low_lean * (1. - f), low_pitch * (1. - f)
                hands = self.hands(ground + f * np.array([-.22, 0., .44]), .103, angle=blend(.49, .23, f))
                hand_weight = 1. - smooth((elapsed - 1.2) / 1.4)
                if elapsed >= 3.7:
                    self.hold_until = t

        tau = self.control.act(s, feet, com, height, lean, pitch, hands, hand_weight, grip, load)
        if self.stage in ("lower", "carry_hold", "release") and grip > 0:
            k = self.control.k
            gain = smooth((s[81] - self.box_half[2]) / blend(.085, .035, 1. - load))
            moment = self.leveling_moment() * grip * gain
            for site in k.hands:
                jac = k.site_jac(site)
                tau[15:] += jac[3:, 21:].T @ moment
            tau = np.clip(tau, -EFFORT, EFFORT)
        if round(t / DT) % 300 == 0:
            self.log(s)
        return tau

    def log(self, s):
        k = self.control.k
        hp = np.array([k.site(site)[0] for site in k.hands])
        fz = np.array([k.site(site)[0][2] for site in k.feet])
        print(f"{s[0]:5.2f} {self.stage:10s} pelvis {s[1:4].round(3)} box {s[79:82].round(3)} "
              f"tilt {self.box_pitch:.2f} com {k.d.subtree_com[1,:2].round(3)} feet {fz.round(3)} palms {hp.round(3).tolist()}",
              file=sys.stderr)


def main():
    model = mj.MjModel.from_xml_path(str(HERE / "g1_model.xml"))
    task = None
    tau = np.zeros(29)
    for frame, state in enumerate(states()):
        if task is None:
            task = Task(model, state)
        if frame % 3 == 0:
            tau = task.step(state)
        if state[0] >= task.hold_until or state[3] < .28:
            print(f"End at {state[0]:.3f}s, peak box z {task.max_z:.4f}, final box {state[79:86]}", file=sys.stderr)
            break
        send(tau)


if __name__ == "__main__":
    main()
