import json
import math
import os
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np


DT = 0.02
SOLE = .035
COP_X = .027
MASS = 35.
LEG_MASS = np.array([1.35, 1.52, 1.65, 1.93, .074, .61])
TORSO_MASS = MASS - 2.*sum(LEG_MASS)
EYE = np.eye(3)
AXES = (1, 0, 2, 1, 1, 0)
KP = np.array([95., 95., 45., 115., 34., 28.])
KD = np.array([2.0, 1.7, .8, 2.1, .45, .38])
UPPER_KP = np.array([50, 30, 30] + [16, 16, 12, 18, 3, 3, 3]*2)
UPPER_KD = np.array([1., .7, .7] + [.5, .5, .4, .55, .10, .10, .10]*2)


def smooth(u):
    u = min(1., max(0., u))
    return u*u*u*(10. + u*(-15. + 6.*u))


def rotation(axis, theta):
    c, s = math.cos(theta), math.sin(theta)
    if axis == 0:
        return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
    if axis == 1:
        return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def quat_rotation(quat):
    w, x, y, z = quat
    return np.array([
        [1.-2.*(y*y+z*z), 2.*(x*y-w*z), 2.*(x*z+w*y)],
        [2.*(x*y+w*z), 1.-2.*(x*x+z*z), 2.*(y*z-w*x)],
        [2.*(x*z-w*y), 2.*(y*z+w*x), 1.-2.*(x*x+y*y)],
    ])


def cross(a, b):
    return np.array([a[1]*b[2]-a[2]*b[1],
                     a[2]*b[0]-a[0]*b[2],
                     a[0]*b[1]-a[1]*b[0]])


ALIGN = rotation(1, .174533)
OFFSETS = np.array([
    [[0., side*.064452, -.1027], [0., side*.052, -.030465],
     [.025001, 0., -.12412], [-.078273, side*.0021489, -.17734],
     [0., -side*.0001, -.30001], [0., 0., -.017558]]
    for side in (1, -1)
])


def foot_kinematics(angles, leg, centroid=None):
    """Return the ankle pose and Jacobian in pelvis coordinates."""
    pos = np.zeros(3)
    frame = EYE
    axis_world = []
    origins = []
    for i, axis in enumerate(AXES):
        pos = pos + frame @ OFFSETS[leg, i]
        if i == 1:
            frame = frame @ ALIGN.T
        elif i == 3:
            frame = frame @ ALIGN
        origins.append(pos)
        axis_world.append(frame[:, axis])
        frame = frame @ rotation(axis, angles[i])
        if centroid is not None:
            local_com = (.5*OFFSETS[leg,i+1] if i < 5 else np.array([.023, 0., -.017]))
            centroid[:] += LEG_MASS[i]*(pos+frame@local_com)
    jacobian = np.array([np.r_[cross(ax, pos-origin), ax]
                         for ax, origin in zip(axis_world, origins)]).T
    return pos, frame, jacobian


def inverse_kinematics(seed, leg, target, frame):
    result = seed.copy()
    for _ in range(5):
        pos, local, jacobian = foot_kinematics(result, leg)
        error = np.r_[target-pos, .5*sum(cross(local[:,i], frame[:,i]) for i in range(3))]
        if np.max(np.abs(error)) < .00012:
            break
        increment = np.linalg.solve(jacobian.T @ jacobian + .0003*EYE6, jacobian.T @ error)
        result += np.clip(increment, -.20, .20)
        result[3] = max(.08, result[3])
    return result


EYE6 = np.eye(6)


class Course:
    """Place and load both feet on one tread with the torque interface."""
    def __init__(self, state, level):
        q = np.asarray(state["q"])
        self.start_base = q[:3].copy()
        self.level = level
        self.home = np.array([*q[7:19], 0., 0., 0., .3, .25, 0., .97, .15, 0., 0., .3, -.25, 0., .97, -.15, 0., 0.])
        self.refs = self.home[:12].reshape(2,6).copy()
        self.bounds = np.array(state["bounds"])
        frame = quat_rotation(q[3:7])
        initial_yaw = math.atan2(frame[1,0], frame[0,0])
        self.start_frame = rotation(2, initial_yaw)
        self.feet = np.array([q[:3] + frame @ foot_kinematics(self.refs[i], i)[0] for i in range(2)])
        self.feet[:,2] = level+SOLE
        self.terrain = state["terrain"]
        self.platform = self.terrain[-1][1]
        edge, height = self.terrain[0]
        steps = []
        if level < .02:
            count = max(1, math.ceil((edge-.17-self.feet[:,0].mean())/.29))
            points = np.linspace(self.feet[:,0].mean(), edge-.17, count+1)[1:]
            steps.extend((x, level) for x in points for _ in range(2))
        steps.extend(((edge+.122, height), (edge+.174, height)))
        self.steps = iter(steps)
        self.state = "settle"
        self.start_time = state["t"]
        self.started = self.start_time
        self.duration = 1.2
        self.swing = 0
        self.target = np.zeros(3)
        self.base = self.start_base.copy()
        self.start_body = self.base.copy()
        self.goal_body = np.array([self.feet[:,0].mean()+COP_X, self.feet[:,1].mean(), level+.727])
        self.support_weight = .5
        self.start_weight = .5
        self.goal_weight = .5
        self.last_log = -1.
        self.base_vel = np.zeros(3)
        self.base_acc = np.zeros(3)
        self.est_vel = np.zeros(3)
        self.centroid_vel = np.zeros(3)
        self.last_centroid = None
        self.last_feet = None
        self.foot_speed = np.zeros((2,3))
        self.swing_trim = 0.
        self.touch_start = None
        self.still_since = None

    def set_phase(self, state, t, duration, goal, goal_weight):
        self.state = state
        self.started = t
        self.duration = duration
        self.start_body = self.base.copy()
        self.goal_body = goal
        self.start_weight = self.support_weight
        self.goal_weight = goal_weight
        self.touch_start = None
        self.swing_trim = 0.

    def shift_weight(self, t):
        step = next(self.steps, None)
        if step is None:
            center = self.feet.mean(axis=0)
            center += np.array([COP_X, 0., .73-SOLE])
            self.set_phase("stand", t, 1.20, center, .5)
            return
        landing_y = .088 if self.swing == 0 else -.088
        if self.level > .025:
            support_y = self.feet[1-self.swing,1]
            landing_y = np.clip(support_y+(.178 if self.swing == 0 else -.178), -.30, .30)
        self.target = np.array([step[0], landing_y, step[1]+SOLE])
        support = 1-self.swing
        foot = self.feet[support]
        fore_offset = COP_X if self.level < .025 else .020
        goal = foot + np.array([fore_offset, 0., .714-SOLE])
        goal[1] -= .021 if support == 0 else .020
        self.set_phase("shift", t, 2.25 if self.level < .025 else 2.70, goal, float(support == 0))

    def tick_plan(self, t, measured, pelvis):
        landed = (self.state == "swing" and t-self.started > .82*self.duration
                  and measured[self.swing][2] < self.target[2]+.007
                  and abs(measured[self.swing][0]-self.target[0]) < .075)
        edge_x = -1.
        if self.state == "swing":
            for edge, height in self.terrain:
                if abs(self.target[2]-SOLE-height) < .004 and self.target[0] >= edge:
                    edge_x = edge
            if measured[self.swing][0] < edge_x+.066:
                landed = False
        elapsed = t-self.started
        timer = self.duration + (.43 if self.state == "swing" else 0.)
        if elapsed >= timer-1e-6 or landed:
            if self.state == "settle":
                self.shift_weight(t)
            elif self.state == "shift":
                rise = self.target[2]-self.feet[self.swing,2]
                self.set_phase("swing", t, (1.23 if self.swing == 1 else 1.01) if rise > .025 else .77,
                               self.base.copy(), self.support_weight)
            elif self.state == "swing":
                self.feet[self.swing] = self.target
                self.set_phase("land", t, .10, self.base.copy(), self.support_weight)
            elif self.state == "land":
                for i, foot in enumerate(measured):
                    self.feet[i,:2] += np.clip(foot[:2]-self.feet[i,:2], -.08, .08)
                self.swing = 1-self.swing
                self.base[:2] += np.clip(pelvis[:2]-self.base[:2], -.022, .022)
                self.shift_weight(t)

        if self.state == "shift":
            support = 1-self.swing
            anchor = measured[support]
            bias_y = -.021 if support == 0 else -.020
            new_goal = anchor[:2]+np.array([COP_X if self.level < .025 else .020, bias_y])
            if abs(anchor[2]-self.feet[support,2]) < .025:
                self.goal_body[:2] += .25*np.clip(new_goal-self.goal_body[:2], -.030, .030)
        fraction = (t-self.started)/self.duration
        mix = smooth(fraction)
        displacement = self.goal_body-self.start_body
        u = np.full(3, min(1., max(0., fraction)))
        phase_duration = np.full(3, self.duration)
        if self.state == "shift" and abs(displacement[0]) > .10:
            if self.level < .025:
                phase_duration[0] -= .37
                u[0] = min(1., max(0., (t-self.started)/phase_duration[0]))
            else:
                phase_duration[0] -= .10
                u[0] = min(1., max(0., (t-self.started-.10)/phase_duration[0]))
        self.base = self.start_body + np.array([smooth(x) for x in u])*displacement
        self.base_vel = (30.*u**2*(1.-u)**2/phase_duration)*displacement
        self.base_acc = (60.*u*(1.-u)*(1.-2.*u)/phase_duration**2)*displacement
        self.support_weight = self.start_weight + mix*(self.goal_weight-self.start_weight)
        desired_feet = self.feet.copy()
        swing_blend = 0.
        if self.state == "swing":
            foot = self.feet[self.swing]
            rise = self.target[2]-foot[2]
            travel_start = .14 if rise > .025 else .13
            trailing = self.swing == 1 and rise > .025
            travel_end = .60 if trailing else .73
            travel = smooth((fraction-travel_start)/(travel_end-travel_start))
            desired_feet[self.swing] = foot + travel*(self.target-foot)
            top = max(foot[2], self.target[2]) + .067
            desired_feet[self.swing,2] = (foot[2] + (top-foot[2])*smooth(fraction/.27)
                                          + (self.target[2]-top)*smooth((fraction-.67)/.30))
            swing_blend = smooth(fraction/.16)*(.82-.23*smooth((fraction-.68)/.28))
            if trailing:
                if fraction > .60 and self.touch_start is None:
                    if measured[self.swing][0] > max(self.target[0]-.021, edge_x+.11) and fraction > .61:
                        self.touch_start = t
                des = 0. if self.touch_start is None else (t-self.touch_start)/.30
                desired_feet[self.swing,2] = (foot[2]+(top-foot[2])*smooth(fraction/.25)
                                              + (self.target[2]-top)*smooth(des))
                desired_feet[self.swing,2] -= .023*smooth((des-.90)/.60)
                if fraction > .49:
                    error = self.target[0]-measured[self.swing][0]
                    trim = np.clip(.82*error-.036*self.foot_speed[self.swing,0], -.040, .075)
                    self.swing_trim += .35*(trim-self.swing_trim)
                    desired_feet[self.swing,0] += self.swing_trim*smooth((fraction-.49)/.16)
                if self.touch_start is not None and measured[self.swing][0] < edge_x+.074:
                    self.touch_start = None
                swing_blend = smooth(fraction/.16)*(.61+.31*smooth((fraction-.61)/.27))
            desired_feet[self.swing,2] -= .018*smooth((fraction-.94)/.22)
        for i, foot in enumerate(desired_feet):
            dx = foot[0]-self.base[0]
            dy = foot[1]-self.base[1]-(.105 if i == 0 else -.105)
            reach = math.sqrt(max(.12, .622**2-dx*dx-dy*dy))
            self.base[2] = min(self.base[2], foot[2]+.134+reach)
        return desired_feet, swing_blend

    def command(self, state):
        t = state["t"]
        q, v = np.asarray(state["q"]), np.asarray(state["v"])
        pelvis, frame = q[:3], quat_rotation(q[3:7])
        centroid = TORSO_MASS*np.array([.005, 0., .118])
        legs = [foot_kinematics(q[7+6*i:13+6*i], i, centroid) for i in range(2)]
        centroid_world = frame@(centroid/MASS)
        self.est_vel += .60*(v[:3]-self.est_vel)
        if self.last_centroid is not None:
            self.centroid_vel += .40*((centroid_world-self.last_centroid)/DT-self.centroid_vel)
        self.last_centroid = centroid_world
        actual_feet = np.array([pelvis+frame@leg[0] for leg in legs])
        if self.last_feet is not None:
            self.foot_speed += .52*((actual_feet-self.last_feet)/DT-self.foot_speed)
        self.last_feet = actual_feet
        feet, swing_blend = self.tick_plan(t, actual_feet, pelvis)
        cop_feet = np.array(actual_feet)
        bias = np.array([.012, 0.])
        cop = self.base[:2] + bias - .073*self.base_acc[:2]
        cop += 2.35*(pelvis[:2]-self.base[:2]) + .47*(self.est_vel[:2]-self.base_vel[:2])
        if self.state == "shift" and self.level > .025:
            x_com = pelvis[0]+.60*centroid_world[0]
            target = self.base[0]+.022
            cop[0] = target-.07*self.base_acc[0]
            cop[0] += 2.5*(x_com-target)+.52*(self.est_vel[0]+.50*self.centroid_vel[0]-self.base_vel[0])
        if self.state == "swing":
            foot_y = cop_feet[1-self.swing,1]
            com_y = pelvis[1]+.90*centroid_world[1]
            desired_y = foot_y - (.004 if self.swing == 1 else 0.)
            correction = com_y + 2.15*(com_y-desired_y) + .58*(self.est_vel[1]+.6*self.centroid_vel[1])
            blend = smooth((t-self.started)/.10)
            cop[1] += blend*(correction-cop[1])
        # Place the center of pressure between the feet during weight transfer.
        if self.state == "swing":
            weight_left = self.support_weight
        else:
            foot_span = max(.03, cop_feet[0,1]-cop_feet[1,1])
            ideal = (cop[1]-cop_feet[1,1])/foot_span
            weight_left = np.clip(ideal, 0., 1.)
            x_span = cop_feet[0,0]-cop_feet[1,0]
            if abs(x_span) > .02:
                x_low, x_high = sorted((cop[0]-cop_feet[1,0]-offset)/x_span for offset in (-.036, .096))
                x_weight = np.clip(weight_left, x_low, x_high)
                allowance = (.018 if self.level < .025 else .026)/foot_span
                weight_left = np.clip(x_weight, max(0., min(1., ideal-allowance)),
                                       max(0., min(1., ideal+allowance)))
        weights = (weight_left, 1.-weight_left)
        cop_center = np.array(weights) @ cop_feet
        cop_offset = np.clip(cop-cop_center[:2], [-.044, -.035], [.108, .035])
        force_xy = .80*MASS*9.81/.72*(pelvis[:2]+bias-(cop_center[:2]+cop_offset))
        force_xy = np.clip(force_xy, -48., 48.)
        tau = np.zeros_like(self.home)
        for leg, weight in enumerate(weights):
            offset = 6*leg
            angles = q[7+offset:13+offset]
            rate = v[6+offset:12+offset]
            pos, foot_frame, jac = legs[leg]
            target = feet[leg]-self.base
            target_rot = self.start_frame
            if leg == self.swing and self.state == "swing":
                target = (1.-swing_blend)*target + swing_blend*(frame.T @ (feet[leg]-pelvis))
                target_rot = ((1.-swing_blend)*EYE + swing_blend*frame.T) @ self.start_frame
            ref = inverse_kinematics(self.refs[leg], leg, target, target_rot)
            desired_rate = np.clip((ref-self.refs[leg])/DT, -5., 5.)
            self.refs[leg] = ref

            force = np.r_[force_xy, MASS*9.81]*weight*smooth((t-self.start_time)/.14)
            arm = frame @ foot_frame @ np.r_[cop_offset, -SOLE]
            moment = cross(arm, force)
            compensation = -(jac[:3].T @ (frame.T @ force) + jac[3:].T @ (frame.T @ moment))
            tracking = KP*(ref-angles) + KD*(.58*desired_rate-rate)
            if self.state == "swing" and leg == self.swing == 1 and self.target[2]-self.feet[leg,2] > .025:
                tracking[[0,3]] += np.array([1.0,.9])*(.58*desired_rate[[0,3]]-rate[[0,3]])
            tracking[5] *= 1.-.20*min(1., 2.*weight)
            tau[offset:offset+6] = tracking + compensation

        upper = self.home[12:].copy()
        roll = math.atan2(frame[2,1], frame[2,2])
        upper[1] = np.clip(-.78*roll, -.24, .24)
        tau[12:] = UPPER_KP*(upper-q[19:]) - UPPER_KD*v[18:]
        if t-self.last_log >= (.139 if self.state == "swing" else .299):
            self.last_log = t
            pos = " ".join(f"{x:.3f}" for x in pelvis)
            err = " ".join(f"{x:.3f}" for x in pelvis-self.base)
            f = " ".join(f"({p[0]:.3f},{p[1]:.3f},{p[2]-SOLE:.3f})" for p in actual_feet)
            print(f"{t:.2f} {self.state} {self.swing} base {pos} error {err} feet {f} up {frame[2,2]:.3f} cop {cop_offset[0]:.3f} {cop_offset[1]:.3f} wl {weight_left:.2f}", file=sys.stderr, flush=True)
        if self.state == "stand" and t-self.started > self.duration:
            still = (pelvis[2] >= self.platform+.59 and frame[2,2] > .965
                     and np.linalg.norm(v[:3]) < .105 and np.linalg.norm(v[3:6]) < .48
                     and np.max(np.abs(actual_feet[:,2]-self.platform-SOLE)) < .022)
            if not still:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = t
            elif t-self.still_since >= .46:
                return None
        return {"torque":np.clip(tau, self.bounds[:,0], self.bounds[:,1]).tolist()}


def feet_on_platform(q, height, start_x):
    pelvis = np.asarray(q[:3])
    frame = quat_rotation(q[3:7])
    for leg in range(2):
        i = 7+6*leg
        foot = pelvis+frame@foot_kinematics(q[i:i+6], leg)[0]
        if foot[0] < start_x+.06 or abs(foot[2]-height-SOLE) > .028:
            return False
    return True


def main():
    course = None
    initial = None
    level = 0.
    stage = 0
    stopping_since = None
    walk_since = 0.
    stable_since = None
    for line in sys.stdin:
        state = json.loads(line)
        if initial is None:
            initial = state
        t, q, v = state["t"], state["q"], state["v"]
        yaw = math.atan2(2*(q[3]*q[6]+q[4]*q[5]), 1-2*(q[5]**2+q[6]**2))
        terrain = initial["terrain"]

        if t >= 179.90:
            report = {"reached": False, "stairs": stage, "position": q[:3]}
            print(json.dumps({"done": report}), flush=True)
            break

        if course is not None:
            command = course.command(state)
            if command is not None:
                print(json.dumps(command, separators=(",",":")), flush=True)
                continue
            level = terrain[stage][1]
            stage += 1
            walk_since = t
            stopping_since = None
            course = None

        if stage == len(terrain):
            if q[0] > 3.62:
                if stopping_since is None:
                    stopping_since = t
                up = 1.-2.*(q[4]**2+q[5]**2)
                stable = (3.4 <= q[0] <= 8.8 and abs(q[1]) <= .75
                          and q[2] > level+.60 and up > .97
                          and math.hypot(*v[:3]) < .10 and math.hypot(*v[3:6]) < .45
                          and feet_on_platform(q, level, terrain[-1][0]))
                if stable:
                    if stable_since is None:
                        stable_since = t
                    if t-stable_since >= 1.12:
                        print(json.dumps({"done":{"reached":True, "standing_seconds":round(t-stable_since,2),
                                                  "position":q[:3],"stairs":stage}}),flush=True)
                        break
                else:
                    stable_since = None
            velocity = ([0., 0., 0.] if stopping_since is not None or t-walk_since < .8
                        else [.28, float(np.clip(-.65*q[1], -.18, .18)), float(np.clip(-1.3*yaw, -.35, .35))])
            print(json.dumps({"velocity":velocity}), flush=True)
            continue

        edge, height = terrain[stage]
        if t-walk_since < .9 and stage > 0:
            print('{"velocity":[0,0,0]}', flush=True)
            continue
        threshold = edge-(.49 if stage == 0 else .30)
        if stopping_since is None and q[0] >= threshold:
            stopping_since = t
        if stopping_since is None:
            forward = .45 if stage == 0 else .16
            vel = [forward, float(np.clip(-.6*q[1], -.15, .15)), float(np.clip(-1.2*yaw, -.3, .3))]
            print(json.dumps({"velocity":vel}), flush=True)
            continue
        if t-stopping_since < 1.32:
            print('{"velocity":[0,0,0]}', flush=True)
            continue
        course = Course({**initial, **state, "terrain":[(edge,height)]}, level)
        print(json.dumps(course.command(state), separators=(",",":")), flush=True)


if __name__ == "__main__":
    main()
