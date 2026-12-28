"""Visual alignment, stationary wrist press, and optical confirmation."""
import json
import math

import numpy as np
from PIL import Image

from follow import wrap
from wrist import Wrist


class Press:
    def __init__(self, evidence):
        self.evidence = evidence
        self.log = (evidence / 'press.jsonl').open('w', buffering=1)
        self.command = np.zeros(3)
        self.pitch = -.18
        self.phase = 'search_button'
        self.point = self.normal = self.wrist = self.frame = None
        self.side = -1
        self.right_wrist = Wrist(self.side)
        self.arm = self.solution = None
        self.phase_t = self.seen_t = self.last_ik = -math.inf
        self.green_frames = 0
        self.previous_pose = None
        self.done = False
        self.failed = False
        self.confirmed = False
        self.attempts = 0
        self.standoff = .204
        self.last_good = -math.inf

    def visual(self, observation, t):
        self.command[:] = 0
        if observation is None or t - observation[0].t > .6:
            return
        frame, buttons, lights = observation
        if self.frame is frame:
            return
        self.frame = frame
        if self.phase in ('reaching', 'retracting'):
            green = any(.03 < (point-self.point)[2] < .37
                        and np.linalg.norm(point-self.point) < .38 for point, _ in lights)
            self.green_frames = self.green_frames + 1 if green else 0
            if self.green_frames == 1:
                Image.fromarray(frame.rgb).save(self.evidence / 'indicator-first.png')
            if self.green_frames >= 3 and self.phase == 'reaching' and t - self.phase_t > 2.:
                self.confirmed = True
                self.phase, self.phase_t = 'retracting', t
                Image.fromarray(frame.rgb).save(self.evidence / 'indicator-confirmed.png')
            return

        if buttons:
            candidate = (max(buttons, key=lambda b: b.area) if self.point is None
                         else min(buttons, key=lambda b: np.linalg.norm(b.point-self.point)))
            if self.point is None:
                self.point, self.normal = candidate.point.copy(), candidate.normal.copy()
                self.wrist = self.right_wrist
                self.phase, self.phase_t = 'aligning', t
                Image.fromarray(frame.rgb).save(self.evidence / 'button-acquired.png')
            if np.linalg.norm(candidate.point-self.point) < .19 and candidate.normal @ self.normal > .70:
                self.seen_t = t
                # At close range only the top or side of the cap can remain
                # visible. Preserve its earlier center and face direction.
                if np.linalg.norm(candidate.point[:2]-frame.xy) > .50:
                    self.point = .77*self.point + .23*candidate.point
                    self.normal = .85*self.normal + .15*candidate.normal
                    self.normal /= np.linalg.norm(self.normal)
                else:
                    depth_offset = float((candidate.point-self.point) @ self.normal)
                    self.point += .23*depth_offset*self.normal
        if self.point is None:
            self.command[2] = .54
            return

        outward = self.normal[:2]
        inward = -outward
        left = np.array([-inward[1], inward[0]])
        target_xy = self.point[:2] + self.standoff*outward - .164*self.side*left
        velocity = np.zeros(2)
        if self.previous_pose is not None:
            old_t, old_xy = self.previous_pose
            if .05 <= frame.t-old_t <= .25:
                velocity = (frame.xy-old_xy)/(frame.t-old_t)
        self.previous_pose = (frame.t, frame.xy.copy())
        xy_error = target_xy - frame.xy
        along = float(xy_error @ inward)
        across = float(xy_error @ left)
        yaw_error = wrap(math.atan2(inward[1], inward[0])-frame.yaw)
        distance = float(np.linalg.norm(self.point[:2]-frame.xy))
        approach = along > .46 and distance > .62
        approach_yaw = wrap(math.atan2(xy_error[1], xy_error[0])-frame.yaw)
        desired_yaw = approach_yaw if approach else yaw_error
        c, s = math.cos(frame.yaw), math.sin(frame.yaw)
        forward = np.array([c, s])
        lateral = np.array([-s, c])
        settling = self.phase == 'settling'
        close_enough = along < (.106 if settling else .029)
        at_goal = (-.059 < along and close_enough
                   and abs(across) < (.138 if settling else .115)
                   and abs(yaw_error) < (.265 if settling else .205))
        predicted = xy_error - .22*velocity
        steady = np.linalg.norm(velocity) < .037
        if at_goal:
            if self.phase != 'settling':
                self.phase, self.phase_t = 'settling', t
                self.last_good = t
            if not steady:
                self.last_good = t
            if t - self.last_good > .72 and t - self.seen_t < 4.0:
                self.phase, self.phase_t = 'reaching', t
                self.attempts += 1
                Image.fromarray(frame.rgb).save(self.evidence / f'before-press-{self.attempts}.png')
        else:
            self.phase = 'aligning'
            turning = abs(desired_yaw) > (.18 if approach else .20)
            if turning:
                speed = np.clip(abs(desired_yaw)*1.2, .30, .52)
                self.command[2] = math.copysign(speed, desired_yaw)
            elif t - self.seen_t < 5.0:
                body_x, body_y = predicted @ forward, predicted @ lateral
                if approach:
                    self.command[0] = .31
                elif abs(across) > .112 and abs(body_y) > .095:
                    self.command[1] = math.copysign(.255, body_y)
                elif (along > .024 and body_x > .008) or (along < -.058 and body_x < -.04):
                    self.command[0] = math.copysign(.255, body_x)
        self.log.write(json.dumps(dict(t=round(t, 3), phase=self.phase,
            xy=frame.xy.round(3).tolist(), yaw=round(frame.yaw, 3), distance=distance,
            point=self.point.round(3).tolist(), normal=self.normal.round(3).tolist(),
            along=along, across=across, yaw_error=yaw_error, steady=bool(steady),
            sight_age=round(t-self.seen_t, 3),
            command=self.command.round(3).tolist()))+'\n')

    def update(self, observation, t):
        if observation is None or t - observation[0].t > .6:
            self.command[:] = 0.
        elif self.frame is not observation[0]:
            self.visual(observation, t)

    def arm_targets(self, q, targets, torso, t):
        if self.phase not in ('reaching', 'retracting') or torso is None:
            return
        stamp, origin, orientation = torso
        if t - stamp > .30:
            return
        slots = self.wrist.slots
        if self.arm is None:
            self.arm = q[slots].copy()
        elapsed = t - self.phase_t
        if self.phase == 'retracting':
            self.arm += np.clip(targets[slots]-self.arm, -.018, .018)
            targets[slots] = self.arm
            if elapsed > 2.1:
                if self.confirmed:
                    self.done = True
                elif self.attempts >= 2:
                    self.failed = True
                else:
                    self.standoff = .174
                    self.solution = self.arm = None
                    self.phase = 'aligning'
                    self.last_ik = -math.inf
            return

        if t - self.last_ik >= .075:
            self.last_ik = t
            travel = np.interp(elapsed, [0, 1.7, 3.7, 6.8], [.100, .078, -.092, -.092])
            goal = self.point + travel*self.normal - np.array([0., 0., .018])
            relative_goal = orientation.inv().apply(goal-origin)
            relative_inward = orientation.inv().apply(-self.normal)
            self.solution = self.wrist.solve(q[slots], self.solution, relative_goal, relative_inward)
            local_tip, _ = self.wrist.pose(q[slots])
            predicted, _ = self.wrist.pose(self.solution)
            tip = origin + orientation.apply(local_tip)
            self.log.write(json.dumps(dict(t=round(t, 3), phase=self.phase, travel=travel,
                tip=tip.round(3).tolist(), goal=goal.round(3).tolist(),
                ik_error=float(np.linalg.norm(predicted-relative_goal)),
                torso=origin.round(3).tolist(), goal_local=relative_goal.round(3).tolist(),
                arm=q[slots].round(3).tolist(), green_frames=self.green_frames))+'\n')
        self.arm += np.clip(self.solution-self.arm, -.022, .022)
        targets[slots] = self.arm
        if elapsed > 7.0:
            Image.fromarray(self.frame.rgb).save(self.evidence / f'press-unconfirmed-{self.attempts}.png')
            self.phase, self.phase_t = 'retracting', t

