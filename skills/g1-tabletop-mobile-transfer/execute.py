import argparse
from collections import deque
from dataclasses import asdict
import json
import math
from pathlib import Path
from PIL import Image
import pickle
import re
import signal
import subprocess
import sys
import threading
import time
import traceback

import numpy as np
try:
    from ruckig import InputParameter, Result, Ruckig, Trajectory
except ImportError:
    Ruckig = None

ROOT = Path.cwd()
SKILLS = ROOT/'skills'
for name in ('g1-position-velocity-locomotion','g1-decoupled-position-balance','robot-skill-runtime',
             'robot-task-harness','g1-rgbd-tabletop-observation','robot-held-object-guard'):
    sys.path.insert(0,str(SKILLS/name))
sys.path.insert(0,str(SKILLS/"g1-position-velocity-locomotion"))
from robot_runtime import RobotContext
from robot_runtime.g1 import G1Session
from task_harness import TaskHarness
from g1_gr00t_position import DecoupledPosition
from g1_rgbd_observation import G1RgbdObservation, fit_cylinder
from arm import Arm
from locomotion import PositionGait
from transfer import transfer
from dex3 import OpposingContact
from held_effect import Dwell, HeldCondition
from grip_load import GripLoad
from nav import Perception, basis, table_stand, yaw_at, angle_wrap, refine_cylinder, nearby_stances


def plain(x):
    if isinstance(x,np.ndarray):
        return x.tolist()
    if isinstance(x,np.generic):
        return x.item()
    raise TypeError(type(x).__name__)


class AttemptError(RuntimeError):
    def __init__(self,gap,detail):
        self.gap = gap
        super().__init__(detail)


class StopAlignedVision(G1RgbdObservation):
    def __init__(self, *args, **kwargs):
        self.foot_history = deque(maxlen=32)
        super().__init__(*args, **kwargs)

    def foot(self, message):
        super().foot(message)
        if self.feet is not None:
            self.foot_history.append(self.feet)

    def support_at(self, stamp):
        for sample in reversed(self.foot_history.copy()):
            if 0 <= stamp - sample[0] < 100_000_000:
                return sample
        return None


class Control:
    def __init__(self,io,ctx,folder,args):
        self.io,self.ctx,self.folder = io,ctx,folder
        self.sample_color,self.tray_color = args.sample_color,args.tray_color
        self.min_body_travel,self.min_object_travel = args.body_travel,args.object_travel
        self.vision = StopAlignedVision(ROOT,io)
        self.p = Perception(self.vision)
        self.policy = DecoupledPosition(io.actuators,ROOT/'work/resources')
        self.gait = PositionGait(io.actuators,io.stand)
        self.walk_unloaded = True
        self.arms = {name: Arm(name) for name in ('right','left')}
        self.body = self.arms['right']
        self.touch_baseline = {}
        self.image_evidence = []
        self.stop_event = threading.Event()
        self.scan_goal = None
        self.route = None
        self.vision_error = None
        self.rgb_frames = {}
        self.vision_thread = threading.Thread(target=self.vision_loop,daemon=True)
        self.events = (folder/'telemetry.jsonl').open('w', buffering=1)
        self.last_log = 0
        self.enabled = False
        self.stage = 'observe'
        self.state = None
        self.source = None
        self.plan = None
        self.hold = None
        self.held_at = None
        self.object_now = None
        self.visual_stamp = None
        self.route_clearance = .35
        self.pose_unsafe = False
        self.low_support_since = None
        self.manual_stop = False
        self.grip_command = None
        self.adaptive_grip = args.adaptive_grip
        self.grip_wrist_offset = 0.
        self.grip_wrist_stamp = None
        self.vision_thread.start()

    def event(self,name,**data):
        row = dict(event=name,**data)
        self.events.write(json.dumps(row,default=plain)+'\n')
        if name not in ('sample','touch','vision_hold','hold_touch'):
            print(json.dumps(row,default=plain),flush=True)

    def vision_loop(self):
        while not self.stop_event.is_set():
            try:
                snap = self.io.snapshot()
                if not snap['fresh']:
                    self.stop_event.wait(.025)
                    continue
                s = snap['state']
                if self.scan_goal is not None or self.stage.startswith(('observe','search')):
                    self.p.scan(s.stamp_ns,s.xy)
                cameras = list(self.vision.subs)
                for camera in cameras:
                    colors = (self.sample_color,self.tray_color) if camera=='front_rgbd' else (self.sample_color,)
                    support = camera == 'front_rgbd' and self.stage not in ('close', 'load_grip', 'lift')
                    obs = self.p.frame_features(camera,s.stamp_ns,colors,support=support)
                    if obs is not None:
                        self.rgb_frames[camera] = obs
                goal = self.scan_goal
                if goal is not None and (self.route is None or self.route[0] is not goal or s.stamp_ns-self.route[1]>140_000_000):
                    xy,heading,clearance,near = goal
                    point = self.p.waypoint(s.xy, xy, heading, clearance, near,
                                            actual_heading=yaw_at(s.rotation))
                    self.route = (goal,s.stamp_ns,point)
                self.vision_error = None
            except Exception as exc:
                self.vision_error = str(exc)
            self.stop_event.wait(.065)

    def pose(self,state):
        self.body.fk(state.q)
        m,d = self.body.m,self.body.d
        pads = [[m.geom(f'{side}_foot_pad_{i}').id for i in range(4)] for side in ('left','right')]
        pelvis = d.xpos[m.body('pelvis').id]
        soles = np.mean(d.geom_xpos[pads],axis=1)-pelvis
        levels = soles@state.rotation[2]-np.mean(m.geom_size[pads,0],axis=1)
        return np.r_[state.xy,-(np.mean(levels) if state.support_count==2 else min(levels))]

    def observed(self,color,max_age=.6):
        r = self.rgb_frames.get('front_rgbd',{}).get(color)
        if r is not None and 0 <= self.state.stamp_ns-r['stamp'] <= max_age*1e9:
            return r
        return None

    def read(self):
        self.state = self.io.read(.55)
        if self.state is None:
            raise AttemptError('g1-task005-public-wbc-integration','Synchronized public feedback timeout')
        return self.state

    def start(self):
        self.read()
        self.upper = self.state.q.copy()
        self.initial = self.state.q.copy()
        self.start_stamp = self.state.stamp_ns
        self.height = float(np.clip(self.pose(self.state)[2],.62,.75))
        self.command_velocity = np.zeros(3)
        if self.state.support_count!=2 or self.tilt(self.state)>12:
            raise AttemptError('g1-task005-public-wbc-integration','Initial two-foot support unavailable')
        self.io.enable()
        self.enabled = True
        self.event('balance_enabled',height=self.height)
        self.wait(1.4)

    @staticmethod
    def tilt(s):
        return math.degrees(math.acos(float(np.clip(s.rotation[2,2],-1,1))))

    def step(self,velocity=None,*,track_hold=True):
        s = self.read()
        if self.manual_stop:
            raise AttemptError('g1-task005-public-wbc-integration','Local deadline or stop signal')
        tilt = self.tilt(s)
        if tilt>20 or not np.isfinite(tilt):
            self.pose_unsafe = True
            raise AttemptError('g1-task005-public-wbc-integration',f'Pelvis tilt reached {tilt:.1f} deg')
        if s.support_count==0:
            if self.low_support_since is None:
                self.low_support_since = s.stamp_ns
            if s.stamp_ns-self.low_support_since>140_000_000:
                self.pose_unsafe = True
                raise AttemptError('g1-task005-public-wbc-integration','Sustained loss of both foot supports')
        else:
            self.low_support_since = None
        if self.hold is not None and track_hold:
            decision = self.update_hold(s)
            if decision.status=='violated':
                raise AttemptError('g1-opposing-contact-to-off-support-lift',decision.reason)
            if velocity is not None and decision.status!='valid':
                velocity = None
        if self.grip_command is not None and track_hold:
            self.regulate_grip()
        command = np.zeros(3) if velocity is None else np.asarray(velocity)
        self.command_velocity += np.clip(command-self.command_velocity,[-.030,-.028,-.065],[.030,.028,.065])
        if self.policy.last is not None and s.stamp_ns-self.policy.last>40_000_000:
            self.event('policy_history_reinitialized',dt_ns=s.stamp_ns-self.policy.last)
            self.policy.reset()
        blend = float(np.clip((s.stamp_ns-self.start_stamp)/1.3e9,0,1))
        if self.walk_unloaded:
            target = self.gait.command(s,self.command_velocity,(s.stamp_ns-self.start_stamp)*1e-9,blend,self.upper)
        else:
            target = self.policy.command(s,self.command_velocity,self.upper,self.initial,blend,height=self.height)
        try:
            self.io.publish(s,target)
        except RuntimeError as exc:
            if str(exc) not in ('Stale or nonmonotonic command clock',
                               'No unused public command clock within 0.15 s; command not sent'):
                raise
            self.event('stale_command_skipped',ns=s.stamp_ns)
            self.policy.reset()
        if s.stamp_ns-self.last_log>240_000_000:
            self.last_log = s.stamp_ns
            self.event('sample',stage=self.stage,ns=s.stamp_ns,xy=s.xy,
                       yaw=yaw_at(s.rotation),tilt=tilt,support=s.support_count,
                       velocity=self.command_velocity,height_command=self.height)
        return s

    def wait(self,duration):
        stop = self.state.stamp_ns+round(duration*1e9)
        while self.state.stamp_ns<stop:
            self.step()

    def change_height(self,target):
        until = self.state.stamp_ns+3_200_000_000
        while self.state.stamp_ns<until and abs(self.height-target)>.0004:
            self.height += float(np.clip(target-self.height,-.0014,.0014))
            self.step()
        self.wait(.7)
        self.event('stance_height',measured=self.pose(self.state)[2],command=self.height)

    def observe_goal(self,color):
        self.stage = f'search_{color}'
        if self.walk_unloaded and self.observed(color) is None:
            self.switch_balance()
        start = self.state.stamp_ns
        start_yaw = yaw_at(self.state.rotation)
        while self.state.stamp_ns-start<28e9:
            found = self.observed(color)
            if found is not None:
                self.event('target_observed',color=color,center=found['center'],pixels=len(found['cloud']),
                           plane=None if found['plane'] is None else found['plane'][0], ns=found['stamp'])
                return found
            h = yaw_at(self.state.rotation)
            xy = self.state.xy
            if self.p.scan_stamp>0 and self.state.stamp_ns-self.p.scan_stamp<.5e9 and self.p.free(xy,xy,h,self.route_clearance):
                self.step([0.,0.,.43])
            else:
                self.step()
                if self.state.stamp_ns-start>3e9:
                    raise AttemptError('g1-task005-public-wbc-integration',
                                       f'No observed turn clearance while seeking {color}; known={len(self.p.known)} scan={self.p.scan_stamp} error={self.vision_error}')
        raise AttemptError('g1-task005-public-wbc-integration',f'No source-aligned {color} target after scan from heading {start_yaw:.2f}')

    def navigate(self,goal,heading,*,near=False,duration=26.):
        end = self.state.stamp_ns+duration*1e9
        spec = (np.asarray(goal),heading,self.route_clearance,near)
        self.scan_goal = spec
        stalled = None
        settled = Dwell(.24, .10)
        tolerance = .065 if near else .17
        try:
            while self.state.stamp_ns<end:
                s = self.state
                close = np.linalg.norm(goal-s.xy)
                yaw = yaw_at(s.rotation)
                err = angle_wrap(heading-yaw)
                in_position = close < tolerance and abs(err) < (.23 if near else .32)
                settled_now = (in_position and s.support_count == 2 and
                               s.planar_speed < .09 and np.linalg.norm(s.omega) < .35)
                if settled.update(s.stamp_ns, settled_now):
                    return True
                if in_position:
                    self.step()
                    continue
                route = self.route
                if route is None or route[0] is not spec or s.stamp_ns-route[1]>.55e9 or route[2] is None:
                    if stalled is None:
                        stalled = s.stamp_ns
                    if s.stamp_ns-stalled>2.5e9:
                        self.event('nav_blocked',goal=goal,xy=s.xy,near=near,known=len(self.p.known),
                                   obstacles=len(self.p.occupied),error=self.vision_error,
                                   grid=getattr(self.p,'free_failure',None))
                        np.savez_compressed(self.folder/'navigation-observed.npz',
                                            known=np.array(list(self.p.known)),
                                            occupied=np.array(list(self.p.occupied)),xy=s.xy,goal=goal)
                        return False
                    self.step()
                    continue
                stalled = None
                waypoint = route[2]
                delta = waypoint-s.xy
                heading_command = heading if near or close<.19 else math.atan2(delta[1],delta[0])
                error = angle_wrap(heading_command-yaw)
                desired = delta@basis(yaw)
                limit = .15 if near else .24
                lower = .10 if near else .125
                speed = float(np.clip(.38 * max(close - tolerance, 0.) + lower, lower, limit))
                if self.walk_unloaded and not near:
                    speed = .34
                vel = speed*desired/max(np.linalg.norm(desired),speed)
                if self.walk_unloaded and not near:
                    vel = np.array([speed*max(0.,math.cos(error)),0.])
                if close < tolerance or abs(error) > .65 or s.planar_speed > (.22 if near else .30):
                    vel[:] = 0.
                turn_limit = .18 if near else .24
                turn = float(np.clip(1.4*error,-turn_limit,turn_limit))
                if .075<abs(error)<.16:
                    turn = math.copysign(.13,error)
                self.step(np.r_[vel,turn])
            self.event('nav_deadline',goal=goal,xy=self.state.xy,near=near)
            return False
        finally:
            self.scan_goal = None

    def approach(self,color,*,carrying=False):
        self.stage = 'approach_'+color
        rec = self.observed(color)
        if rec is None:
            rec = self.observe_goal(color)
        self.stage = 'approach_' + color
        if not self.walk_unloaded:
            self.wait(.35)
            refreshed = self.observed(color)
            if refreshed is not None:
                rec = refreshed
        stand, heading, inset = table_stand(rec, self.state.xy, .82, .10)
        self.event('table_stand_requested', goal=stand, heading=heading, inset=inset,
                   near=False, xy=self.state.xy)
        if np.linalg.norm(stand - self.state.xy) > .21 and not self.navigate(stand, heading):
            raise AttemptError('g1-task005-public-wbc-integration',
                               'No clear initial approach to observed ' + color + ' work surface')
        if self.walk_unloaded:
            self.switch_balance()
        visited = []
        selected = None
        reached = False
        for _ in range(4):
            rec = self.observed(color)
            if rec is None or rec['plane'] is None:
                break
            xy = self.state.xy.copy()
            current_heading = yaw_at(self.state.rotation)
            sample = nearby_stances(self.p, rec, xy, current_heading, self.route_clearance, tick=self.step)
            if carrying:
                sample = [(point, heading) for point, heading in sample
                          if self.p.free(point, point, heading, self.route_clearance)]
            selected = None
            for point, heading in sample:
                if any(np.linalg.norm(point - past) < .075 for past in visited):
                    continue
                if self.p.waypoint(xy, point, heading, self.route_clearance, True,
                                   actual_heading=current_heading) is not None:
                    selected = point, heading
                    break
            if selected is None:
                self.event('approach_candidates_blocked', color=color,
                           footprint_valid=len(sample), xy=xy)
                break
            stand, heading = selected
            visited.append(stand)
            self.event('approach_candidate', color=color, goal=stand, heading=heading,
                       footprint_valid=len(sample), xy=xy)
            if self.navigate(stand, heading, near=True, duration=15.):
                reached = True
                break
        if not reached:
            np.savez_compressed(self.folder/'stance-observed.npz',
                                known=np.array(list(self.p.known)), occupied=np.array(list(self.p.occupied)),
                                xy=self.state.xy)
            raise AttemptError('g1-task005-public-wbc-integration',
                               'No reachable clear stance for observed ' + color + ' work surface')
        self.wait(.65)
        rec = self.observed(color)
        if rec is None or rec['plane'] is None:
            raise AttemptError('g1-task005-public-wbc-integration','Target or support plane unavailable at stance')
        self.save_image('front_rgbd',f'stand-{color}')
        self.event('table_stand_reached',color=color,center=rec['center'],root=self.pose(self.state),
                   plane=rec['plane'][0], ns=rec['stamp'])
        return rec

    def worker_plan(self,request,number):
        request_file = self.folder/f'grasp-input-{number}.pkl'
        output_file = self.folder/f'grasp-plan-{number}.pkl'
        with request_file.open('wb') as f:
            pickle.dump(request,f)
        with (self.folder/f'planner-{number}.log').open('wb') as log:
            proc = subprocess.Popen(['nice','-n','8',sys.executable,str(Path(__file__).with_name('arm.py')),
                                     str(request_file),str(output_file)],stdout=log,stderr=subprocess.STDOUT)
            start = time.monotonic()
            try:
                while proc.poll() is None and time.monotonic()-start<60.:
                    self.step()
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=.4)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
        if output_file.is_file():
            with output_file.open('rb') as f:
                return pickle.load(f)
        self.event('planner_unavailable',code=proc.returncode,elapsed=time.monotonic()-start)
        return None

    def move_arm(self,points,idx,*,speed=.58,tactile=False,nominal_start=None):
        previous = self.upper[idx].copy() if nominal_start is None else nominal_start[idx].copy()
        generator = Ruckig(1, .02) if Ruckig is not None and self.stage == 'arm_transit' else None
        for waypoint_index,point in enumerate(points):
            goal = np.asarray(point)[idx]
            duration = max(.18, float(np.max(abs(goal-previous)))/speed)
            trajectory = None
            if generator is not None:
                span = float(np.max(abs(goal - previous)))
                if span < 1e-6:
                    continue
                limits = InputParameter(1)
                limits.current_position = [0.]
                limits.target_position = [1.]
                limits.max_velocity = [speed / span]
                limits.max_acceleration = [2.4 / span]
                limits.max_jerk = [18. / span]
                trajectory = Trajectory(1)
                if generator.calculate(limits, trajectory) != Result.Working:
                    raise AttemptError('g1-transit-hand-configuration-and-contact',
                                       'Arm segment could not be time parameterized')
                duration = trajectory.duration
            origin = previous.copy()
            start = self.state.stamp_ns
            progressed = 0
            last_step = start
            while progressed<duration*1e9:
                alpha = min(1.,progressed/(duration*1e9)+.02/duration)
                if trajectory is not None:
                    alpha = trajectory.at_time(min(duration, progressed * 1e-9 + .02))[0][0]
                command = origin+(goal-origin)*alpha
                if self.stage in ('open_descent','lift') and self.grasp_arm is not None:
                    nominal = point.copy()
                    nominal[idx] = command
                    uncorrected = ~np.isin(idx, self.grasp_arm.ids)
                    self.upper[idx[uncorrected]] = command[uncorrected]
                    self.execute_wrist_reference(nominal)
                else:
                    self.upper[idx] = command
                s = self.step()
                if self.stage != 'lift' or (self.grip_command is not None and
                                              min(self.grip_command.loads) > .5 and
                                              min(self.grip_command.filtered) > 1.6):
                    progressed += min(40_000_000, s.stamp_ns-last_step)
                last_step = s.stamp_ns
                if s.stamp_ns-start > (duration*2+1.)*1e9:
                    raise AttemptError('g1-opposing-contact-to-off-support-lift',
                                       'Lift progression paused for insufficient contact load')
                if np.max(np.abs(s.q[idx]-self.upper[idx]))>(.21 if self.stage=='arm_transit' else .16):
                    raise AttemptError('g1-transit-hand-configuration-and-contact','Measured arm diverged from planned sweep')
                if tactile:
                    tactile_sample = self.io.snapshot()['tactile']
                    contact = tactile_sample['forces']
                    if not tactile_sample['fresh']:
                        raise AttemptError('g1-transit-hand-configuration-and-contact','Tactile feedback aged out during arm transit')
                    high = {k:v for k,v in contact.items()
                            if v-self.touch_baseline.get(k,0.)>1.0}
                    if not high and self.stage=='arm_transit':
                        arm = self.grasp_arm
                        root = self.pose(s)
                        predicted = s.q.copy()
                        predicted[idx] = (s.q[idx]+self.upper[idx])*.5
                        arm.transit_margin = .017
                        try:
                            room = (arm.self_clear(predicted) and
                                    arm.support_clear(predicted,root,s.rotation,
                                                      self.plan['surface'],self.plan['plane']))
                        finally:
                            arm.transit_margin = 0.
                        if not room:
                            self.event('measured_sweep_not_clear',waypoint=waypoint_index,body=root,
                                       measured=s.q[idx],command=self.upper[idx])
                            raise AttemptError('g1-transit-hand-configuration-and-contact','Measured posture no longer certified ahead of hand transit')
                    if high:
                        self.event('unexpected_touch',forces=high,baseline=self.touch_baseline,waypoint=waypoint_index,
                                   stage=self.stage,command=self.upper[idx],measured=s.q[idx],
                                   body=self.pose(s),region_frame=tactile_sample['stamp_ns'])
                        self.save_image('front_rgbd','contact-interrupted')
                        raise AttemptError('g1-transit-hand-configuration-and-contact','Unexpected hand contact during open-hand sweep')
            previous = goal

    def execute_wrist_reference(self, nominal):
        state = self.state
        arm = self.grasp_arm
        corrected, position_error, angle_error = arm.compensate(
            nominal, state.q, self.plan['root'], self.plan['base_R'],
            self.pose(state), state.rotation, self.plan['thumb_axis'] * self.grip_wrist_offset)
        if position_error > .016 or angle_error > .14:
            self.event('pelvis_compensation_residual', position_error=position_error,
                       angle_error=angle_error, stage=self.stage)
            raise AttemptError('g1-transit-hand-configuration-and-contact',
                               'Wrist reference fell outside bounded pelvis compensation')
        if abs(self.grip_wrist_offset) > .0001:
            candidate = state.q.copy()
            candidate[arm.ids] = corrected
            candidate[arm.fingers] = self.upper[arm.fingers]
            if not (arm.self_clear(candidate) and arm.support_clear(
                    candidate, self.pose(state), state.rotation,
                    self.plan['surface'], self.plan['plane'])):
                raise AttemptError('g1-transit-hand-configuration-and-contact',
                                   'Tactile wrist correction lacks certified clearance')
        change = corrected - self.upper[arm.ids]
        self.upper[arm.ids] += np.clip(change, -.023, .023)

    def regulate_grip(self):
        sample = self.io.snapshot()['tactile']
        if not sample['fresh']:
            return
        forces = {name: max(0., value - self.touch_baseline.get(name, 0.))
                  for name, value in sample['forces'].items()}
        self.upper[self.plan['spec']['ids']] = self.grip_command.update(sample['stamp_ns'], forces)
        load = self.grip_command
        if self.adaptive_grip and self.stage in ('load_grip','lift') and load.last != self.grip_wrist_stamp:
            self.grip_wrist_stamp = load.last
            thumb, other = load.filtered
            if min(thumb, other) > .12 and max(thumb, other) > 2.:
                difference = thumb - other
                if abs(difference) > .85:
                    change = float(np.clip(.00012 * difference, -.00075, .00075))
                    updated = float(np.clip(self.grip_wrist_offset + change, -.012, .012))
                    self.grip_wrist_offset = updated
        if self.grip_command.overload:
            raise AttemptError('g1-opposing-contact-to-off-support-lift',
                               'Sustained high force after opposing closure')

    def update_hold(self,s):
        data = self.io.snapshot()['tactile']
        self.hold.touch(data['stamp_ns'],{k:max(0.,v-self.touch_baseline.get(k,0.)) for k,v in data['forces'].items()})
        if self.last_hold_touch != data['stamp_ns']:
            self.last_hold_touch = data['stamp_ns']
            self.event('hold_touch',ns=data['stamp_ns'],forces=data['forces'],
                       palm_offset_m=self.grip_wrist_offset)
        age = self.plan['spec']['height']
        if s.stamp_ns-(self.held_at or 0)>=0:
            root = self.pose(s)
            w,R = self.grasp_arm.wrist_pose(s.q,root,s.rotation)
            reference = w+R@self.plan['spec']['center']
            sightings = [rec for camera in self.rgb_frames.values() if (rec:=camera.get(self.sample_color)) is not None
                         and 0<=s.stamp_ns-rec['stamp']<.57e9
                         and np.linalg.norm(rec['center']-reference)<.12]
            if sightings:
                rec = max(sightings,key=lambda r:r['stamp'])
                if self.visual_stamp is None or rec['stamp']>self.visual_stamp:
                    cloud = rec['cloud']
                    z = float(np.quantile(cloud[:,2],.96))
                    lower = z-age-.008
                    self.object_now = rec
                    self.visual_stamp = rec['stamp']
                    self.hold.see(dict(stamp_ns=rec['stamp'],associated=True,bottom_lower_bound=lower))
                    self.event('vision_hold',ns=rec['stamp'],camera=rec['camera'],bottom_lower_bound=lower,
                               observed=rec['center'],pose_hint=reference)
        return self.hold.check(s.stamp_ns)

    def switch_balance(self):
        self.wait(.9)
        s = self.state
        if s.support_count!=2 or self.tilt(s)>12 or s.planar_speed>.12:
            raise AttemptError('g1-task005-public-wbc-integration','Cannot switch to manipulation balance outside quiet double support')
        self.upper = s.q.copy()
        self.initial = s.q.copy()
        self.start_stamp = s.stamp_ns
        self.height = float(np.clip(self.pose(s)[2],.61,.77))
        self.walk_unloaded = False
        self.policy.reset()
        self.wait(1.5)

    def pickup(self):
        if self.walk_unloaded:
            self.switch_balance()
        self.stage = 'plan_grasp'
        observed = self.observed(self.sample_color)
        if not observed or observed['plane'] is None:
            raise AttemptError('g1-dex3-arm-path-and-pickup-effect','Red cylinder has no current support-plane estimate')
        reach = np.linalg.norm(observed['center'][:2] - self.state.xy)
        stance = -.056 if reach > .43 else -.009
        self.change_height(float(np.clip(observed['plane'][0]+stance,.60,.66)))
        found = None
        for number in range(1,3):
            observed = self.observed(self.sample_color)
            if observed is None or observed['plane'] is None:
                break
            plane,surface = observed['plane']
            fit = fit_cylinder(observed['cloud'],plane)
            if fit is None:
                break
            center,radius,height = refine_cylinder(observed['cloud'],plane,fit)
            root = self.pose(self.state)
            self.event('measured_pickup_geometry',center=center, radius=radius,height=height,root=root,plane=plane)
            found = self.worker_plan(dict(q=self.state.q,root=root,R=self.state.rotation,
                                          center=center,radius=radius,height=height,plane=plane,surface=surface),number)
            if found:
                break
            if number==1:
                self.change_height(float(np.clip(self.height + (.038 if stance < -.04 else -.055), .59, .72)))
        if found is None:
            raise AttemptError('g1-dex3-arm-path-and-pickup-effect','No staged, collision-checked grasp, descent and lift from these observed poses')
        found['radius'] = radius
        self.plan = found
        spec = found['spec']
        arm = self.grasp_arm = self.arms[found['side']]
        self.vision.subscribe(found['side'] + '_wrist_rgbd')
        ids = np.r_[arm.ids, spec['ids']]
        self.event('staged_grasp_found',side=found['side'], transit=len(found['path']),
                   entry_gap=spec['entry_gap'],table_gap=spec['table_gap'],distances=spec['distances'],
                   grasp_raise=found['grasp_raise'], force_share=found['force_share'],
                   wrench_capacity=found['wrench_capacity'])
        self.stage = 'arm_transit'
        start = self.state.stamp_ns
        samples = {}
        while self.state.stamp_ns-start<.32e9:
            self.step()
            tactile = self.io.snapshot()['tactile']
            if tactile['fresh']:
                samples[tactile['stamp_ns']] = tactile['forces']
        if len(samples)<4:
            raise AttemptError('g1-transit-hand-configuration-and-contact','Hand feedback baseline is stale')
        for key in next(iter(samples.values())):
            values = [v.get(key,0.) for v in samples.values()]
            if max(values)-min(values)>.65:
                raise AttemptError('g1-transit-hand-configuration-and-contact','Hand contact changed before arm transit')
            self.touch_baseline[key] = float(np.median(values))
        self.event('hand_force_baseline',forces=self.touch_baseline)

        self.move_arm(found['path'][1:],ids,speed=.36,tactile=True)
        self.stage = 'open_descent'
        self.move_arm(found['descent'],ids,speed=.39,tactile=True)
        self.stage = 'close'
        side = found['side']
        thumb_regions = tuple(f'{side}_{name}' for name in spec['contacts'] if name.startswith('thumb_'))
        opposing_regions = tuple(f'{side}_{name}' for name in spec['contacts'] if not name.startswith('thumb_'))
        check = OpposingContact(spec, min_force_n=.13, dwell_s=.12)
        fingers = spec['ids']
        self.grip_command = GripLoad(self.upper[fingers], spec['tight'], self.io.limits[fingers],
                                     (thumb_regions, opposing_regions), found['force_share'])
        start = self.state.stamp_ns
        contact = None
        stamp = None
        retained_contact = Dwell(.12, .080)
        close_visual_stamp = None
        ready = False
        self.save_image('front_rgbd', 'before-close')
        while self.state.stamp_ns - start < 6.2e9:
            self.execute_wrist_reference(found['descent'][-1])
            s = self.step()
            t = self.io.snapshot()['tactile']
            if not t['fresh'] or t['stamp_ns'] is None or t['stamp_ns'] == stamp:
                continue
            stamp = t['stamp_ns']
            observation = self.observed(self.sample_color)
            if observation is not None and observation['stamp'] != close_visual_stamp:
                close_visual_stamp = observation['stamp']
                matched = self.vision.matching(close_visual_stamp)
                if matched is not None:
                    wrist, wrist_rotation = self.grasp_arm.wrist_pose(matched.q, self.pose(matched), matched.rotation)
                    self.event('closure_observation', ns=close_visual_stamp,
                               measured_sample=observation['center'], wrist=wrist,
                               expected_sample=wrist + wrist_rotation @ spec['center'])
            relative = {k: max(0., v - self.touch_baseline.get(k, 0.)) for k, v in t['forces'].items()}
            contact = check.update(stamp*1e-9, relative)
            self.event('touch', ns=stamp, **asdict(contact), commanded=self.upper[fingers],
                       actual=s.q[fingers], force_by_region=t['forces'])
            ready = retained_contact.update(stamp, min(contact.thumb_n, contact.opposing_n) > .30)
            if contact.status == 'opposing_contact' and ready:
                self.event('opposing_contact_acquired', thumb=contact.thumb_n,
                           opposition=contact.opposing_n, sustained_s=contact.continuous_s)
                break
        self.save_image('front_rgbd', 'after-close')
        if contact is None or contact.status != 'opposing_contact' or not ready:
            self.event('grasp_contact_unverified', status=None if contact is None else asdict(contact))
            raise AttemptError('g1-opposing-contact-to-off-support-lift',
                               'Closure lacked fresh sustained opposing tactile forces')
        self.hold = HeldCondition(plane,(thumb_regions,opposing_regions),force_threshold=.12)
        self.held_at = self.state.stamp_ns
        self.last_hold_touch = None
        self.grip_command.preload = True
        self.stage = 'load_grip'
        load_deadline = self.state.stamp_ns + 1_350_000_000
        load_ready = Dwell(.10, .080)
        while self.state.stamp_ns < load_deadline:
            self.execute_wrist_reference(found['descent'][-1])
            self.step()
            load = self.grip_command
            if load_ready.update(load.last, min(load.filtered) > 2.35 and
                                 min(load.loads) > .5 and min(load.finger_loads) > .25):
                self.event('grip_preload_verified', loads=load.loads, filtered=load.filtered)
                break
        else:
            raise AttemptError('g1-opposing-contact-to-off-support-lift',
                               'Grip preload did not reach continuous load')
        self.stage = 'lift'
        self.move_arm(found['lift'],arm.ids,speed=.26,nominal_start=found['descent'][-1])
        self.save_image('front_rgbd', 'after-lift')
        self.wait(.8)
        if not self.hold.promote(self.state.stamp_ns):
            raise AttemptError('g1-opposing-contact-to-off-support-lift',
                               'Independent lift of at least 4 cm was not sustained in RGB-D and touch')
        self.source = self.object_now['center'].copy()
        self.carry_start = self.state.xy.copy()
        self.save_image('front_rgbd','independent-lift')
        self.event('lift_verified',ns=self.state.stamp_ns,source=self.source,
                   qualified=self.hold.qualified,xy=self.carry_start)
        return dict(ok=True,stage='lift_verified')

    def settle_before_stop(self):
        if not self.enabled or self.pose_unsafe or self.manual_stop or self.state is None:
            return
        if self.tilt(self.state)>13 or self.state.support_count==0:
            return
        if self.hold is None:
            self.upper = self.state.q.copy()
            self.grip_command = None
        deadline = self.state.stamp_ns + 1_600_000_000
        good = Dwell(.24, .10)
        while self.state.stamp_ns < deadline:
            state = self.step(track_hold=False)
            if good.update(state.stamp_ns, state.support_count == 2 and
                           state.planar_speed < .07 and np.linalg.norm(state.omega) < .40):
                return

    def save_image(self, camera, name):
        pair = self.vision.pair.get(camera)
        if pair is not None:
            stamp,image,_ = pair
            self.image_evidence.append((name,stamp,image))

    def flush_images(self):
        for name,stamp,image in self.image_evidence:
            view = np.frombuffer(image.data,dtype=np.uint8).reshape(image.height,image.step)
            rgb = np.asarray(view[:,:image.width*3].reshape(image.height,image.width,3))
            Image.fromarray(rgb).save(self.folder/f'{name}-{stamp}.jpg',quality=87)

    def physical(self):
        deadline = time.monotonic()+.45
        last = None
        good = False
        while time.monotonic()<deadline:
            s = self.io.read(.12)
            if s is None:
                continue
            feet = self.vision.support_at(s.stamp_ns)
            root = self.pose(s)
            last = dict(ns=s.stamp_ns,height=root[2],tilt=self.tilt(s),support=s.support_count,
                        speed=s.planar_speed,omega=float(np.linalg.norm(s.omega)),
                        feet=None if feet is None else feet[1])
            good = bool(s.support_count==2 and root[2]>=.5 and last['tilt']<=20 and
                        last['speed']<.08 and last['omega']<.45 and feet is not None and
                        min(feet[1])>1 and 0<=s.stamp_ns-feet[0]<100_000_000)
        end = self.folder/'physical-stop.json'
        end.write_text(json.dumps(dict(standing_confirmed=good,observation=last),default=plain))
        return dict(confirmed=good,epoch=self.io.epoch,source_stamp_ns=None if last is None else last['ns'],evidence=[str(end)])

    def observe_entry(self,_):
        self.read()
        return dict(ok=True,ns=self.state.stamp_ns,tilt=self.tilt(self.state))

    def close(self):
        self.stop_event.set()
        self.vision_thread.join(1.0)
        self.vision.close()
        self.events.close()
        self.flush_images()


def write_result(path, value):
    path.write_text(json.dumps(value,default=plain,indent=2)+'\n')


def execute(args):
    folder = ROOT/'evidence'/args.label
    folder.mkdir(parents=True,exist_ok=True)
    goal = (ROOT/'TASK.txt').read_text()
    task = TaskHarness(folder/'task.json',task_id=args.task_id or ROOT.name,
                       goal=goal,evidence_roots=[folder])
    ctx = RobotContext(folder/'runtime',library_roots=[SKILLS],resource_roots=[SKILLS])
    io = G1Session(ROOT,on_observation=ctx.observe)
    ctx.bind(io)
    c = None
    stop = None
    result = None
    def close_driver():
        script = './practice_stop.sh' if args.kind=='practice' else './stop_robot.sh'
        p = subprocess.run([script],cwd=ROOT,capture_output=True,text=True,timeout=20)
        f = folder/'driver-stop.json'
        write_result(f,dict(exit_code=p.returncode,stdout=p.stdout,stderr=p.stderr))
        return dict(closed=p.returncode==0,evidence=[str(f)])
    try:
        io.read(5.)
        c = Control(io,ctx,folder,args)
        signal.signal(signal.SIGTERM,lambda *_: setattr(c,'manual_stop',True))
        signal.signal(signal.SIGINT,lambda *_: setattr(c,'manual_stop',True))
        task.attach(ctx)
        task.register('initial_feedback',c.observe_entry,role='observe',source='robot-skill-runtime')
        task.call('initial_feedback',decision_id=f'{args.label}-observation',rationale='Check fresh named public feedback before activating balance')
        def motion(_):
            try:
                c.start()
                if args.stage!='grasp':
                    source = c.observed(c.sample_color)
                    already_near = (source is not None and source['plane'] is not None
                                    and np.linalg.norm(source['center'][:2]-c.state.xy)<.49)
                    if not already_near:
                        c.approach(c.sample_color)
                elif args.kind!='practice':
                    raise ValueError('Isolated grasp stage is available for scoped practice only')
                if args.stage=='navigate':
                    return dict(ok=True,stage='source_approach')
                pickup_result = c.pickup()
                return transfer(c,AttemptError) if args.stage=='full' else pickup_result
            except AttemptError as err:
                try:
                    c.settle_before_stop()
                except (RuntimeError,ValueError) as stop_error:
                    c.event('balance_settle_unavailable',reason=str(stop_error))
                return dict(ok=False,stage=c.stage,reason=str(err),gap=err.gap)
        task.register('tabletop_mobile_pickup',motion,role='act',
                      source='g1-decoupled-position-balance,g1-rgbd-tabletop-observation,g1-dex3-cylinder-preshape,observed-support-arm-path,robot-held-object-guard')
        result = task.call('tabletop_mobile_pickup',decision_id=f'{args.label}-motion',
                           rationale='Compose public observation, decoupled balance and staged Dex3 pickup')
        print('ACTION',json.dumps(result,default=plain),flush=True)
    except Exception as error:
        traceback.print_exc()
        result = dict(ok=False,reason=str(error),stage=None if c is None else c.stage)
    finally:
        write_result(folder/'action-result.json',result)
        value = result.get('value',result) if isinstance(result,dict) else {}
        value = value if isinstance(value,dict) else {}
        if not value.get('ok') and hasattr(task,'session') and task.session:
            ident = value.get('gap','g1-task005-public-wbc-integration')
            detail = value.get('reason',result.get('reason','Unknown failure'))
            why = dict(classification='composition_failure',hypothesis=str(detail),generalizable=True,
                       capability_class='g1_mobile_controller_composition',description='Compose sensed stance, clear actuation, and verified pickup',
                       attempted=[dict(approach=str(value.get('stage','initialization')),
                                       source='public G1 skills and current ROS feedback',result=str(detail))],
                       status='open',closed_by=None)
            try:
                task.gap(ident,why,evidence_refs=[folder/'action-result.json'],
                         attempted=[f'{args.label}-motion'] if 'value' in result else [])
            except Exception:
                traceback.print_exc()
        if c is not None and c.enabled:
            try:
                stop = task.stop_session(stop=io.stop,verify_physical=c.physical,
                                         close_driver=close_driver,reason='Attempt complete or controlled abort')
            except Exception:
                traceback.print_exc()
        write_result(folder/'stop-result.json',stop)
        if stop is None or not stop.get('driver') or not stop['driver'].get('closed'):
            try:
                if c is not None and c.enabled and (stop is None or not (stop.get('control') or {}).get('control_disabled')):
                    retry = io.stop()
                    write_result(folder/'stop-retry.json',asdict(retry))
                if c is not None and c.enabled and not (folder/'physical-stop.json').exists():
                    c.physical()
            except Exception:
                traceback.print_exc()
            finally:
                io.close()
                close_driver()
        if c is not None:
            c.close()
        print('STOP',json.dumps(stop,default=plain),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--kind',choices=('practice','formal'),required=True)
    parser.add_argument('--label',required=True)
    parser.add_argument('--stage',choices=('navigate','pickup','full','grasp'),default='full')
    parser.add_argument('--task-id')
    parser.add_argument('--adaptive-grip', action='store_true',
                        help='Evaluate bounded tactile wrist compensation during preload and lift.')
    parser.add_argument('--sample-color',choices=('red','blue'),default='red')
    parser.add_argument('--tray-color',choices=('red','blue'),default='blue')
    parser.add_argument('--body-travel',type=float,default=1.0)
    parser.add_argument('--object-travel',type=float,default=1.2)
    args = parser.parse_args()
    if (not re.fullmatch(r'[A-Za-z0-9_-]{1,48}',args.label)
            or args.sample_color==args.tray_color
            or not all(math.isfinite(x) and x>0 for x in (args.body_travel,args.object_travel))):
        parser.error('Use a local attempt label, two distinct supported colors and positive travel requirements.')
    execute(args)
