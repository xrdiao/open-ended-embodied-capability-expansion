import math

import numpy as np
from scipy.spatial.transform import Rotation

from nav import basis, yaw_at


def transfer(control, error):
    c = control
    c.stage = 'preserve_grasp_and_retreat'
    arm = c.grasp_arm
    digits = c.plan['spec']['ids']
    radius = float(c.plan['radius'])
    height = float(c.plan['spec']['height'])
    c.route_clearance = .45
    c.wait(.4)
    heading = yaw_at(c.state.rotation)
    c.route_clearance = .33
    retreat = c.state.xy - basis(heading)[:,0]*.45
    if not c.navigate(retreat,heading,near=True,duration=11.):
        raise error('g1-task005-public-wbc-integration','Held sample, but no observed clearance for retreat')
    c.route_clearance = .44
    c.stage = 'carry_to_receptacle'
    c.change_height(.73)
    tray = c.approach(c.tray_color,carrying=True)
    if c.object_now is None or c.hold.check(c.state.stamp_ns).status!='valid':
        raise error('g1-opposing-contact-to-off-support-lift','Object not independently observed at destination')
    body_distance = np.linalg.norm(c.state.xy-c.carry_start)
    object_distance = np.linalg.norm(c.object_now['center'][:2]-c.source[:2])
    c.event('carry_displacement',robot=body_distance,object=object_distance)
    if body_distance<c.min_body_travel+.02 or object_distance<c.min_object_travel+.02:
        raise error('g1-task005-public-wbc-integration','Current carry did not establish the required net displacements')

    c.stage = 'plan_release'
    cloud = tray['cloud']
    xy_bounds = np.quantile(cloud[:,:2],[.04,.96],axis=0)
    target_xy = xy_bounds.mean(axis=0)
    if np.any(xy_bounds[1]-xy_bounds[0]<2*radius+.035):
        raise error('g1-task005-public-wbc-integration','Visible blue tray is too narrow or its interior is occluded')
    middle = cloud[np.all(abs(cloud[:,:2]-target_xy) < (xy_bounds[1]-xy_bounds[0])*.30,axis=1)]
    if len(middle)<30:
        raise error('g1-task005-public-wbc-integration','Blue tray interior has insufficient depth support')
    tray_floor = float(np.quantile(middle[:,2],.40))
    _,surface = tray['plane']
    surface = np.concatenate((surface,cloud[::3]))
    q = c.state.q.copy()
    root = c.pose(c.state)
    base_R = c.state.rotation
    w,R = arm.wrist_pose(q,root,base_R)
    current_center = w+R@c.plan['spec']['center']
    place_angle = yaw_at(base_R)
    orientation = Rotation.from_euler('z',place_angle).as_matrix() @ Rotation.from_euler('x',c.plan['spec']['roll']).as_matrix()
    final_center = np.r_[target_xy,tray_floor+height*.5+.013]
    via_center = [current_center+[0,0,.045],np.r_[target_xy,max(final_center[2]+.12,current_center[2]+.045)]]
    initial_wp = w
    final_wp = final_center-orientation@c.plan['spec']['center']
    vias = np.asarray(via_center)-orientation@c.plan['spec']['center']
    segments = []
    for wp in (*vias,final_wp):
        steps = max(2,int(np.ceil(np.linalg.norm(wp-initial_wp)/.028)))
        segments.extend(np.linspace(initial_wp,wp,steps+1)[1:])
        initial_wp = wp
    # Create a new support index because the arm is now facing the destination.
    arm.support_hull = None
    path = arm.curve(q,root,base_R,segments,orientation,tray_floor,surface)
    if path is None:
        raise error('g1-task005-public-wbc-integration','Observed tray has no collision-checked release path from current stance')
    c.event('release_target',position=final_center,floor=tray_floor,bounds=xy_bounds)
    c.stage = 'lower_to_tray'
    c.move_arm(path,arm.ids,speed=.38)
    c.wait(.35)
    current = c.object_now
    if current is None or np.linalg.norm(current['center'][:2]-target_xy)>.045:
        raise error('g1-task005-public-wbc-integration','Independent object observation remained outside tray deposit region')
    c.stage = 'release'
    c.hold = None
    c.grip_command = None
    grip = c.upper.copy()
    opened = grip.copy()
    opened[digits] = c.plan['spec']['opened']
    c.move_arm([opened],digits,speed=.65)
    c.wait(.35)
    lift = [x.copy() for x in reversed(path[:-1])]
    for x in lift:
        x[digits] = opened[digits]
    c.move_arm(lift[:max(2,len(lift)//3)],np.r_[arm.ids,digits],speed=.4)
    c.stage = 'verify_release'
    first = None
    previous = None
    end = c.state.stamp_ns+3.1e9
    while c.state.stamp_ns<end:
        s = c.step()
        rec = c.observed(c.sample_color)
        if rec is None or (previous is not None and rec['stamp']<=previous['stamp']):
            continue
        object_cloud = rec['cloud']
        center = rec['center']
        b = np.quantile(object_cloud[:,:2],[.025,.975],axis=0)
        top = float(np.quantile(object_cloud[:,2],.96))
        beneath = b[0] >= xy_bounds[0]+.006
        above = b[1] <= xy_bounds[1]-.006
        dt = 0 if previous is None else (rec['stamp']-previous['stamp'])*1e-9
        speed = None if not dt else float(np.linalg.norm(center-previous['center'])/dt)
        tactile = c.io.snapshot()['tactile']
        separated = bool(tactile['stamp_ns'] is not None and
                         0<=s.stamp_ns-tactile['stamp_ns']<90_000_000 and
                         max((v for k,v in tactile['forces'].items() if k.startswith(arm.m.body(arm.wrist).name.split('_')[0]+'_')),default=0)<.13)
        valid = bool(np.all(beneath)&np.all(above) and abs(top-height-tray_floor)<.025 and separated and
                     (speed is None or speed <= .04) and s.support_count==2 and c.tilt(s)<=20 and c.pose(s)[2]>=.5)
        c.event('release_observation',ns=rec['stamp'],center=center,linear_speed=speed,
                in_tray=bool(np.all(beneath)&np.all(above)),estimated_bottom=top-height,
                separated=separated,valid=valid)
        previous = rec
        if not valid:
            first = None
        elif first is None:
            first = rec['stamp']
        elif (rec['stamp']-first)>=.60e9:
            return dict(ok=True,stage='release_observed',linear_speed=speed,object_axis_spin='unobservable_from_color_depth')
    raise error('g1-task005-public-wbc-integration','Released sample lacked a sustained in-tray and stationary observation')
