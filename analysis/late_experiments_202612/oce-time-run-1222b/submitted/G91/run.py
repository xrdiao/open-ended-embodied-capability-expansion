import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import json
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from g1 import states,send
from model import Q0,TAU_LIMIT
from control import Controller,blend,smooth
from grasp import Arms,squat
from walk import Shuffle
from place import Place

with open('target.json') as f:
    target=json.load(f)
marker=np.array(target['center_m'])
half_size=.5*np.array(target['box_dimensions_m'])
radius=target['radius_m']
c=Controller()
arms=Arms(c.m)
kp=np.array([120,130,100,150,60,50]*2+[110,130,130]+[48,48,30,45,15,12,12]*2)
kd=np.array([5,5,4,6,3,3]*2+[5,5,5]+[3,3,2,3,1,1,1]*2)
gait=None
placer=None
carry_start=9.75
com_rel=np.array([.067,0.])
for i,s in enumerate(states()):
    t=s[0]
    c.read(s)
    startup=np.clip(kp*(Q0-s[8:37])-kd*s[43:72],-TAU_LIMIT,TAU_LIMIT)
    if t<.19:
        if i==0:
            box=s[79:82].copy()
        send(startup)
        continue
    if i==95:
        c.anchor=c.d.site_xpos[:2].copy()
        c.anchor[:,2]=.005
        v,q_squat,_,_,cost=squat(c.m,c.anchor,box)
        print('pickup',box.round(3),'pose',v[:4].round(3),'cost',round(cost,5),file=sys.stderr,flush=True)
        base_start=np.array([c.anchor[:,0].mean()+.015,c.anchor[:,1].mean(),.724])
        base_approach=q_squat[:3].copy()
        base_approach[1]=base_start[1]
        arm_plan=q_squat[22:].copy()
        arm_plan[1]+=.13
        arm_plan[8]-=.13
        held_box=box.copy()
        q_touch=arm_plan.copy()
    descent=smooth((t-1.)/2.9)
    ascent=smooth((t-6.2)/3.0)
    p=base_start+(base_approach-base_start)*descent
    p+=(np.array([.009,0,.705])-base_approach)*ascent
    pitch=v[2]*descent+(.025-v[2])*ascent
    w=q_squat[19:22]*descent+(np.array([0,0,.13])-q_squat[19:22])*ascent
    q=Q0[15:]+(arm_plan-Q0[15:])*descent
    if t<4.3:
        held_box=.97*held_box+.03*s[79:82]
    grip=smooth((t-4.45)/1.25)
    if 3.05<t<carry_start:
        if t<3.06:
            arms.q[:]=q.reshape(2,7)
        if i%5==0 or t<3.06:
            gap=.050-.066*grip
            lift_target=blend(held_box,np.array([.397,0,.655]),(t-6.2)/3.0)
            centers=lift_target+np.array([[-.018,.18+gap,.064],[-.018,-.18-gap,.064]])
            r=Rotation.from_euler('y',.60-.25*ascent).as_matrix()
            q_touch=arms.solve(c.d.qpos,w,centers,[r,r])
        q=blend(q,q_touch,(t-3.05)/.95)
    r=Rotation.from_euler('y',pitch).as_matrix()
    if t>=carry_start:
        if gait is None:
            gait=Shuffle(c.d.site_xpos[:2],marker[0]-.440,marker[1])
            box_speed=np.zeros(3)
            prev_box=s[79:82].copy()
        box_speed=.965*box_speed+.035*(s[79:82]-prev_box)*500.
        prev_box=s[79:82].copy()
        relative=c.d.subtree_com[1,:2]-s[1:3]+(s[79:81]-s[1:3])/35.
        com_rel=.985*com_rel+.015*np.clip(relative,[-.08,-.08],[.14,.08])
        q=q_touch
        com_pos=c.d.subtree_com[1]+(s[79:82]-c.d.subtree_com[1])/35.
        com_vel=c.d.subtree_linvel[1]+(box_speed-c.d.subtree_linvel[1])/35.
        clock=max(0.,t-carry_start-.91)
        p,vel,acc,feet,footvel,footaccel,support=gait.update(clock,c.d,com_rel,com_pos,com_vel)
        p=blend(np.array([.009,0,.705]),p,(t-carry_start)/1.)
        if gait.done and placer is None:
            placer=Place(c,arms,s,marker,radius,half_size,w,q)
            place_start=t
            print('place start',round(t,3),'box',s[79:86].round(4),'stance',placer.feet.round(4),
                  'squat',placer.low_pos.round(4),placer.low_pitch,placer.offsets.round(4),file=sys.stderr,flush=True)
        if placer is None:
            com_goal=p.copy()
            com_goal[:2]+=com_rel
            hand_forces=np.array([[0,-22.,0],[0,22.,0]])
            u=c.move(p,r,np.r_[w,q],feet,support,vel,footvel,acc,footaccel,
                     box_mass=1.,hand_forces=hand_forces,walking=True,sliding=gait.sliding,
                     centroid=(com_pos,com_vel,com_goal))
            if i%250==0:
                print('carry',round(t,3),gait.index,gait.phase,'box',s[79:82].round(3),file=sys.stderr,flush=True)
        else:
            p,r,upper,vel,acc,force,load,error,bottom,tilt=placer.update(t-place_start,c,s,box_speed,i)
            u=c.move(p,r,upper,feet=placer.feet,velocity=vel,accel=acc,box_mass=load,hand_forces=force,walking=True)
            if i%125==0:
                print('place',round(t,3),'settle',placer.settle_at,'release',placer.release_at,'p',s[1:4].round(3),
                      'box',s[79:82].round(4),'distance',round(error,4),'bottom',round(bottom,4),
                      'tilt',round(tilt,4),'pelvis',s[4:8].round(3),'speed',round(np.linalg.norm(box_speed),4),
                      'hand',c.d.site_xpos[2:].round(3).flatten(),file=sys.stderr,flush=True)
    else:
        u=c.move(p,r,np.r_[w,q],box_mass=ascent,hand_forces=np.array([[0,-16.,0],[0,16.,0]])*grip)
    u=blend(startup,u,(t-.19)/.32)
    if (placer is not None and placer.done) or t>=44.85 or (t>1.0 and s[3]<.29):
        print('final',round(t,3),'box',s[79:86].round(5),'base',s[1:8].round(5),
              'released',placer is not None and placer.release_at is not None,
              'verified',placer is not None and placer.succeeded,file=sys.stderr,flush=True)
        break
    send(u)
