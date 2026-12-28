"""Tidy the storage scene using the public cameras and Cartesian controller."""
import math
import os

import numpy as np
from ctl import CLOSE, DOWN, OPEN, Robot, Rotation, down
from vision import find_box, find_items, locate_handle


PARK = (.255,.328,.54)
HIGH = .56

# The offsets place the larger flat packages in the front row.
SLOTS = {
    "green": (-.087,-.045),
    "brown": (.007,-.043),
    "blue": (.101,-.054),
    "yellow": (-.095,.040),
    "mug": (.021,.037),
    "tube": (.057,.005),
    "jar": (.099,.040),
}
HEIGHTS = {
    "green": (.120,.139,.129,.147,.124),
    "brown": (.117,.115,.117,.120,.115,.123,.116,.129),
    "blue": (.124,.119,.134),
    "yellow": (.127,.121,.136,.132),
    "mug": (.145,.146,.143,.156,.142,.149,.162,.153),
    "jar": (.122,.121,.122,.118,.126,.125,.117,.128),
    "tube": (.139,.146,.129,.151),
}
ORDER = ("mug","jar","green","brown","tube","blue","yellow")
MUG_YAWS = (-1.38,-1.38,-1.55,.62,-1.28,1.46,.20,-1.40)
MUG_OFFSETS = ((0,-.006),(-.004,-.004),(.004,-.007),(-.008,.008),
               (0,-.009),(-.005,.002),(-.003,0),(0,.002))
MUG_TILTS = (.25,.32,.23,0.,.18,-.24,0.,.24)
RECORD = os.getenv("TIDY_RECORD")


def report(*args):
    print(*args,flush=True)


def frame(robot, name):
    if RECORD:
        robot.save(f"{RECORD}_{name}")


def grip(robot):
    return .0035 < robot.state[6:8].mean() < .039


def lift(robot, height, rotation, gripper, speed=.009):
    return robot.pose([*robot.state[:2],height],rotation,gripper,speed=speed,loops=5)


def park(robot, alternate=False):
    if robot.state[2]<.49:
        present=Rotation.from_rotvec(robot.state[3:6])
        lift(robot,.40,present,OPEN)
        lift(robot,HIGH,DOWN,OPEN)
    position=(.281,.344,.575) if alternate else PARK
    robot.pose(position,DOWN,OPEN,speed=.010,loops=6)
    robot.hold(OPEN,4)
    image=robot.image("overhead")
    return image,find_box(image)


def close_gripper_at(robot,target,orientation):
    """Keep the wrist centered while the fingertips seat on a round object."""
    for index in range(5):
        position_error = target-robot.state[:3]
        rotation_error = (orientation*Rotation.from_rotvec(robot.state[3:6]).inv()).as_rotvec()
        robot.step([
            *np.clip(position_error/.05,-.15,.15),
            *np.clip(rotation_error/.5,-.15,.15),
            .5 if index<2 else CLOSE,
        ],4)


def grasp_pose(item,attempt):
    height=HEIGHTS[item.name][min(attempt,len(HEIGHTS[item.name])-1)]
    xy=item.xy.copy()
    yaw=item.yaw
    tilt=0.
    axis=item.axis*np.array([1,-1])
    if item.name=="tube":
        yaw=(0,.55,-.42)[attempt%3]
    elif item.name=="jar":
        correction=((-0.0015,.003),(0.,0.),(.004,.004),(0.,.005),
                    (-.005,0.),(.003,-.003),(.002,-.004),(0.,-.006))[attempt%8]
        xy+=correction
        yaw=(.70,.4,.65,.82,0.,-.4,1.20,.15)[attempt%8]
    elif item.name=="brown":
        tilt=(.22,.27,.20,.25,-.22,.32,0,.24)[attempt%8]
        along,across=((0,0),(.004,-.006),(-.006,.004),(.009,.006),
                      (0,-.006),(-.010,-.004),(.005,.004),(.011,-.003))[attempt%8]
        xy+=along*axis+across*axis[::-1]*[-1,1]
        if item.width and item.width<10.5:
            height=(.149,.162,.135)[attempt%3]
            tilt=.10*(-1 if attempt%2 else 1)
    elif item.name=="mug":
        yaw=MUG_YAWS[attempt%len(MUG_YAWS)]
        xy+=MUG_OFFSETS[attempt%len(MUG_OFFSETS)]
        tilt=MUG_TILTS[attempt%len(MUG_TILTS)]
        axis=np.array([math.cos(yaw+math.pi/2),math.sin(yaw+math.pi/2)])
    elif attempt>=2:
        yaw+=.12 if attempt%2 else -.12
        xy+=(.004 if attempt%2 else -.004)*np.array([math.cos(yaw),math.sin(yaw)])
    rotation=Rotation.from_rotvec(np.r_[axis,0]*tilt)*down(yaw)
    return xy,height,rotation


def collect(robot,item,box,attempt):
    xy,grasp_z,rotation=grasp_pose(item,attempt)
    report("pick",item.name,np.round(xy,3),round(grasp_z,3),attempt+1)
    regular = item.name in ("green","blue","yellow","tube")
    mug = item.name=="mug"
    jar = item.name=="jar"
    hover=.30 if regular else (.27 if jar else .28)
    robot.pose([*xy,hover],rotation,OPEN,speed=.011 if mug else .010,
               loops=4 if mug else 6)
    if np.linalg.norm(robot.state[:2]-xy)>.017 or robot.state[2]<.24:
        return False
    if not mug:
        robot.pose([*xy,grasp_z+(.035 if regular else .024)],rotation,OPEN,
                   speed=.010 if regular else .006,loops=5)
    target=np.array([*xy,grasp_z])
    speed=.005 if regular or mug else (.0035 if jar else .004)
    robot.pose(target,rotation,OPEN,speed=speed,loops=5)
    if np.linalg.norm(robot.state[:2]-xy)>.020 or robot.state[2]>grasp_z+.021:
        return False
    if jar or mug:
        close_gripper_at(robot,target,rotation)
    else:
        robot.hold(CLOSE,22 if regular else 20)
    frame(robot,item.name+"_grip")

    if regular:
        robot.pose([*xy,grasp_z+.043],rotation,CLOSE,speed=.004,loops=5)
    elif jar:
        for dz in (.009,.020,.045,.100,.20):
            lift(robot,grasp_z+dz,rotation,CLOSE,speed=.0027 if dz<=.045 else .007)
            if dz>=.02 and not grip(robot):
                break
    else:
        lift(robot,grasp_z+.017,rotation,CLOSE,speed=.003)
        lift(robot,grasp_z+.067,rotation,CLOSE,speed=.005 if mug else .004)
    if not grip(robot):
        return False
    lift(robot,HIGH,rotation,CLOSE,speed=.006 if mug else .007)
    if robot.state[2]<.515 or not grip(robot):
        return False
    carrying=rotation if mug or item.name=="brown" else DOWN
    if not mug and item.name!="brown":
        robot.pose([*robot.state[:2],HIGH],carrying,CLOSE,speed=.006,loops=6)
        if not grip(robot):
            return False

    along,rear=SLOTS[item.name]
    target=box.point(along*box.length/.316,rear*box.depth/.217)
    robot.pose([*target,HIGH],carrying,CLOSE,speed=.006 if mug or item.name=="brown" else .007,loops=7)
    if np.linalg.norm(robot.state[:2]-target)>.025 or robot.state[2]<.513:
        midway=box.point(along*.60,-.018)
        robot.pose([*midway,HIGH],carrying,CLOSE,speed=.007,loops=6)
        if np.linalg.norm(robot.state[:2]-midway)>.021 or robot.state[2]<.505:
            return False
        target=midway
    if item.name=="brown" and not grip(robot):
        return False
    frame(robot,item.name+"_above")
    release_z=.255 if mug else (.225 if item.name=="tube" else .252)
    robot.pose([*target,release_z],carrying,CLOSE,speed=.007 if mug else .008,loops=6)
    robot.hold(OPEN,19)
    frame(robot,item.name+"_release")
    lift(robot,HIGH,carrying,OPEN)
    return True


def close_box(robot,box):
    yaw=math.atan2(box.axis[1],box.axis[0])
    rotation=down(yaw)
    for pass_index,z in enumerate((.405,.355,.310)):
        start=box.point(0,box.depth/2+.142)
        end=box.point(0,-.036)
        robot.pose([*start,HIGH],rotation,CLOSE,loops=6)
        robot.pose([*start,z],rotation,CLOSE,speed=.009,loops=5)
        robot.pose([*end,z],rotation,CLOSE,speed=.006,loops=6)
        frame(robot,f"lid_push_{pass_index}")
        lift(robot,HIGH,rotation,CLOSE)
        _, observed=park(robot)
        if observed is not None and not observed.is_open:
            break
    reference_length=box.length
    for offset in (0,-.056,.056):
        press=box.point(offset,-.069)
        robot.pose([*press,HIGH],rotation,CLOSE,loops=6)
        robot.pose([*press,.213],rotation,CLOSE,speed=.006,loops=5)
        robot.hold(CLOSE,14)
        lift(robot,HIGH,rotation,OPEN)
        _, observed=park(robot)
        if (observed is not None and not observed.is_open
                and observed.length <= reference_length+.012):
            frame(robot,"final")
            return True
    frame(robot,"final")
    return False


def open_box(robot,box):
    """Lift the handle along the arc of the hinge."""
    image=robot.image("overhead")
    handle=locate_handle(image,box)
    if handle is None:
        handle=box.point(0,-box.depth*.38)
    yaw=math.atan2(box.back[1],box.back[0])
    yaw=(yaw+math.pi/2)%math.pi-math.pi/2
    grasp_orientation=down(yaw)
    hinge_xy=box.point(0,box.depth/2-.002)
    hinge=np.array([*hinge_xy,.212])
    axis=np.array([*box.axis,0])
    for height in (.232,.222,.242):
        initial=np.array([*handle,height])
        robot.pose([*handle,HIGH],grasp_orientation,OPEN,loops=6)
        robot.pose([*handle,.29],grasp_orientation,OPEN,speed=.008,loops=5)
        robot.pose(initial,grasp_orientation,OPEN,speed=.004,loops=5)
        robot.hold(CLOSE,18)
        frame(robot,"handle_grasp")
        if not grip(robot):
            lift(robot,.36,grasp_orientation,OPEN)
            continue
        for angle in np.deg2rad([10,22,34,47,61,76,90,102,110]):
            swing=Rotation.from_rotvec(-axis*angle)
            point=hinge+swing.apply(initial-hinge)
            if not robot.pose(point,swing*grasp_orientation,CLOSE,
                              speed=.007,tolerance=.005,loops=5):
                if np.linalg.norm(robot.state[:3]-point)>.028:
                    break
            if not grip(robot):
                break
        frame(robot,"handle_raised")
        robot.hold(OPEN,16)
        present=Rotation.from_rotvec(robot.state[3:6])
        lift(robot,HIGH,present,OPEN,speed=.006)
        image,visible=park(robot)
        if visible is not None and visible.is_open:
            return image,visible
    return image,None


def tidy(robot):
    image,box=park(robot)
    if box is None:
        image,box=park(robot,alternate=True)
    if box is None:
        report("Storage box was not found.")
        return False
    report("box",box)
    frame(robot,"initial")
    if not box.is_open:
        if not find_items(image,box):
            return True
        image,box=open_box(robot,box)
        if box is None:
            report("Could not lift the lid by its handle.")
            return False
    packed=set()
    initial_items=find_items(image,box)
    order=ORDER
    tube=initial_items.get("tube")
    if tube is not None and any(
        item.name!="tube" and np.linalg.norm(item.xy-tube.xy)<.096
        for item in initial_items.values()
    ):
        order=("mug","jar","tube","green","brown","blue","yellow")
    attempts=dict.fromkeys(order,0)
    exhausted_views=0
    for _ in range(30):
        items=find_items(image,box)
        report("visible",[(n,np.round(i.pixel,1).tolist()) for n,i in items.items()])
        pending=[name for name in order if name in items and name not in packed and attempts[name]<len(HEIGHTS[name])]
        if not pending:
            if len(packed)==len(ORDER) or exhausted_views>=1:
                break
            exhausted_views+=1
            image,observed=park(robot,alternate=True)
            if observed is not None and observed.is_open:
                box=observed
            continue
        if "mug" in packed and "jar" in pending and attempts["jar"]<2:
            name="jar"
        else:
            name=min(pending,key=attempts.get)
        item=items[name]
        success=collect(robot,item,box,attempts[name])
        attempts[name]+=1
        image,observed=park(robot)
        if observed is not None and observed.is_open:
            box=observed
        if success:
            still_visible=find_items(image,box).get(name)
            success=(still_visible is None or (
                name!="brown" and np.linalg.norm(still_visible.pixel-item.pixel)>19))
        if success:
            packed.add(name)
            report("packed",name)
        else:
            report("retry",name)
        frame(robot,name+"_after")
    report("placed",sorted(packed))
    closed=close_box(robot,box)
    report("lid closed:",closed)
    return closed


if __name__=="__main__":
    raise SystemExit(0 if tidy(Robot()) else 1)
