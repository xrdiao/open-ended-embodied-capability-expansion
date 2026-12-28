"""Tidy the table and close the hinged storage box."""
from collections import Counter
from dataclasses import replace
import time

import numpy as np

from robot_control import MotionError, Robot
from vision import find_box, find_handle, find_items, jaw_angle, lid_score, vial_visible_in_box

# Placement points in the box frame, with two rows and room for the mug handle.
PLACEMENT = {
    "mug": (.000, -.023),
    "teal book": (-.094, .049),
    "red book": (.014, .049),
    "blue tin": (.085, -.044),
    "yellow carton": (.109, .046),
    "blue carton": (-.099, -.047),
    "orange vial": (-.032, .020),
}
ORDER = {name: index for index, name in enumerate(PLACEMENT)}
MAIN_VIEW = np.array([.280, -.285, .479])
OTHER_VIEW = np.array([.291, .294, .467])
CROSS_HEIGHT = .540


def point(xy, z):
    return np.r_[xy, z]


def report(*args):
    print(*args, flush=True)


class Tidy:
    def __init__(self):
        self.arm = Robot()
        self.box = None
        self.on_front = True
        self.park_yaw = 0.0
        self.attempts = Counter()
        self.delivered = set()
        self.started = time.monotonic()

    def read_scene(self):
        overhead = self.arm.picture("overhead")
        new_box = find_box(overhead)
        if new_box is not None:
            if self.box is None or np.linalg.norm(new_box.center-self.box.center)<.065:
                self.box = new_box
        if self.box is None:
            return [], None
        return find_items(overhead,self.box), lid_score(self.arm.picture("oblique"),self.box)

    def gates(self):
        return self.box.at(-.112,-.018), self.box.at(-.045,-.335)

    def cross(self, to_front, yaw=0, grip=-1, speed=.010, check_grasp=False):
        """Pass over the upright lid with a separate horizontal segment."""
        if self.on_front == to_front:
            return
        front, rear = self.gates()
        source, target = (rear, front) if to_front else (front, rear)
        self.arm.move(point(source,CROSS_HEIGHT), yaw, grip, speed)
        if check_grasp and self.arm.width < .010:
            raise MotionError("Object slipped on the approach to the box")
        self.arm.move(point(target,CROSS_HEIGHT), yaw, grip, speed)
        self.on_front = to_front
        self.arm.move(point(target,.460 if to_front else .407), yaw, grip, speed)

    def park(self, front=True, yaw=0):
        if self.box is not None:
            self.cross(front,yaw)
        pose = MAIN_VIEW if front else OTHER_VIEW
        self.arm.move(pose,yaw)
        self.park_yaw = yaw
        self.on_front = front

    def close_lid(self):
        box = self.box
        self.cross(False,0,1)
        self.arm.move(point(box.at(-.013,-.320),.411),grip=1)
        self.arm.move(point(box.at(-.013,-.035),.411),grip=1,speed=.005,strict=False)
        self.on_front = True
        self.arm.move(point(box.at(),.409),grip=1)
        self.arm.move(point(box.at(),.220),grip=1,speed=.004,strict=False)
        self.arm.hold(1,12)
        self.arm.move(point(box.at(),.470))
        self.park(True)

    def open_lid(self):
        box = self.box
        yaw = jaw_angle(np.arctan2(box.long[1],box.long[0]))
        self.cross(True,yaw)
        handle = find_handle(self.arm.picture("overhead"),box)
        # Push on the front of the raised handle, then follow the lid
        # upward and toward its hinge until it settles against the stop.
        start = handle+.086*box.front
        self.arm.move(point(start,.360),yaw,1)
        self.arm.move(point(start,.234),yaw,1,.004,strict=False)
        for offset in np.linspace(.078,-.033,14):
            self.arm.move(point(handle+offset*box.front,.235),yaw,1,.003,strict=False)
        for offset, height in (
            (-.042,.252),(-.056,.266),(-.073,.286),(-.091,.307),
            (-.114,.330),(-.143,.365),(-.170,.395),(-.194,.412),
            (-.218,.411),(-.243,.394),(-.260,.374),
        ):
            self.arm.move(point(handle+offset*box.front,height),yaw,1,.004,strict=False)
        here = self.arm.position[:2]
        self.arm.move(point(here,.535),yaw,speed=.005,strict=False)
        self.on_front = (here-box.center)@box.front>-.095
        self.park(True)
        _, score = self.read_scene()
        opened = score is not None and score > .34
        if opened:
            report("Opened the lid")
        return opened

    def try_item(self,item,trial):
        box = self.box
        arm = self.arm
        yaw = item.yaw
        h = item.grip_heights[trial % len(item.grip_heights)]
        xy = item.xy.copy()
        if item.name == "blue tin":
            xy += np.array([.0006,-.0054])
        elif item.name == "orange vial" and h>=.130:
            xy += np.array([.002,.002])
        elif item.name == "teal book":
            xy[0] += .004
        elif item.name == "yellow carton" and yaw>0:
            yaw = jaw_angle(yaw+.40)
        elif item.name == "blue carton":
            xy += np.array([.005,-.0015])
            if trial < 2:
                yaw = jaw_angle(yaw+.42)
        if item.name == "mug" and trial in (1,2):
            yaw = jaw_angle(yaw + (-1)**trial*.39)
        if trial >= 3:
            axis = np.array([np.cos(yaw), np.sin(yaw)])
            xy += ((-1)**trial)*.006*np.array([-axis[1],axis[0]])
            yaw = jaw_angle(yaw + ((-1)**trial)*.23)

        speed = .0043 if item.name in ("blue tin","blue carton","orange vial") else .008
        on_front = (xy-box.center)@box.front > -box.depth/2+.03
        self.cross(on_front,yaw)
        arm.move(point(xy,.402 if not on_front else .463),yaw)
        arm.move(point(xy,h+.049),yaw,speed=.009,strict=False)
        if not arm.move(point(xy,h),yaw,speed=.004,strict=False):
            arm.move(point(arm.position[:2],.430),yaw,strict=False)
            return False
        arm.hold(1,23)
        if arm.width < .008:
            arm.move(point(xy,.324),yaw)
            return False
        arm.move(point(xy,h+.065),yaw,1,.0035)
        if arm.width < .010:
            arm.move(point(xy,.324),yaw)
            return False
        if item.name == "blue tin" and not on_front:
            arm.move(point(xy,.260),yaw,1,.004)
            _, rear = self.gates()
            arm.move(point((xy[0],rear[1]),.328),yaw,1,speed)
        else:
            arm.move(point(xy,.365 if not on_front else .460),yaw,1,speed)
        if arm.width < .010:
            return False
        crossing_speed = .0028 if item.name == "orange vial" else speed
        self.cross(True,yaw,1,crossing_speed,check_grasp=True)
        if arm.width < .010:
            return False

        along, forward = PLACEMENT[item.name]
        drop = box.at(along,forward)
        if item.name.endswith("book") or item.name.endswith("carton"):
            target_yaw = jaw_angle(np.arctan2(box.front[1],box.front[0]))
        else:
            target_yaw = yaw
        arm.move(point(drop,.460),yaw,1,speed)
        if arm.width > .010 and abs(target_yaw-yaw) > .15:
            arm.move(point(drop,.405),target_yaw,1,.006)
        if arm.width > .010:
            arm.move(point(drop,.237),target_yaw,1,.006,strict=False)
        arm.hold(-1,19)
        arm.move(point(drop,.460),target_yaw)
        return True

    def run(self):
        self.park()
        alternate = False
        for _ in range(29):
            if time.monotonic()-self.started > 685:
                break
            items, score = self.read_scene()
            if self.box is None:
                if alternate:
                    raise MotionError("The storage box could not be located")
                self.park(False)
                alternate = True
                continue

            ready = [i for i in items if self.attempts[i.name]<7 and
                     i.name not in self.delivered and
                     (i.name != "mug" or (i.confidence>.62 and i.xy[0]>.225 and i.xy[1]>-.24))]
            if len(self.delivered)==len(PLACEMENT):
                break
            if not ready:
                if alternate:
                    break
                self.park(not self.on_front)
                alternate = True
                continue
            if score < .29 and self.on_front:
                if not self.open_lid():
                    report("Could not reopen the box")
                    break
                items, score = self.read_scene()
                continue

            def rank(item):
                return (self.attempts[item.name]//2,ORDER[item.name],-item.confidence)

            item = min(ready,key=rank)
            if item.name == "teal book" and any(i.name=="red book" for i in items):
                item = replace(item,grip_heights=(.120,.126,.135),z_top=.019)
            trial = self.attempts[item.name]
            self.attempts[item.name] += 1
            initial_view = self.arm.picture("overhead") if item.name=="orange vial" else None
            report("Picking",item.name,np.round(item.xy,3),f"attempt {trial+1}")
            try:
                success = self.try_item(item,trial)
            except MotionError as error:
                report(str(error))
                success = False
                self.arm.hold(-1,12)
                self.arm.move(point(self.arm.position[:2],.461),self.park_yaw,strict=False)

            try:
                self.park(True)
            except MotionError:
                current = self.arm.position
                target = point(current[:2],max(current[2],.536))
                self.arm.move(target,speed=.005,strict=False)
                self.on_front = (self.arm.position[:2]-self.box.center)@self.box.front>-.095
                self.park(True)
            if not success and initial_view is not None:
                overhead = self.arm.picture("overhead")
                outside = find_items(overhead,self.box)
                success = (not any(i.name=="orange vial" for i in outside) and
                           vial_visible_in_box(initial_view,overhead,self.box))
            if success:
                self.delivered.add(item.name)
                report("Placed",item.name)
            else:
                report("Retry needed for",item.name)
            alternate = False

        self.park(True)
        _, score = self.read_scene()
        if score is not None and score > .18:
            self.close_lid()
            _, score = self.read_scene()
            if score is not None and score > .18:
                self.close_lid()
                _, score = self.read_scene()
        report(f"Placed {len(self.delivered)} of {len(PLACEMENT)} tabletop items")
        report(f"Upright lid score after closing: {score}")


if __name__ == "__main__":
    Tidy().run()
