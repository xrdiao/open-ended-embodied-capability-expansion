"""Private environment evolution and independent evaluation for G1 follow."""

from collections import Counter, deque
import importlib.util
import json
from pathlib import Path

import mujoco as mj
import numpy as np



class ReferenceBodies:
    """Adapt the reference motion helper's base lookup without renaming DDS/ROS links."""

    def __init__(self, model):
        self.model = model
        self.body_mocapid = model.body_mocapid

    def body(self, name):
        return self.model.body("pelvis" if name == "base" else name)


def reference_motion(path):
    spec = importlib.util.spec_from_file_location("reference_follow_motion", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FootSafety:
    def __init__(self, model, settings):
        self.model = model
        self.pelvis = model.body("pelvis").id
        self.robot = {self.pelvis}
        for body in range(self.pelvis + 1, model.nbody):
            if int(model.body_parentid[body]) in self.robot:
                self.robot.add(body)
        foot_bodies = {model.body(f"{side}_ankle_roll_link").id for side in ("left", "right")}
        self.feet = {i for i in range(model.ngeom) if model.geom_bodyid[i] in foot_bodies
                     and (model.geom_contype[i] or model.geom_conaffinity[i])}
        if not self.feet:
            raise ValueError("No G1 foot collision geometry found")
        self.forbidden = {model.geom(name).id: name for name in settings["forbidden_collision_geoms"]}
        self.rules = settings["rules"]
        self.tail = deque(maxlen=max(1, round(self.rules.get("stable_seconds", 1.) / model.opt.timestep)))
        self.collisions = Counter()
        self.collision_samples = self.nonfoot = self.excessive_tilt = self.samples = 0
        self.force, self.velocity = np.zeros(6), np.zeros(6)

    def sample(self, data):
        model = self.model
        hit, nonfoot = set(), False
        for i in range(data.ncon):
            contact = data.contact[i]
            mj.mj_contactForce(model, data, i, self.force)
            if contact.dist > 0 and self.force[0] <= 1:
                continue
            a, b = map(int, contact.geom)
            for r, other in ((a, b), (b, a)):
                if model.geom_bodyid[r] not in self.robot:
                    continue
                if other in self.forbidden:
                    hit.add(self.forbidden[other])
                nonfoot |= r not in self.feet and model.geom_bodyid[other] not in self.robot
        tilt = float(np.rad2deg(np.arccos(np.clip(data.xmat[self.pelvis, 8], -1, 1))))
        mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_XBODY, self.pelvis, self.velocity, 0)
        self.tail.append((np.linalg.norm(self.velocity[3:]), np.linalg.norm(self.velocity[:3]), tilt))
        self.collisions.update(hit)
        self.collision_samples += bool(hit)
        self.nonfoot += bool(nonfoot)
        self.excessive_tilt += tilt > 45
        self.samples += 1

    def result(self):
        allowed = [self.rules.get("max_linear_speed", .08), self.rules.get("max_angular_speed", .15),
                   self.rules.get("max_tilt_deg", 15)]
        stable = len(self.tail) == self.tail.maxlen and np.all(np.array(self.tail) <= allowed)
        return dict(samples=self.samples, foot_collision_geom_count=len(self.feet),
                    collision_samples=self.collision_samples, collision_geoms=dict(self.collisions),
                    nonfoot_contact_samples=self.nonfoot, tilt_over_45_samples=self.excessive_tilt,
                    terminal_window_stable=bool(stable))


