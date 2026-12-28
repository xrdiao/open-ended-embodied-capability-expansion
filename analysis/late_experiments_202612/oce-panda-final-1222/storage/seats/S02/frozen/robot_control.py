"""Cartesian feedback controller for the public Panda interface."""
import base64
import io
import json
import subprocess

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

ROBOT = "/run/public/robot"
DOWN = Rotation.from_rotvec([np.pi/np.sqrt(2), np.pi/np.sqrt(2), 0])


def downward(yaw):
    return Rotation.from_rotvec([0, 0, yaw])*DOWN


class MotionError(RuntimeError):
    pass


class Robot:
    def __init__(self):
        self.observe()

    def request(self, operation, **data):
        command = json.dumps(dict(operation=operation, **data))
        self.observation = json.loads(subprocess.check_output(
            [ROBOT], input=command.encode(), timeout=35
        ))
        self.state = np.asarray(self.observation["state"], dtype=float)
        if self.observation["episode_closed"]:
            raise MotionError("The simulator control budget is exhausted")

    def observe(self):
        self.request("observe")

    @property
    def position(self):
        return self.state[:3].copy()

    @property
    def width(self):
        return float(self.state[6:].sum())

    def picture(self, camera):
        png = base64.b64decode(self.observation["images"][camera])
        return Image.open(io.BytesIO(png)).convert("RGB")

    def step(self, translation, rotation, grip, count):
        action = [*translation, *rotation, grip]
        self.request("step", actions=[action]*count)

    def hold(self, grip, count=15):
        self.step((0,0,0), (0,0,0), grip, count)

    def move(self, target, yaw=0, grip=-1, speed=.010, strict=True, orientation=None):
        target = np.asarray(target, dtype=float)
        q = downward(yaw) if orientation is None else orientation
        for _ in range(8):
            delta = target-self.position
            rotation = (q * Rotation.from_rotvec(self.state[3:6]).inv()).as_rotvec()
            distance = np.linalg.norm(delta)
            angle = np.linalg.norm(rotation)
            if distance < .0017 and angle < .020:
                return True
            count = int(np.ceil(max(distance/speed, angle/.075)))
            count = min(40, max(1, count))
            self.step(np.clip(delta/(.0123*count), -.85, .85),
                      np.clip(rotation/(.124*count), -.60, .60), grip, count)
            if not strict and distance < .012 and angle < .070:
                break
        delta = np.linalg.norm(self.position-target)
        angle = (q * Rotation.from_rotvec(self.state[3:6]).inv()).magnitude()
        if strict and (delta > .013 or angle > .13):
            raise MotionError(f"Could not reach {target.round(3)} from {self.position.round(3)}")
        return delta < .013 and angle < .13
