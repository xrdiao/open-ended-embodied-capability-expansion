"""Frozen Code-as-Policies adaptation. All observations come from the public robot socket."""
from __future__ import annotations

import base64

from control import Robot

robot = Robot()


def describe():
    return robot.call("describe")


def practice_reset():
    return robot.call("practice_reset")


def start():
    return robot.call("start")


def state():
    return robot.call("state")


def frame(camera, depth=False):
    result = robot.call("frame",camera=camera,depth=depth)
    return base64.b64decode(result.pop("data")), result


def document():
    return robot.call("document")


def step(control):
    return robot.call("step",control=list(control))


def steps(controls):
    return robot.call("step",controls=[list(control) for control in controls])


def finish(missing=None):
    return robot.call("finish",**({"missing":list(missing)} if missing is not None else {}))
