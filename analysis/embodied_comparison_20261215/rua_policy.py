"""Open-weight RUA variant with a local VLM and bounded Cartesian execution."""
import base64
from io import BytesIO
import json
import math
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, Request, build_opener

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

MODEL = "Qwen3VL-4B-Instruct-Q4_K_M"
CONTROL_CAP = 20
SYSTEM = """You control a simulated Franka Emika Panda. Solve the user task using the
live 256x256 external and wrist RGB images and measured state. State is world-frame
XYZ in metres, rotation vector in radians, and two measured finger positions in metres.
Each decision sets one absolute end-effector target, executed for at most 20 controls.
Then you see two new images, measured motion, and the prior target error. Describe your
immediate intention briefly and issue one action. Gripper is -1 open or +1 close.
Choose xyz in metres, interpreted as world-frame position. Leave rotation at the
measured orientation by copying its values unless you need to turn. Set done once you
judge the task completed or you cannot proceed. Use no assumption of hidden object
locations. The order of images is external camera then wrist camera."""

SCHEMA = {
    "type": "object",
    "properties": {
        "intent": {"type": "string"},
        "done": {"type": "boolean"},
        "xyz": {"type": "array", "minItems": 3, "maxItems": 3, "items": {"type": "number"}},
        "rotation": {"type": "array", "minItems": 3, "maxItems": 3, "items": {"type": "number"}},
        "gripper": {"type": "integer", "enum": [-1, 1]},
    },
    "required": ["intent", "done", "xyz", "rotation", "gripper"],
    "additionalProperties": False,
}


def image_part(image):
    buffer = BytesIO()
    Image.fromarray(image).save(buffer, format="PNG")
    body = base64.b64encode(buffer.getvalue()).decode("ascii")
    return {"type": "image_url", "image_url": {"url": "data:image/png;base64," + body}}


class LocalRUA:
    def __init__(self, url):
        endpoint = urlsplit(url)
        if endpoint.scheme != "http" or endpoint.hostname != "127.0.0.1":
            raise ValueError("The open-weight inference server must be on local loopback.")
        self.url = url.rstrip("/")
        self.session = build_opener(ProxyHandler({}))
        with self.session.open(self.url + "/health", timeout=10) as response:
            assert json.load(response)["status"] == "ok"
        self.reset()

    def reset(self):
        self.history = []
        self.target = None

    def take(self, scene, turn, deadline):
        measured = scene.state()
        if self.history and self.target is not None:
            self.history[-1]["measured_after"] = measured.round(5).tolist()
            self.history[-1]["executed_controls"] = scene.steps - self.history[-1]["steps_at_request"]
            self.history[-1]["position_error_m"] = float(np.linalg.norm(self.target[:3] - measured[:3]))
        context = {
            "task": scene.language,
            "state": measured.round(5).tolist(),
            "remaining_physical_steps": scene.budget - scene.steps,
            "motion_history": self.history,
        }
        messages = [
            {"role": "system", "content": SYSTEM},
            {"role": "user", "content": [
                {"type": "text", "text": json.dumps(context)},
                *[image_part(image) for image in scene.images().values()],
            ]},
        ]
        payload = json.dumps({
            "model": MODEL, "messages": messages, "temperature": 0,
            "seed": 20261215 + turn, "max_tokens": 256,
            "response_format": {"type": "json_schema", "json_schema": {"name": "motion", "schema": SCHEMA}},
        }).encode()
        request = Request(self.url + "/v1/chat/completions", data=payload,
                          headers={"Content-Type": "application/json"})
        try:
            with self.session.open(request, timeout=max(0.1, deadline - time.monotonic())) as response:
                packet = json.load(response)
        except TimeoutError:
            return "wall_budget", [], {"reason": "model_wait_timeout"}
        message = packet["choices"][0]["message"]["content"]
        trace = {"response": message, "tokens": packet.get("usage"), "timings": packet.get("timings"),
                 "position_before": measured.tolist(), "model": MODEL}
        try:
            command = json.loads(message)
            target = np.asarray(command["xyz"] + command["rotation"] + [command["gripper"]], dtype=float)
            if (target.shape != (7,) or not np.isfinite(target).all() or np.max(np.abs(target[:6])) > 20
                    or target[6] not in (-1, 1) or not isinstance(command["done"], bool)):
                raise ValueError("Invalid action")
        except (ValueError, KeyError, TypeError):
            self.target = None
            self.history.append({"invalid_output": str(message)[:250]})
            return None, [], trace | {"invalid_output": True}
        if command["done"]:
            return "solver_done", [], trace
        self.target = target
        distance = np.linalg.norm(target[:3] - measured[:3])
        planned = max(12, math.ceil(distance / 0.012) + 5)
        count = min(CONTROL_CAP, planned)
        self.history.append({"intention": command["intent"], "target": target.tolist(),
                             "planned_controls": planned, "prefix_limit": count, "steps_at_request": scene.steps})
        return None, [target.tolist()] * count, trace | {"planned_controls": planned, "prefix_limit": count}

    def control(self, scene, target):
        """Track one absolute waypoint with stock LIBERO normalized pose control."""
        position = scene.state()
        target = np.asarray(target)
        delta = target[:3] - position[:3]
        current_rotation = Rotation.from_rotvec(position[3:6])
        goal_rotation = Rotation.from_rotvec(target[3:6])
        relative_rotation = (goal_rotation * current_rotation.inv()).as_rotvec()
        return np.concatenate([np.clip(delta / .05, -.7, .7),
                               np.clip(relative_rotation / .5, -.5, .5), target[6:]])
