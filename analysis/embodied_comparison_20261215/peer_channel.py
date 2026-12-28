"""Filesystem transport for a scoped independent solver."""
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image

MAX_BATCH = 20
GUIDE = """# Franka Emika Panda simulator control

Read observation.json and the two PNG files it names. Only the current pair of
images is needed. The eight state values are world-frame end-effector XYZ in
metres, world-frame axis-angle in radians, and the two finger positions in
metres. Both pictures use the standard LIBERO 180-degree orientation.

Write action.json as a single complete JSON object:
{"turn": 0, "actions": [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]]}
Copy the current observation turn into the request. Submit 1 to 20 vectors.
Each vector is [dx,dy,dz,drot_x,drot_y,drot_z,gripper] with each component in
[-1,1]. These are normalized OSC_POSE pose deltas in the simulator world frame.
Unit translation is 0.05 metres and unit rotation is 0.5 radians at the target.
Use gripper -1 for open and +1 for close. The simulator runs 20 control Hz.
Positive axes follow the simulator world frame. State updates show motion
actually achieved. A zero pose delta keeps the current target pose.

After writing, wait for a new turn before issuing another action. A malformed
request receives an observation with its error and the next turn. A trial has a
limited number of physical steps. You may close your work using
{"turn": 0, "done": true} with the current turn. The evaluator closes the
control channel when the trial ends. Do not modify observation files.
"""


def atomic_json(path, value):
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False) + "\n")
    temporary.replace(path)


class PeerChannel:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.action_file = self.directory / "action.json"
        self.observation_file = self.directory / "observation.json"
        if self.observation_file.exists() or self.action_file.exists():
            raise FileExistsError("Choose a fresh exchange directory for a new trial.")
        self.action_file.write_text("{}\n")
        (self.directory / "CONTROL.md").write_text(GUIDE)
        self.error = None

    def take(self, scene, turn, deadline):
        views = {}
        for name, image in scene.images().items():
            image_path = self.directory / f"{name}-{turn:03d}.png"
            Image.fromarray(image).save(image_path)
            views[name] = image_path.name
        atomic_json(self.observation_file, {
            "turn": turn,
            "status": "ready",
            "robot": "Franka Emika Panda",
            "task": scene.language,
            "state": scene.state().tolist(),
            "images": views,
            "remaining_control_steps": scene.budget - scene.steps,
            "previous_request_error": self.error,
        })
        self.error = None
        while time.monotonic() < deadline:
            try:
                request = json.loads(self.action_file.read_text())
            except (OSError, ValueError):
                time.sleep(0.5)
                continue
            if not isinstance(request, dict) or request.get("turn") != turn:
                time.sleep(0.5)
                continue
            if request.get("done") is True:
                return "solver_done", [], request
            try:
                actions = np.asarray(request["actions"], dtype=float)
                if (actions.ndim != 2 or actions.shape[1] != 7
                        or not 1 <= actions.shape[0] <= MAX_BATCH
                        or not np.isfinite(actions).all() or np.max(np.abs(actions)) > 1):
                    raise ValueError
            except (TypeError, KeyError, ValueError, OverflowError):
                self.error = "Expected 1 to 20 normalized seven-number vectors."
                return None, [], {"invalid": True}
            return None, actions.tolist(), request
        return "wall_budget", [], {"reason": "channel_wait_timeout"}

    def close(self):
        atomic_json(self.observation_file, {"status": "closed"})
