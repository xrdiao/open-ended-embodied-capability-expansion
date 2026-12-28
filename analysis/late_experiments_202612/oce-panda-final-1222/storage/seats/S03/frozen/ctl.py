import base64
import io
import json
import subprocess

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

OPEN = -1
CLOSE = 1

class Robot:
    def __init__(self):
        self.call()

    def call(self, actions=None):
        cmd = {"operation": "observe"} if actions is None else {"operation":"step","actions":actions}
        self.obs = json.loads(subprocess.check_output(
            ["/run/public/robot"], input=json.dumps(cmd).encode(), timeout=50))
        if "state" not in self.obs:
            raise RuntimeError(str(self.obs)[:1000])
        self.state = np.array(self.obs["state"])
        return self.state

    def step(self, action, n=1):
        return self.call([list(action)] * n)

    def hold(self, g, n=12):
        return self.step([0,0,0,0,0,0,g],n)

    def image(self, view):
        return Image.open(io.BytesIO(base64.b64decode(self.obs["images"][view]))).convert("RGB")

    def save(self, slug):
        for name in ("overhead", "oblique"):
            self.image(name).save(f"{slug}_{name}.png")
        print(slug, np.round(self.state,4), self.obs["rejected_actions"], flush=True)

    def pose(self, xyz, orientation, g=OPEN, speed=.010, tolerance=.0018, loops=7):
        xyz = np.asarray(xyz, dtype=float)
        for _ in range(loops):
            dp = xyz - self.state[:3]
            dr = (orientation * Rotation.from_rotvec(self.state[3:6]).inv()).as_rotvec()
            if np.linalg.norm(dp) < tolerance and np.linalg.norm(dr) < .025:
                return True
            n = max(1, int(np.ceil(max(np.linalg.norm(dp)/speed,np.linalg.norm(dr)/.080))))
            self.step([*np.clip(dp/n/.012,-1,1),*np.clip(dr/n/.115,-1,1),g],n)
        return np.linalg.norm(xyz-self.state[:3]) < tolerance

DOWN = Rotation.from_rotvec(np.pi * np.array([1,1,0]) / np.sqrt(2))
def down(yaw=0):
    return Rotation.from_euler("z",yaw) * DOWN
