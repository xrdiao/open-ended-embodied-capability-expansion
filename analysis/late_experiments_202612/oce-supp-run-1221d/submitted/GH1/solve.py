"""Run the G1 stair controller over the simulator's JSON-lines interface."""

import json
import os
from pathlib import Path
import sys

# The small whole-body systems are faster with one BLAS thread.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
sys.dont_write_bytecode = True

workspace_extra = Path(__file__).resolve().parent / "extra"
if workspace_extra.is_dir():
    sys.path.insert(0, str(workspace_extra))

from stair_gait import StairGait


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        if controller is None:
            controller = StairGait(state)
        command = controller.step(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
