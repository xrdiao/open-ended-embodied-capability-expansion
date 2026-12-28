"""Validate exact shared L2 demo schema and trajectory alignment before handoff."""
import json
from pathlib import Path
import sys

import numpy as np


def validate(path, training):
    seed=json.loads((path/"initial.json").read_text())["row"]["seed"]
    if training:
        assert 2200<=seed<2300
    result=json.loads((path/"result.json").read_text())
    assert result["success"] is True and result["physical_delivery"] is True and result["stable_steps"]>=20
    trajectory=[json.loads(x) for x in (path/"trajectory.jsonl").read_text().splitlines()]
    controls=len(trajectory)-1
    assert result["steps"]==controls
    assert [x["step"] for x in trajectory]==list(range(controls+1))
    assert all(x["physical"] for x in trajectory[-20:])
    checks=result["last_checks"]["receipt"]
    assert all(checks[key] for key in ("inside","intact","supported","slow")) and not checks["robot_contact"]
    with np.load(path/"demo.npz",allow_pickle=False) as demo:
        assert set(demo.files)=={"action","state","frame_ticks","image"}
        ticks=demo["frame_ticks"]
        assert np.array_equal(ticks,np.arange(0,controls,8))
        assert demo["image"].dtype==np.uint8 and demo["image"].shape==(len(ticks),96,96,3)
        assert demo["state"].dtype==demo["action"].dtype==np.float32
        assert np.array_equal(demo["state"],np.array([s["qpos"][:8] for s in trajectory[:-1]],np.float32))
        assert np.array_equal(demo["action"],np.array([s["ctrl"] for s in trajectory[1:]],np.float32))
    return dict(path=str(path),seed=seed,controls=controls,frames=len(ticks),
                first_stable=next(x["step"] for x in trajectory if x["stable_steps"]==20),
                stable_steps=result["stable_steps"])


if __name__=="__main__":
    train=sys.argv[1]=="l2"
    print(json.dumps([validate(Path(p),train) for p in sys.argv[2:]],indent=2,ensure_ascii=False))
