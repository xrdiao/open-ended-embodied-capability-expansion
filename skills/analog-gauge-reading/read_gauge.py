"""Read an analog pointer from a visible pivot, tip and two calibrated tick rays."""

import argparse
import json
import math
from pathlib import Path


def _direction(pivot, point):
    x, y = point
    px, py = pivot
    dx, dy = x - px, y - py
    if not (math.isfinite(dx) and math.isfinite(dy)) or (dx == 0 and dy == 0):
        raise ValueError("Each ray requires a finite point distinct from the pivot")
    return math.atan2(dy, dx)


def read_between_ticks(*, pivot, tip, tick_a, tick_b, value_a, value_b, clockwise):
    """Interpolate the adjacent tick sector in image pixel coordinates (y down)."""
    if not isinstance(clockwise, bool):
        raise ValueError("clockwise must explicitly specify the tick direction")
    if not all(math.isfinite(v) for v in (value_a, value_b)) or value_a == value_b:
        raise ValueError("Tick values must be finite and distinct")
    start = _direction(pivot, tick_a)
    end = _direction(pivot, tick_b)
    pointer = _direction(pivot, tip)
    sense = 1 if clockwise else -1
    sweep = (sense * (end - start)) % math.tau
    if not 1e-6 < sweep < math.pi:
        raise ValueError("Supply adjacent ticks with their correct image direction")
    travel = (sense * (pointer - start)) % math.tau
    if travel > sweep + 1e-9:
        raise ValueError("Pointer is outside the calibrated tick sector")

    fraction = min(travel / sweep, 1.)
    return {
        "value": value_a + fraction * (value_b - value_a),
        "fraction": fraction,
        "sector_deg": math.degrees(sweep),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path, help="JSON with visible ray points and tick values")
    args = parser.parse_args()
    try:
        calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
        result = read_between_ticks(**calibration)
    except (OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
