"""Validate same-attempt report bindings to public capture receipts."""
import json
import math
from pathlib import Path

from rectify_public_capture import decode_capture


def verify_report(workspace, attempt, required):
    attempt = Path(attempt)
    result = attempt/"result.json"
    report = json.loads(result.read_text())
    if report["schema"] != "go2_suite_report_v1":
        raise ValueError("Unsupported result schema")
    observed = {}
    evidence = [str(result)]
    for receipt_path in attempt.glob("capture-*.json"):
        raw = json.loads(receipt_path.read_text())
        receipt = raw["response"]
        if not raw["success"] or not receipt.get("capture_id"):
            continue
        observed[(raw["target_id"],receipt["capture_id"])] = (receipt_path,receipt)
    done = set()
    for item in report["readings"]:
        target = item["target_id"]
        if target in done or target not in required:
            raise ValueError("Unknown or duplicate target in result")
        value = item["value"]
        if type(value) not in (float,int) or not math.isfinite(value) or not 0 <= value <= 100:
            raise ValueError("Reading is outside the public scale")
        if item["unit"] != "scale_0_100" or not item["capture_ids"]:
            raise ValueError("Reading needs its unit and real capture evidence")
        for capture_id in item["capture_ids"]:
            receipt_path, receipt = observed[(target,capture_id)]
            decoded_path = attempt/("public-"+receipt_path.name)
            decoded_path.write_text(json.dumps(receipt,sort_keys=True)+"\n")
            decode_capture(decoded_path,Path(workspace))
            evidence.append(str(receipt_path))
        done.add(target)
    return {"satisfied":done == set(required),"verified_ids":sorted(done),"evidence":evidence}
