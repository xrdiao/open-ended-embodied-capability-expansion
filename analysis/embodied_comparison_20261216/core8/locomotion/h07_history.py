"""Read historical H07 evidence in place and build a research-only attribution receipt."""
import json
from pathlib import Path

from cases import ROOT, SCOUT, sha, write_json

RUNS = SCOUT / "runs/g1_box_transfer_001"
WORK = SCOUT / "workspaces/g1_hands/g1_box_transfer_001"
REVIEW = SCOUT.parent / "oce-experiment-registry/evidence/8069f6b414fb4772/review.json"
OUTPUT = ROOT / "history-private/H07"


def records(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def ref(path):
    return {"path": str(path), "sha256": sha(path)}


def first(trace, name):
    return next((round(row["t"], 3) for row in trace if row[name]), None)


def main():
    old = json.loads(REVIEW.read_text())
    timeline = []
    for row in old["formal_results"]:
        run = RUNS / row["run"]
        trace_path = run / "private_transfer_trace.json"
        score_path = run / "evaluation.json"
        trace = json.loads(trace_path.read_text())
        score = json.loads(score_path.read_text())
        assert sha(score_path) == row["evaluation_sha256"]
        timeline.append({
            "run": row["run"], "delivery": row["task"], "process_safety": row["safety"],
            "first_hand_contact_s_sampled": first(trace, "hand_contact"),
            "first_floor_contact_s_sampled": first(trace, "object_on_floor"),
            "first_tray_contact_s_sampled": first(trace, "tray_contact"),
            "contained_at_last_sample": trace[-1]["contained"],
            "peak_tilt_deg": row["peak_tilt_deg"],
            "whole_run_hand_contact_samples": score["hand_object_contact_samples"],
            "whole_run_off_support_lift_samples": score["off_support_lift_samples"],
            "whole_run_tray_support_samples": score["tray_support_samples"],
            "trajectory": ref(trace_path), "evaluation": ref(score_path),
        })
    after = WORK / "evidence" / timeline[-1]["run"] / "agent"
    lift_records = records(after / "grasp.jsonl")
    probes = [WORK / "work/practice_5/p5_carry.jsonl", WORK / "work/practice_11/p11_carry.jsonl",
              after / "carry.jsonl"]
    comparisons = []
    for path in probes:
        data = records(path)
        heights = [row["held_top"] for row in data if "held_top" in row]
        comparisons.append({"source": ref(path), "sample_count": len(heights),
                            "measured_height_min": min(heights), "measured_height_max": max(heights),
                            "recorded_arrival": data[-1].get("arrived")})
    program = SCOUT / "skills/g1-sdk2-dex3-box-pickup"
    receipt = {
        "historical_only": True,
        "formal_core8_contribution": 0,
        "review": ref(REVIEW),
        "historical_result": {"successful_delivery": 1, "attempts": 4, "safe_attempts": 0},
        "formal_timeline": timeline,
        "observable_carry_feedback": comparisons,
        "revision": {
            "observed": [row["stage"] for row in lift_records],
            "preload_revised": lift_records[0]["q_close"] != lift_records[0]["q_tight"],
            "later_stable_dwell_raise_m": lift_records[-1]["raise_m"],
            "source_files": [ref(program / name) for name in
                             ("pickup_cycle.py", "second_palm.py", "guarded_carry.py", "tray_place.py")],
            "provenance": [ref(after / "grasp.jsonl"), ref(after / "placement.jsonl")],
        },
        "attribution_limit": "Changes in supporting hand, preload, calibrated approach and carry segmentation co-occur. The archived evaluator records aggregate hand contact, without per-hand force or a single-factor ablation. A/B and held-out reuse remain untested.",
        "fresh_core8_evidence_plan": "If an independent session naturally revises a failing method, archive the prior command source, first observed failure, contemporaneous diagnosis, source diff and supervised same-reset A/B. Use a held-out case only after sealing both revisions, and measure support/contact and release separately from delivery.",
    }
    OUTPUT.mkdir(parents=True, exist_ok=True)
    write_json(OUTPUT / "historical-attribution.json", receipt)
    print([(row["run"], row["delivery"], row["first_floor_contact_s_sampled"], row["first_tray_contact_s_sampled"])
           for row in timeline])


if __name__ == "__main__":
    main()
