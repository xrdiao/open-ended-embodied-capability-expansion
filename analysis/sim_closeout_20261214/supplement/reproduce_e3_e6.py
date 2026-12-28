"""Reproduce v4's new descriptive tables from retained data; no robot execution."""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
data = json.loads((root / "E3-E6-data.json").read_text())
safety = json.loads((root.parents[1] / "offline_safety_20261214/summary.json").read_text())
visibility = json.loads((root / "E6-visibility.json").read_text())["observations"]

print("W/N ready-time comparisons (not pooled):")
pair = data["E3"]["pairs"][1]
assert pair["comparable"]
print("E3 pair 2", pair["valid_ready_cost_W_s"], pair["valid_ready_cost_N_s"],
      pair["valid_ready_cost_N_s"] - pair["valid_ready_cost_W_s"])
chains = data["E56"]["chains"]
for k in (1, 2):
    w, n = (chains[f"W{k}"]["candidate_timing"], chains[f"N{k}"]["candidate_timing"])
    delta = n["to_ready_wall_s"] - w["to_ready_wall_s"]
    print(f"E5 pair {k}", w["to_ready_wall_s"], n["to_ready_wall_s"], delta)
    assert delta > 0
    for code in (f"W{k}", f"N{k}"):
        x = chains[code]["outcomes"]
        assert x["supine"]["status"] == "PASS"
        assert all(x[p]["status"] == "FAIL" for p in ("prone", "side"))
print("E6 ready/freeze, R then C:")
for k in (1, 2):
    r, c = (chains[f"R{k}"]["candidate_timing"], chains[f"C{k}"]["candidate_timing"])
    print(k, r["to_ready_wall_s"], c["to_ready_wall_s"],
          r["to_freeze_wall_s"], c["to_freeze_wall_s"])
    assert all(chains[code]["outcomes"][phase]["status"] == "PASS"
               for code in (f"R{k}", f"C{k}") for phase in ("first", "reuse"))
assert data["E56"]["formal_reuse_recovery"] == 26 and data["E56"]["practice"] == 31
assert all(chains[code]["outcomes"]["recovery"]["status"] == "PASS"
           for code in ("RESTORE-G1", "RESTORE-Go2"))
assert data["E56"]["library_update"]["new_capabilities"] == 0
assert all(not x["visibility"] for x in visibility if x["chain"] == "C1")
assert all(len(x["visibility"]) == 1 for x in visibility if x["chain"] == "C2")
print("C1 full geometric occlusion records: 0/2; C2: 2/2")
total = failed = insufficient = 0
for batch, groups in safety["by_batch"].items():
    x = groups["formal"]
    print("Safety", batch, x["count"], x["overall"])
    total += x["count"]
    failed += x["overall"].get("FAIL", 0)
    insufficient += x["overall"].get("INSUFFICIENT_TELEMETRY", 0)
assert (total, failed, insufficient) == (46, 33, 13)
assert safety["g1_attribution"]["runs_with_before_control_overload"] == 0
assert safety["g1_attribution"]["total_ground_peaks_after_control"] == 32
assert safety["restore_g1"]["task_status"] == safety["restore_go2"]["task_status"] == "PASS"
print("All v4 descriptive calculations agree; no pooled effect or new execution.")
