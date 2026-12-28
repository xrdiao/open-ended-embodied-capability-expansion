import csv
from pathlib import Path

core = Path(__file__).resolve().parent
with (core.parent / "paired_cases.csv").open(newline="") as source:
    panda = list(csv.DictReader(source))
for suite, prefix, limit in (("libero_spatial", "spatial", 220), ("libero_object", "object", 280)):
    panda.extend(
        dict(case_id=f"{prefix}-0-{index}", robot="Franka Panda", suite=suite,
             task_id=0, init_index=index, step_limit=limit, policy_seed=20261215 + index)
        for index in (2, 3, 4)
    )
with (core / "panda_cases.csv").open("x", newline="") as file:
    writer = csv.DictWriter(file, fieldnames=list(panda[0]))
    writer.writeheader()
    writer.writerows(panda)

methods = {
    "P01": ("O1", "O2", "C1", "V1", "R0", "R1"),
    "P02": ("O1", "O2", "C1", "V1", "R0", "R1"),
    "P08": ("O1", "O2", "C1", "L2", "C2"),
    "X02": ("O1", "O2", "C1", "L2", "C2"),
    "A05": ("O1", "O2", "C1", "L1", "V9"),
    "T03": ("O1", "O2", "C1", "M1"),
    "Q03": ("O1", "O2", "C1", "M1"),
    "H07": ("O1", "O2", "C1", "V8", "R5"),
}
rows = []
for case in panda:
    task = "P01" if case["suite"] == "libero_spatial" else "P02"
    original = int(case["init_index"]) < 2
    for method in (*methods[task], "O3") if original else methods[task]:
        state = "awaiting_historical_equivalence" if original and method in {"R0", "V1", "O3"} else "awaiting_physical_freeze"
        rows.append([task, case["case_id"], method, state, "", "", ""])
for task in methods:
    if task in ("P01", "P02"):
        continue
    for index in range(5):
        for method in methods[task]:
            rows.append([task, f"{task}-{index}", method, "awaiting_physical_freeze", "", "", ""])
for task in ("T03", "Q03"):
    for index in range(5):
        rows.append([task, f"{task}-{index}", "TRAIN", "needs_separate_training", "", "", "protocol training route unavailable"])
with (core / "seats.csv").open("x", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["task", "case_id", "method", "initial_status", "success", "evidence", "reason"])
    writer.writerows(rows)
