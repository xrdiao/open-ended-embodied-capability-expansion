#!/usr/bin/env python3
"""Summarize measured process costs independently of the delivery denominator."""
import csv
import json
from pathlib import Path

from summarize_core8 import write_csv

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parents[2]
NATIVE_GROUPS = {"O1", "O2", "C1"}


def read(path):
    return json.loads(path.read_text())


def native_metrics(row, output):
    index = row["case_id"].rsplit("-", 1)[1]
    key = f'{row["task"].lower()}-{index}-{row["method"].lower()}'
    private = ROOT / "channel" / "seats" / key / "private"
    terminal = private / "terminal.json"
    if not terminal.exists():
        return
    completion = read(terminal)
    output.update(total_seconds=completion.get("total_seconds"),
                  tool_and_transport_seconds=completion.get("tool_seconds"),
                  native_active_seconds=completion.get("active_seconds"),
                  tool_calls=completion.get("calls"))
    data = private / "native.jsonl"
    if data.exists():
        native = [json.loads(line) for line in data.read_text().splitlines()]
        usage = [item["usage"] for item in native if item["event"] == "usage" and item.get("usage")]
        output["model_usage_events"] = len(usage)
        if usage:
            total = usage[-1]["total"]
            output.update(input_tokens=total.get("inputTokens"), output_tokens=total.get("outputTokens"),
                          cached_input_tokens=total.get("cachedInputTokens"))
        output["solver_evidence"] = str(data.relative_to(ROOT))
    trajectory = private / "trajectory.jsonl"
    if trajectory.exists():
        events = [json.loads(line) for line in trajectory.read_text().splitlines()]
        begin = next((x["time"] for x in events if x["event"] == "initial" and x["stage"] == "formal"), None)
        end = next((x["time"] for x in events if x["event"] == "result" and x["stage"] == "formal"), None)
        if begin is not None and end is not None:
            output["formal_sysu_seconds"] = round(end - begin, 3)
    output["direct_human_task_control_minutes"] = 0


def panda_baseline(row, output):
    path = Path(row["evidence"])
    source = PROJECT / path if row["status"] == "reused" else ROOT / path
    if not source.is_file():
        return
    result = read(source)
    output.update(total_seconds=result.get("wall_seconds"), model_usage_events=result.get("decisions"),
                  policy_wall_seconds=result.get("policy_wait_seconds"),
                  shared_model_setup_seconds=result.get("model_setup_seconds"),
                  solver_evidence=row["evidence"])
    if row["status"] != "reused":
        output["direct_human_task_control_minutes"] = 0


def main():
    output = []
    with (ROOT / "ledger.csv").open(newline="") as file:
        for row in csv.DictReader(file):
            record = {key: row[key] for key in ("task", "case_id", "method", "status")}
            if row["method"] in NATIVE_GROUPS:
                native_metrics(row, record)
            elif row["method"] in {"V1", "R0", "O3"} and row.get("evidence"):
                panda_baseline(row, record)
            else:
                continue
            output.append(record)
    write_csv(ROOT / "measured_costs.csv",
              ["task", "case_id", "method", "status", "total_seconds", "formal_sysu_seconds",
               "tool_and_transport_seconds", "native_active_seconds", "policy_wall_seconds",
               "shared_model_setup_seconds", "tool_calls", "model_usage_events", "input_tokens",
               "output_tokens", "cached_input_tokens", "direct_human_task_control_minutes", "solver_evidence"],
              output)


if __name__ == "__main__":
    main()
