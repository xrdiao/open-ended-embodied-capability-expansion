"""Validate shared capability cards / gap ledger, and sync generalizable task gaps.

Public, dependency-free (Python 3 standard library).

  python knowledge_records.py validate <skills_dir>
  python knowledge_records.py check-reason <json-file-or-string>
  python knowledge_records.py sync-gaps <task.json> <skills_dir> --task-id <id>

Formats: skills/knowledge.schema.json.  Besides the structure, content rules keep
inherited knowledge generic: no numeric arrays (coordinates/poses), no position,
timing or route keys, no absolute paths or references to historical workspaces/runs,
no coordinate-like tuples inside text.  sync-gaps is run by the supervisor at
acceptance; it only takes gaps whose reason object has generalizable=true.
"""
import argparse, json, os, re, sys, tempfile
from pathlib import Path

LEVELS = {"offline", "replay", "ros", "physical_closed_loop", "cross_scene"}
STATUS = {"open", "closed", "superseded"}
SCOPES = {"component", "pipeline"}
CLASSES = {"missing_capability", "composition_failure", "parameter", "infrastructure"}
SHA = re.compile(r"^[a-f0-9]{64}$")
TASK = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}$")
GAP_ID = re.compile(r"^[a-z0-9][a-z0-9-]{1,80}$")
CLASS = re.compile(r"^[a-z0-9][a-z0-9_-]{1,60}$")
REL = re.compile(r"^(?!/)(?!.*\.\.)[A-Za-z0-9_./-]{1,200}$")
FORBIDDEN_KEYS = {"xy", "xyz", "pos", "position", "positions", "quat", "quaternion", "orientation",
                  "yaw", "pitch", "roll", "waypoint", "waypoints", "path_points", "trajectory", "route",
                  "stamp", "stamp_ns", "timestamp", "time_s", "qpos", "joint_positions", "joint_targets",
                  "coordinates", "target_xy", "pose", "poses"}
LEAK = re.compile(r"(/home/|/tmp/|workspaces/|tasks/|runs/|private_|HANDOFF)")
TUPLE = re.compile(r"[\[(]\s*-?\d+(\.\d+)?\s*,\s*-?\d+(\.\d+)?(\s*,\s*-?\d+(\.\d+)?)?\s*[\])]")


class Invalid(ValueError):
    pass


def _text(v, where, lo=3, hi=600):
    if not isinstance(v, str) or not lo <= len(v) <= hi:
        raise Invalid(f"{where}: text of {lo}-{hi} chars required")
    if LEAK.search(v):
        raise Invalid(f"{where}: references a path, run or historical instance")
    if TUPLE.search(v):
        raise Invalid(f"{where}: coordinate-like tuple in text")


def _content(obj, where):
    """Generic content rules applied recursively."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            if str(k).lower() in FORBIDDEN_KEYS:
                raise Invalid(f"{where}.{k}: instance-specific key not allowed")
            _content(v, f"{where}.{k}")
    elif isinstance(obj, list):
        if len(obj) >= 2 and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in obj):
            raise Invalid(f"{where}: numeric array (coordinate/pose/sequence) not allowed")
        for i, v in enumerate(obj):
            _content(v, f"{where}[{i}]")


def _keys(obj, where, required, optional=()):
    if not isinstance(obj, dict):
        raise Invalid(f"{where}: object required")
    missing = [k for k in required if k not in obj]
    extra = [k for k in obj if k not in required and k not in optional]
    if missing or extra:
        raise Invalid(f"{where}: missing {missing} extra {extra}")


def _attempt(a, where):
    _keys(a, where, ("approach", "source", "result"))
    for k in ("approach", "source", "result"):
        _text(a[k], f"{where}.{k}", lo=2)


def _status(obj, where):
    if obj["status"] not in STATUS:
        raise Invalid(f"{where}.status invalid")
    if obj["status"] == "open":
        if obj["closed_by"] is not None:
            raise Invalid(f"{where}: open gap must have closed_by=null")
    else:
        _text(obj["closed_by"], f"{where}.closed_by")


def check_capability(obj, where="CAPABILITY.json"):
    _keys(obj, where, ("provides", "requires", "validated", "failure_modes", "open_gaps"), ("scope", "entry", "signature"))
    _content({k:v for k,v in obj.items() if k not in ("entry","signature")}, where)
    if any(k in obj for k in ("entry","signature")):
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"robot-skill-runtime"))
        from cap_contract import check_fields
        check_fields(obj)
    if obj.get("scope", "component") not in SCOPES:
        raise Invalid(f"{where}.scope must be one of {sorted(SCOPES)}")
    for k in ("provides", "requires"):
        if not isinstance(obj[k], list):
            raise Invalid(f"{where}.{k}: array required")
        for i, v in enumerate(obj[k]):
            _text(v, f"{where}.{k}[{i}]", lo=2, hi=200)
    if not obj["provides"]:
        raise Invalid(f"{where}.provides: at least one capability")
    for i, v in enumerate(obj["validated"]):
        w = f"{where}.validated[{i}]"
        _keys(v, w, ("condition", "level", "evidence_path", "evidence_sha256", "task"))
        _text(v["condition"], w + ".condition")
        if v["level"] not in LEVELS: raise Invalid(w + ".level invalid")
        if not REL.match(v["evidence_path"]): raise Invalid(w + ".evidence_path must be relative to the skill")
        if not SHA.match(v["evidence_sha256"]): raise Invalid(w + ".evidence_sha256 invalid")
        if not TASK.match(v["task"]): raise Invalid(w + ".task invalid")
    for i, v in enumerate(obj["failure_modes"]):
        w = f"{where}.failure_modes[{i}]"
        _keys(v, w, ("condition", "observed_effect", "level", "evidence_path"))
        _text(v["condition"], w + ".condition"); _text(v["observed_effect"], w + ".observed_effect")
        if v["level"] not in LEVELS: raise Invalid(w + ".level invalid")
        if not REL.match(v["evidence_path"]): raise Invalid(w + ".evidence_path must be relative to the skill")
    for i, g in enumerate(obj["open_gaps"]):
        if not isinstance(g, str) or not GAP_ID.match(g):
            raise Invalid(f"{where}.open_gaps[{i}] invalid gap id")


def check_gap(obj, where="GAPS.jsonl"):
    _keys(obj, where, ("id", "capability_class", "description", "first_seen_task", "occurrences",
                       "attempted", "status", "closed_by"))
    _content(obj, where)
    if not GAP_ID.match(str(obj["id"])): raise Invalid(where + ".id invalid")
    if not CLASS.match(str(obj["capability_class"])): raise Invalid(where + ".capability_class invalid")
    _text(obj["description"], where + ".description")
    if not TASK.match(str(obj["first_seen_task"])): raise Invalid(where + ".first_seen_task invalid")
    if not obj["occurrences"]: raise Invalid(where + ".occurrences empty")
    for i, o in enumerate(obj["occurrences"]):
        w = f"{where}.occurrences[{i}]"
        _keys(o, w, ("task", "evidence"))
        if not TASK.match(str(o["task"])): raise Invalid(w + ".task invalid")
        if not o["evidence"] or not all(isinstance(e, str) and SHA.match(e) for e in o["evidence"]):
            raise Invalid(w + ".evidence must be SHA-256 fingerprints")
    for i, a in enumerate(obj["attempted"]):
        _attempt(a, f"{where}.attempted[{i}]")
    _status(obj, where)


def check_reason(obj, where="reason"):
    _keys(obj, where, ("classification", "hypothesis", "generalizable", "capability_class", "description",
                       "attempted", "status", "closed_by"))
    _content(obj, where)
    if obj["classification"] not in CLASSES: raise Invalid(where + ".classification invalid")
    if not isinstance(obj["generalizable"], bool): raise Invalid(where + ".generalizable must be boolean")
    if not CLASS.match(str(obj["capability_class"])): raise Invalid(where + ".capability_class invalid")
    _text(obj["hypothesis"], where + ".hypothesis"); _text(obj["description"], where + ".description")
    for i, a in enumerate(obj["attempted"]):
        _attempt(a, f"{where}.attempted[{i}]")
    _status(obj, where)


def read_ledger(path):
    rows = []
    if path.exists():
        for n, line in enumerate(path.read_text().splitlines(), 1):
            if line.strip():
                row = json.loads(line); check_gap(row, f"GAPS.jsonl:{n}"); rows.append(row)
    ids = [r["id"] for r in rows]
    if len(ids) != len(set(ids)):
        raise Invalid("GAPS.jsonl: duplicate gap id")
    return rows


def validate(skills):
    skills = Path(skills); report = {"cards": [], "gaps": 0, "skills_without_card": []}
    for d in sorted(p for p in skills.iterdir() if p.is_dir()):
        card = d / "CAPABILITY.json"
        if card.exists():
            obj = json.loads(card.read_text()); check_capability(obj, f"{d.name}/CAPABILITY.json")
            for v in obj["validated"] + obj["failure_modes"]:
                if not (d / v["evidence_path"]).resolve().is_relative_to(d.resolve()):
                    raise Invalid(f"{d.name}: evidence outside skill")
            if "entry" in obj:
                from cap_contract import entry_file
                entry_file(d,obj)

            report["cards"].append(d.name)
        else:
            report["skills_without_card"].append(d.name)
    rows = read_ledger(skills / "GAPS.jsonl")
    report["gaps"] = len(rows)
    known = {r["id"] for r in rows}
    for d in report["cards"]:
        for g in json.loads((skills / d / "CAPABILITY.json").read_text())["open_gaps"]:
            if g not in known:
                raise Invalid(f"{d}/CAPABILITY.json: open gap {g} not in GAPS.jsonl")
    return report


def sync_gaps(task_json, skills, task_id):
    if not TASK.match(task_id):
        raise Invalid("task id invalid")
    state = json.loads(Path(task_json).read_text()); skills = Path(skills)
    ledger = skills / "GAPS.jsonl"; rows = read_ledger(ledger); by = {r["id"]: r for r in rows}
    report = {"added": [], "updated": [], "skipped": {}}
    for name, g in sorted(state.get("gaps", {}).items()):
        reason = g.get("reason")
        if isinstance(reason, str):
            try: reason = json.loads(reason)
            except ValueError: pass
        if not isinstance(reason, dict) or reason.get("generalizable") is not True:
            report["skipped"][name] = "not marked generalizable"; continue
        try:
            check_reason(reason, f"gap {name}")
            if not GAP_ID.match(name): raise Invalid(f"gap {name}: id must match {GAP_ID.pattern}")
        except Invalid as exc:
            report["skipped"][name] = str(exc); continue
        evidence = sorted({e["sha256"] for e in g.get("evidence", []) if isinstance(e, dict) and SHA.match(str(e.get("sha256", "")))})
        if not evidence:
            report["skipped"][name] = "no evidence fingerprints"; continue
        occ = {"task": task_id, "evidence": evidence}
        if name not in by:
            row = {"id": name, "capability_class": reason["capability_class"], "description": reason["description"],
                   "first_seen_task": task_id, "occurrences": [occ], "attempted": reason["attempted"],
                   "status": reason["status"], "closed_by": reason["closed_by"]}
            check_gap(row, f"new gap {name}"); rows.append(row); by[name] = row; report["added"].append(name)
            continue
        row = by[name]
        if row["status"] != "open" and reason["status"] == "open":
            report["skipped"][name] = "gap already closed/superseded; a recurrence needs a new id"; continue
        old = next((o for o in row["occurrences"] if o["task"] == task_id), None)
        if old: old["evidence"] = sorted(set(old["evidence"]) | set(evidence))
        else: row["occurrences"].append(occ)
        seen = {json.dumps(a, sort_keys=True) for a in row["attempted"]}
        row["attempted"] += [a for a in reason["attempted"] if json.dumps(a, sort_keys=True) not in seen]
        if reason["status"] != "open":
            row["status"], row["closed_by"] = reason["status"], reason["closed_by"]
        check_gap(row, f"updated gap {name}"); report["updated"].append(name)
    fd, tmp = tempfile.mkstemp(dir=skills, prefix=".GAPS.", suffix=".tmp")
    with os.fdopen(fd, "w") as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False, sort_keys=True) + "\n")
    os.replace(tmp, ledger)
    return report


PERSISTENT_TASKS = 3


def task_key(task):
    """Normalize task labels ('g1-mobile-manipulation-task-006' == 'task_006')."""
    m = re.search(r"task[_-]?0*(\d+)$", str(task))
    return f"task_{int(m.group(1)):03d}" if m else str(task)


def persistent_gaps(rows, threshold=PERSISTENT_TASKS):
    return [r for r in rows if r["status"] == "open"
            and len({task_key(o["task"]) for o in r["occurrences"]}) >= threshold]


def _description(skill_dir):
    md = skill_dir / "SKILL.md"
    if not md.exists():
        return ""
    for line in md.read_text().splitlines()[:12]:
        if line.startswith("description:"):
            return line.split(":", 1)[1].strip().strip('"')
    return ""


def index(skills):
    """Markdown digest of the shared library: pipelines, components, open gaps."""
    skills = Path(skills); validate(skills)
    pipe, comp, bare = [], [], []
    for d in sorted(p for p in skills.iterdir() if p.is_dir()):
        card = d / "CAPABILITY.json"
        if not card.exists():
            bare.append(d); continue
        obj = json.loads(card.read_text())
        (pipe if obj.get("scope") == "pipeline" else comp).append((d, obj))
    out = ["# 公共能力索引", "",
           "由 `skills/autonomous-robot-task-execution/knowledge_records.py index skills` 生成。按当前目标、接口与实际证据选择候选；详细调用方式见各 Skill 的 SKILL.md，适用与失效条件见 CAPABILITY.json。流程封装不代表完整能力已通过验证。", ""]
    def card_lines(d, obj):
        lines = [f"### {d.name}", "", f"- 提供：{'；'.join(obj['provides'])}", f"- 前提：{'；'.join(obj['requires']) or '无'}"]
        for v in obj["validated"]:
            lines.append(f"- 已验证（{v['level']}，{v['task']}）：{v['condition']}")
        for f in obj["failure_modes"]:
            lines.append(f"- 已知失效（{f['level']}）：{f['condition']} → {f['observed_effect']}")
        if obj["open_gaps"]:
            lines.append(f"- 关联开放缺口：{', '.join(obj['open_gaps'])}")
        return lines + [""]
    rows = read_ledger(skills / "GAPS.jsonl")
    pers = persistent_gaps(rows)
    out += [f"## 持续缺口（在 {PERSISTENT_TASKS} 个及以上任务中仍开放）", "",
            "优先处理与本任务相关的持续缺口，沿用已有有效评估。实际能力缺失或组合失效时即比较获取、适配与替换，无需等到此统计阈值；按任务允许的访问范围检索并验证候选，更新相关 attempted。", ""]
    for r in pers:
        tasks = sorted({task_key(o["task"]) for o in r["occurrences"]})
        ext = sum(1 for a in r["attempted"] if a["source"].lower() not in ("self-built",))
        out.append(f"- `{r['id']}`（{', '.join(tasks)}）：{r['description']}（已记录尝试 {len(r['attempted'])} 次）")
    if not pers: out.append("（暂无）")
    out += ["", "## 任务级流程候选（scope=pipeline；验证范围见下文）", ""]
    for d, obj in pipe: out += card_lines(d, obj)
    if not pipe: out += ["（暂无）", ""]
    out += ["## 组件能力", ""]
    for d, obj in comp: out += card_lines(d, obj)
    out += ["## 没有能力卡片的 Skill", ""]
    for d in bare: out.append(f"- {d.name}：{_description(d)}")
    out += ["", "## 缺口账本（GAPS.jsonl）", ""]
    for status in ("open", "closed", "superseded"):
        for r in [r for r in rows if r["status"] == status]:
            tasks = ", ".join(sorted({task_key(o["task"]) for o in r["occurrences"]}))
            tried = "；".join(f"{a['approach']}（{a['source']}）→{a['result']}" for a in r["attempted"]) or "无"
            line = f"- [{status}] `{r['id']}`（{r['capability_class']}，出现于 {tasks}）：{r['description']} 已尝试：{tried}"
            if r["closed_by"]: line += f" 关闭依据：{r['closed_by']}"
            out.append(line)
    if not rows: out.append("（暂无）")
    return "\n".join(out) + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = p.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("validate"); a.add_argument("skills")
    a = sp.add_parser("check-reason"); a.add_argument("reason")
    a = sp.add_parser("index"); a.add_argument("skills"); a.add_argument("--out")
    a = sp.add_parser("sync-gaps"); a.add_argument("task_json"); a.add_argument("skills"); a.add_argument("--task-id", required=True)
    args = p.parse_args()
    try:
        if args.cmd == "validate": out = validate(args.skills)
        elif args.cmd == "index":
            text = index(args.skills)
            if args.out: Path(args.out).write_text(text); out = {"ok": True, "out": args.out}
            else: print(text, end=""); return
        elif args.cmd == "check-reason":
            src = Path(args.reason)
            obj = json.loads(src.read_text() if src.is_file() else args.reason); check_reason(obj); out = {"ok": True}
        else: out = sync_gaps(args.task_json, args.skills, args.task_id)
    except (Invalid, ValueError, KeyError, TypeError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False)); sys.exit(1)
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
