"""生成总表、来源清单和离线视图。运行脚本只读已有项目材料。"""
import argparse
from collections import defaultdict
import os
from pathlib import Path
import subprocess

from collect import *

def inventory():
    ignored = {".git", ".runtime", ".assets", "assets", "vendor", "deps", "pack_tools",
               ".venv", "venv", "__pycache__", "roslog", "node_modules", "render_libs",
               "meshes", "frames", "snapshots", "site-packages", "sha256", "locks", "robot"}
    large = {".npz", ".npy", ".onnx", ".pth", ".pt", ".safetensors", ".tar", ".tgz", ".gz",
             ".zip", ".b64", ".mp4", ".webp", ".png", ".mcap", ".db3", ".bin", ".so", ".whl"}
    archival = (".tar.gz", ".tgz", ".zip", ".tar", ".b64", ".zst")
    names = re.compile(r"review|result|summary|report|acceptance|audit|manifest|freeze|provenance|reassessment|"
                       r"timeline|handoff|dispatch|terminal|validation|stage-evidence|preflight|comparison", re.I)
    source_dirs = []
    unknown_runs = []
    scan_errors = []
    for root in ROOTS:
        stats = Counter()
        if root.is_file():
            link(None, root)
            stats["项目准备脚本"] += 1
            SOURCE_STATS[root.name] = dict(stats)
            continue
        for directory, subdirs, files in os.walk(root, onerror=lambda e: scan_errors.append(str(e))):
            d = Path(directory)
            stats["盘点目录"] += 1
            subdirs[:] = sorted(x for x in subdirs if x not in ignored and not (d/x).is_symlink())
            # 运行目录中的大文件只建立就地定位。代码/依赖树扫描名称，不复制运行代码。
            is_run = bool(RUN_PATTERN.fullmatch(d.name))
            is_run_like = is_run and "runs" in d.parts and any(n in files for n in RECEIPTS)
            if is_run_like:
                if d.name not in RAW:
                    unknown_runs.append(dict(path=str(d), files=sorted(set(files) & set(RECEIPTS))))
                else:
                    row = ROWS[RAW[d.name]]
                    if str(d) not in {origin["path"] for origin in row["origins"]}:
                        row["origins"].append(absolute_source(d))
            for n in sorted(files):
                p = d / n
                suffix = p.suffix.lower()
                stats["文件名"] += 1
                if p.is_symlink():
                    stats["符号链接"] += 1
                    continue
                include = ((names.search(n) or n in RECEIPTS or n == "TASK.txt" or suffix==".sha256") and
                           suffix in {".md",".json",".jsonl",".txt",".sha256"})
                git_skill = root == FRANKA and "skills" in d.parts and (n == "SKILL.md" or n == "CAPABILITY.json")
                archives = n.lower().endswith(archival) and ("artifact_store" not in d.parts or suffix==".b64")
                resident = is_run and (suffix in large or "trace" in n or suffix==".log")
                weights = suffix in {".onnx",".pth",".pt",".safetensors"}
                if include or git_skill or archives or resident or weights:
                    if resident and not include or archives or weights:
                        EVIDENCE.setdefault(str(p), dict(host="sysu",path=str(p),bytes=p.stat().st_size,sha256=None,local=None))
                    else:
                        link(None,p)
                    stats["来源条目"] += 1
        SOURCE_STATS[root.name] = dict(stats)
        source_dirs.append(str(root))
    return source_dirs, unknown_runs, scan_errors

def git_sources():
    x = subprocess.run(
        ["git", "-C", str(FRANKA), "log","--all","--reflog","--format=%H %aI %s",
         "--name-status", "--", "HANDOFF.md", "README.md", "skills", "tasks", "runs", "workspaces"],
        check=True, capture_output=True, text=True)
    (HERE/"git-history.txt").write_text(x.stdout)
    x = subprocess.run(["git","-C",str(FRANKA),"show","e67dc76:HANDOFF.md"],
                       check=True,capture_output=True,text=True)
    (HERE/"git-initial-handoff.md").write_text(x.stdout)

def setup():
    remote, sessions = ingest_rong()
    for id, title in GROUPS.items():
        add(id,id,title,level="系列",kind="系列",status="归档入口",summary=title)
    load_early()
    collect_franka()
    collect_qr()
    collect_transfer()
    collect_longitudinal()
    collect_research(remote,sessions)
    collect_supporting(remote)
    legacy_runs()
    collect_baseline()
    collect_framework()
    collect_skill_runs()
    collect_additions()
    from collect_recent import collect_recent
    collect_recent()
    for file in sorted(ARCHIVED_REPORTS.iterdir()):
        if file.is_file():
            link(None,file)
    return inventory()

if __name__ == "__main__":
    from export_registry import export
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="只校验已导出的归档")
    args = parser.parse_args()
    if args.check:
        from export_registry import check_existing
        check_existing()
    else:
        git_sources()
        export(*setup())

