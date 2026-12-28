"""打包离线索引与已有小型证据。"""
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from export_registry import check_existing

HERE = Path(__file__).resolve().parent

def pack():
    check_existing()
    rows = json.loads((HERE/"registry.json").read_text())
    sources = json.loads((HERE/"sources.json").read_text())
    files = set("""
        README.md registry.html registry.csv registry.json
        questions.csv questions.json questions.tsv sources.csv sources.json
        coverage.json path-gaps.csv git-history.txt git-initial-handoff.md
        lookup.py build.py collect.py collect_recent.py registry.py curated.py export_registry.py html_registry.py README-template.md
        registry-template.html registry-ui.js pack_offline.py additions.json
    """.split())
    files.update(source["local"] for source in sources if source["local"])
    files.update(f'entries/{row["id"]}.json' for row in rows)
    files.update(path.name for path in HERE.glob("rong-[1-5].json"))
    files.update(str(p.relative_to(HERE)) for p in (HERE/'P5-G1').glob('*') if p.is_file() and p.suffix in {'.html','.md','.csv','.json','.zip'})
    files.update(str(p.relative_to(HERE)) for p in (HERE/'P7-G1').glob('*') if p.is_file())
    target = HERE/"oce-registry-offline.zip"
    tmp = target.with_suffix(".tmp")
    with ZipFile(tmp,"w",compression=ZIP_DEFLATED,compresslevel=5) as z:
        for name in sorted(files):
            z.write(HERE/name, name)
    with ZipFile(tmp) as z:
        damaged = z.testzip()
        if damaged or set(z.namelist()) != files:
            raise ValueError(f"离线压缩包校验失败 {damaged}")
    tmp.replace(target)
    print(target, len(files), target.stat().st_size)

if __name__ == "__main__":
    pack()

