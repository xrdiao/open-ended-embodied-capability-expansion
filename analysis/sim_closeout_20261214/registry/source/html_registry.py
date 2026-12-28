"""将可检索字段内联到可直接打开的 HTML。"""
import json

from registry import HERE, GROUPS

def render(rows, matrix, coverage):
    data = {
        "rows": [{k:v for k,v in row.items() if k!="details"} for row in rows],
        "matrix":matrix,
        "groups":GROUPS,
        "counts":dict(coverage["registry_levels"], 独立求解=coverage["independent_sessions"])
    }
    payload = json.dumps(data,ensure_ascii=False,separators=(",",":")).replace("<",r"\u003c")
    template = (HERE/"registry-template.html").read_text()
    script = (HERE/"registry-ui.js").read_text()
    (HERE/"registry.html").write_text(template.replace("__OCE_DATA__",payload).replace("__OCE_SCRIPT__",script))
    render_readme(coverage)



def render_readme(coverage):
    text = (HERE / "README-template.md").read_text()
    values = {
        "__SERIES_COUNT__": coverage["registry_levels"].get("系列", 0),
        "__SESSION_COUNT__": coverage["independent_sessions"],
        "__RUN_COUNT__": coverage["registry_levels"].get("运行", 0),
        "__SOURCE_COUNT__": format(coverage["evidence_sources"], ","),
        "__UNMAPPED_COUNT__": len(coverage["unmapped_run_paths"]),
    }
    for key, value in values.items():
        text = text.replace(key, str(value))
    (HERE / "README.md").write_text(text)
