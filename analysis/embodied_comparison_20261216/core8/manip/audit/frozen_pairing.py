"""Archive the exact preregistered verifier and independently reconstruct fixed starts."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"private"))
from serve import frozen_row, verify_frozen

ORIGINAL = "973927c0345daa9d05d7c9f9ca2ce2b1c19cbfa95fb923462db7fdd85f7550d8"


def archive_original():
    s = (ROOT/"private/serve.py").read_text()
    s = s.replace("\nimport numpy as np\nfrom PIL import Image\n","")
    s = s.replace('keys = ["reset_sha256","prewarm_sha256","scene_xml_sha256"]',
                  'keys = ["reset_sha256","prewarm_sha256","scene_xml_sha256","first_frame_sha256"]')
    start = s.index("    encoded_match =")
    end = s.index('    write_json(plant.output',start)
    s = s[:start]+s[end:]
    s = s.replace('        "encoded_frame_sha_matches":encoded_match,"first_frame_rgb_verified":not any(\n'
                  '            key.startswith("first_frame:") for key in failures),\n','')
    assert hashlib.sha256(s.encode()).hexdigest()==ORIGINAL
    archive = ROOT/"audit/serve-preregistered.py"
    if not archive.exists():
        with archive.open("x") as file:
            file.write(s)
    assert hashlib.sha256(archive.read_bytes()).hexdigest()==ORIGINAL
    difference = subprocess.run(
        ["diff","-u","--label","private/serve.py@frozen",str(archive),
         "--label","private/serve.py@runtime",str(ROOT/"private/serve.py")],
        check=False,text=True,capture_output=True)
    assert difference.returncode==1
    (ROOT/"audit/serve-encoded-rgb.diff").write_text(difference.stdout)


def reconstruct(case):
    target = ROOT/"audit/reconstructed"/case
    if not target.exists():
        subprocess.run(["bash",str(ROOT/"private/run.sh"),"--case",case,"--out",str(target),"--snapshot"],
                       cwd=ROOT,check=True)
    verify_frozen(SimpleNamespace(output=target),frozen_row(case))
    receipt = json.loads((target/"binding.json").read_text())
    assert receipt["verified"]
    return receipt


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--archive-only",action="store_true")
    args = parser.parse_args()
    archive_original()
    for name in ("freeze-evidence.sha256","freeze-runtime-v2.sha256"):
        with (ROOT/"audit"/(name+".log")).open("w") as log:
            subprocess.run(["sha256sum","-c",name],cwd=ROOT,check=True,stdout=log)
    if not args.archive_only:
        cases = [r["id"] for r in json.loads((ROOT/"private/frozen.json").read_text())["cases"]]
        results = [reconstruct(case) for case in cases]
        destination = ROOT/"audit/frozen-pairing.json"
        destination.write_text(json.dumps(results,indent=2)+"\n")
        print(f"{len(results)} starts verified without controls or strategy execution")
