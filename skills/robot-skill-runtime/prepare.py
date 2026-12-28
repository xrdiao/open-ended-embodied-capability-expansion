#!/usr/bin/env python3
"""Verify pinned vendor files and reuse dependencies; installation is opt-in."""
from __future__ import annotations

import argparse
import hashlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import urllib.request

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parent
VENDOR = ROOT / "vendor"
LOCAL_DEPS = VENDOR / "python_deps"
MODULES = ("numpy", "yaml", "PIL", "imageio")
WHEEL = {
    "filename": "imageio-2.37.0-py3-none-any.whl",
    "url": "https://files.pythonhosted.org/packages/cb/bd/b394387b598ed84d8d0fa90611a90bee0adc2021820ad5729f7ced74a8e2/imageio-2.37.0-py3-none-any.whl",
    "sha256": "11efa15b87bc7871b61590326b2d635439acc321cf7f8ce996f812543ce10eed",
    "bytes": 315796,
}


def verify_vendor(report):
    manifest = json.loads((VENDOR / "provenance.json").read_text())
    sources = manifest.get("sources")
    if not isinstance(sources, list) or not sources:
        raise ValueError("provenance.sources must contain pinned vendor files")
    for source in sources:
        name = source["path"]
        try:
            path = (VENDOR / name).resolve()
            if not path.is_relative_to(VENDOR.resolve()):
                raise ValueError("Source path escapes vendor")
            data = path.read_bytes()
            digest = hashlib.sha256(data).hexdigest()
            if digest != source["sha256"] or len(data) != source["bytes"]:
                raise ValueError("SHA256 or byte count differs from provenance")
            report["verified"].append({"path": name, "sha256": digest})
        except Exception as exc:
            report["errors"].append({"path": name, "error": str(exc)})


def probe(module_name):
    spec = None
    try:
        spec = importlib.util.find_spec(module_name)
        module = importlib.import_module(module_name)
        location = str(Path(module.__file__).resolve())
        return {
            "version": getattr(module, "__version__", None),
            "path": location,
            "source": "vendor/python_deps"
            if Path(location).is_relative_to(LOCAL_DEPS.resolve()) else "environment",
        }, None
    except Exception as exc:
        return None, {
            "module_present": spec is not None,
            "error": f"{type(exc).__name__}: {exc}",
        }


def install_imageio(report):
    # Only this opt-in branch performs network access or writes dependencies.
    with tempfile.TemporaryDirectory(prefix=".prepare-", dir=VENDOR) as work:
        work = Path(work)
        report["network_used"] = True
        with urllib.request.urlopen(WHEEL["url"], timeout=20) as response:
            data = response.read(WHEEL["bytes"] + 1)
        if len(data) != WHEEL["bytes"] or hashlib.sha256(data).hexdigest() != WHEEL["sha256"]:
            raise ValueError("Downloaded imageio wheel failed pinned SHA256/size verification")
        wheel_path = work / WHEEL["filename"]
        wheel_path.write_bytes(data)
        env = dict(os.environ, TMPDIR=str(work), PYTHONDONTWRITEBYTECODE="1")
        command = [
            sys.executable, "-B", "-m", "pip", "--isolated", "install",
            "--disable-pip-version-check", "--no-index", "--no-cache-dir",
            "--no-deps", "--no-compile", "--target", str(LOCAL_DEPS),
            str(wheel_path),
        ]
        result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=45)
        if result.returncode:
            raise RuntimeError("Local imageio install failed: " + (result.stderr or result.stdout)[-2000:])
        importlib.invalidate_caches()
        info, error = probe("imageio")
        if error:
            raise ImportError("Installed imageio is not importable: " + error["error"])
        report["installed"]["imageio"] = info
        report["missing"].pop("imageio", None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--install-runtime", action="store_true",
        help="If imageio alone is absent, verify and install its pinned wheel locally.",
    )
    args = parser.parse_args(argv)
    report = {
        "ok": False,
        "mode": "install-runtime" if args.install_runtime else "offline",
        "verified": [],
        "reused": {},
        "missing": {},
        "installed": {},
        "network_used": False,
        "errors": [],
    }
    try:
        verify_vendor(report)
        # Preserve the selected interpreter's dependencies before local fallback.
        if str(LOCAL_DEPS) not in sys.path:
            sys.path.append(str(LOCAL_DEPS))
        for name in MODULES:
            info, error = probe(name)
            if error:
                report["missing"][name] = error
            else:
                report["reused"][name] = info
        missing_imageio = report["missing"].get("imageio")
        if args.install_runtime and missing_imageio and not report["errors"]:
            if missing_imageio["module_present"]:
                report["errors"].append({
                    "dependency": "imageio",
                    "error": "Existing package cannot import; repair the selected environment without reinstalling here.",
                })
            elif set(report["missing"]) != {"imageio"}:
                report["errors"].append({
                    "dependency": "imageio",
                    "error": "Reuse an environment with numpy, yaml and PIL before installing imageio.",
                })
            else:
                install_imageio(report)
    except Exception as exc:
        report["errors"].append({"error": f"{type(exc).__name__}: {exc}"})
    report["ok"] = not report["errors"] and not report["missing"]
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
