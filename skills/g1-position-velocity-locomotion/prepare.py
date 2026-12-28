"""Validate the bundled policy and optionally prepare the isolated ONNX backend."""
import argparse
import hashlib
from importlib.util import find_spec
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
POLICY = ROOT / "policy"
RUNTIME = ROOT / ".runtime" / f"{sys.implementation.cache_tag}-ort-1.23.2"
HASHES = {
    "policy.onnx": "610c27e463a8f666aa50a06346678c00b4df3859f10b54bcc1f817c28251406f",
    "deploy.yaml": "64b04c0596a7010f39f8ac6e9ec46dc750141063cdcf2d42c83ecc444e57bc63",
}


def policy_paths():
    for name, expected in HASHES.items():
        path = POLICY / name
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"Policy checksum mismatch: {path}")
    return POLICY / "policy.onnx", POLICY / "deploy.yaml"


def load_runtime():
    if find_spec("onnxruntime") is None and RUNTIME.is_dir():
        sys.path.append(str(RUNTIME))
    try:
        import onnxruntime as ort
    except ImportError as error:
        raise RuntimeError("ONNX Runtime unavailable. Run prepare.py --install-runtime.") from error
    return ort


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install-runtime", action="store_true")
    args = parser.parse_args()
    policy_paths()
    if args.install_runtime and find_spec("onnxruntime") is None and not RUNTIME.exists():
        RUNTIME.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=RUNTIME.parent) as temp:
            staging = Path(temp) / "runtime"
            subprocess.run([sys.executable, "-m", "pip", "install", "--no-deps",
                            "--target", str(staging), "onnxruntime==1.23.2"], check=True)
            subprocess.run([sys.executable, "-c",
                            "import sys; sys.path.append(sys.argv[1]); import onnxruntime",
                            str(staging)], check=True)
            try:
                staging.rename(RUNTIME)
            except OSError:
                if not RUNTIME.is_dir():
                    raise
    print(f"Policy hashes verified. ONNX Runtime {load_runtime().__version__} ready.")
