"""Stage source-identical files and partition the archive for managed RD transfer."""
import ast
import hashlib
import os
from pathlib import Path
import re
import shutil
import sys

stage=Path("stage")
root=Path.cwd().resolve().parents[1]
old=(root/"../../embodied_comparison_20261215").resolve()
up=Path("/home/sysu/atest/oce-paper-20261212/baselines-20261215/upstream/OpenRUA")
asset_source=old/"vendor/libero-assets"
fast=old/".fast/lib/python3.12/site-packages"
sim=old/".simvenv/lib/python3.12/site-packages"
base=Path("/home/sysu/miniforge3/envs/franka_ros/lib/python3.12/site-packages")

def copy(source,destination):
    destination.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source,destination)

def link(source,destination):
    destination.parent.mkdir(parents=True,exist_ok=True)
    destination.symlink_to(source.resolve(),target_is_directory=source.is_dir())

def export_sites():
    fast_patterns=("numpy","numpy.libs","numpy-*.dist-info","numba*","llvmlite*","bddl*",
                   "cv2","opencv_python*","easydict*","termcolor*","future*","past","six*",
                   "torchvision*","cloudpickle*","imageio*","lxml*","psutil*","gymnasium*","gym*",
                   "mink*","tqdm*","qpsolvers*","quadprog*","h5py*","packaging*")
    sim_patterns=("torch","torch-*.dist-info","torchgen","OpenGL","pyopengl*","PyOpenGL*",
                  "mujoco*","scipy*","PIL","pillow*","yaml","_yaml","pyyaml*","PyYAML*",
                  "glfw*","absl*","etils*","filelock*","fsspec*","jinja2*","markupsafe*",
                  "typing_extensions*","sympy*","mpmath*","networkx*","zipp*","platformdirs*")
    for name, src, patterns in (("fast",fast,fast_patterns),("sim",sim,sim_patterns),
                                ("base",base,("lxml*","h5py*","certifi*","setuptools*"))):
        paths={p for pattern in patterns for p in src.glob(pattern)}
        for path in paths:
            if not path.name.endswith(".pth"):
                link(path,stage/"site"/name/path.name)
    shutil.copytree(fast/"robosuite",stage/"site/fast/robosuite",
                    ignore=shutil.ignore_patterns("assets","__pycache__"))
    for meta in fast.glob("robosuite-*.dist-info"):
        link(meta,stage/"site/fast"/meta.name)

def export_sources():
    for name in ("panda_seat_v2.py","panda_seat_v2.sh","robot","network.py","sandbox_boot.py"):
        copy(root/"channel/impl"/name,stage/"code/core/channel/impl"/name)
    for name in ("verify_panda.py","panda_cases.csv","PANDA_PREREGISTRATION.md","panda-freeze.sha256"):
        copy(root/name,stage/"code/core"/name)
    shutil.copytree(root/"panda-freeze",stage/"code/core/panda-freeze")
    copy(root.parent/"methods.csv",stage/"code/core/methods.csv")
    for name in ("scene.py","evaluate.py","peer_channel.py"):
        copy(old/name,stage/"code/old"/name)
    name="openrua/robot/sim/bridge/environments/libero.py"
    copy(up/name,stage/"code/OpenRUA"/name)
    libero=old/"vendor/hf-libero"
    shutil.copytree(libero,stage/"code/vendor/hf-libero",symlinks=True,
                    ignore=shutil.ignore_patterns("__pycache__"))
    # Existing relative LIBERO assets symlink targets this layout unchanged.
    (stage/"code/libero-assets").mkdir()
    (stage/"code/vendor/libero-assets").mkdir()
    completed=set()
    count={"libero":0,"robosuite":0}
    for line in Path("asset-open.log").open():
        match=re.search(r'openat\([^,]*,\s*("(?:[^"\\]|\\.)*").*\)\s*=\s*[0-9]+',line)
        if match is None:
            continue
        path=Path(ast.literal_eval(match.group(1)))
        if not path.is_file():
            continue
        real=path.resolve()
        robo_assets=fast/"robosuite/models/assets"
        if real.is_relative_to(asset_source):
            rel=real.relative_to(asset_source)
            dest=stage/"code/vendor/libero-assets"/rel
            key="libero"
        elif real.is_relative_to(robo_assets):
            rel=real.relative_to(robo_assets)
            dest=stage/"site/fast/robosuite/models/assets"/rel
            key="robosuite"
        else:
            continue
        if dest in completed:
            continue
        completed.add(dest)
        count[key]+=1
        link(real,dest)
    if min(count.values())<5:
        raise RuntimeError(f"asset scan did not observe both packages: {count}")
    print("observed asset files",count)
    empty=stage/"code/libero-assets"
    empty.rmdir()

export_sites()
export_sources()
