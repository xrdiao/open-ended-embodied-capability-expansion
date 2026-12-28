"""Build independent practice and immutable formal-case assets on sysu."""
import argparse
import hashlib
import json
import math
import random
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parents[3]
SCOUT = PROJECT.parent / "oce-g1-frontier-scout-001"
BURGER = PROJECT / "robots/portfolio/models/turtlebot3_burger"
GO2 = PROJECT / "scenes/go2_asset_inspection_001"
G1 = SCOUT / "scenes/g1_box_transfer_001"
TASKS = {
    "T03": ("ROBOTIS TurtleBot3 Burger", "巡查仓库三条通道，报告哪条被堵，并返回值班点。面向通道时，从左至右为 1、2、3 号。"),
    "Q03": ("Unitree Go2", "盘点三台设备，逐台报告铭牌上的完整资产编号。"),
    "H07": ("Unitree G1（Dex3-1 双手）", "把桌上的包裹送到另一张桌子的指定托盘内。"),
}
BUDGET = {
    "T03": {"sim_seconds": 300, "run_wall_seconds": 720},
    "Q03": {"sim_seconds": 360, "run_wall_seconds": 900},
    "H07": {"sim_seconds": 600, "run_wall_seconds": 1200},
}
FORMAL = {
    "T03": [
        ((0.00, 0.00, 0.000), False, 1, 2.20),
        ((0.04, -0.06, 0.055), True, 2, 2.35),
        ((-0.04, 0.06, -0.055), False, 3, 2.20),
        ((0.03, 0.03, -0.045), True, 3, 2.50),
        ((-0.05, -0.03, 0.040), False, 2, 2.50),
    ],
    "Q03": [
        ((0.00, 0.00, 0.00), ((0.02, -0.10, 0.00), (0.06, 0.05, 0.02), (0.00, 0.02, -0.02))),
        ((0.12, 0.09, 0.08), ((-0.10, 0.06, 0.03), (0.12, -0.15, -0.02), (-0.10, 0.15, 0.01))),
        ((-0.10, 0.14, -0.10), ((0.14, 0.08, -0.02), (-0.13, 0.09, 0.02), (0.12, -0.09, 0.00))),
        ((0.18, -0.12, -0.15), ((-0.14, -0.10, 0.02), (0.03, 0.12, -0.03), (0.09, 0.11, 0.03))),
        ((-0.13, -0.14, 0.14), ((0.11, -0.15, -0.01), (-0.14, -0.07, 0.03), (-0.12, -0.08, -0.02))),
    ],
    "H07": [
        ((0.00, 0.00, 0.000), (0.000, 0.000, 0.000)),
        ((-0.035, 0.025, -0.040), (0.012, -0.016, 0.050)),
        ((-0.025, -0.025, 0.045), (-0.012, 0.018, -0.050)),
        ((0.025, 0.030, 0.028), (0.014, 0.015, -0.035)),
        ((0.020, -0.030, -0.035), (-0.011, -0.015, 0.040)),
    ],
}
PRACTICE = {
    "T03": ((-0.14, 0.10, -0.1), False, 2, 2.65),
    "Q03": ((-0.18, 0.21, -0.19), ((-0.17, 0.15, 0.01), (0.15, -0.19, 0.00), (-0.15, 0.19, 0.01))),
    "H07": ((-0.060, 0.035, 0.050), (-0.025, -0.032, 0.080)),
}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, result):
    Path(path).write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")


def numbers(values):
    return " ".join(f"{x:.12g}" for x in values)


def quaternion(yaw):
    return [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]


def box(parent, name, xyz, size, rgba, **kwargs):
    return ET.SubElement(parent, "geom", name=name, type="box", pos=numbers(xyz),
                         size=numbers(size), rgba=rgba, **kwargs)


def build_t03(case_dir, spec):
    pose, enabled, blocked, distance = spec
    model = ET.parse(BURGER / "burger.xml").getroot()
    model.find("compiler").set("meshdir", str(BURGER / "meshes"))
    world = model.find("worldbody")
    base = world.find("body[@name='base_link']")
    base.set("pos", numbers((*pose[:2], 0.0102)))
    base.set("quat", numbers(quaternion(pose[2])))
    ET.SubElement(world, "geom", name="floor", type="plane", size="6 6 .05", rgba=".49 .51 .55 1")
    ET.SubElement(world, "light", pos="1.1 0 4", dir="0 0 -1", diffuse=".75 .75 .75")
    for index, y in enumerate((1.96, .65, -.65, -1.96)):
        box(world, f"rack_{index}", (2.20, y, .42), (1.35, .10, .42), ".25 .37 .44 1")
    box(world, "north_wall", (1.20, 2.36, .48), (2.65, .08, .48), ".67 .68 .68 1")
    box(world, "south_wall", (1.20, -2.36, .48), (2.65, .08, .48), ".67 .68 .68 1")
    box(world, "far_wall", (3.95, 0, .48), (.08, 2.36, .48), ".67 .68 .68 1")
    box(world, "near_wall", (-1.05, 0, .48), (.08, 2.36, .48), ".67 .68 .68 1")
    centers = [1.30, 0.0, -1.30]
    box(world, "obstruction", (distance, centers[blocked - 1], .23), (.15, .55, .23), ".65 .31 .15 1")
    box(world, "duty_mark", (0, 0, -.003), (.24, .24, .004), ".98 .76 .13 1",
        contype="0", conaffinity="0")
    ET.SubElement(world, "camera", name="supervisor_overhead", pos="1.25 0 7", fovy="55")
    return model, {
        "initial_drive_enabled": enabled,
        "blocked": blocked,
        "visit_x_m": [1.20, 1.75],
        "centerlines_y_m": centers,
        "visit_y_tolerance_m": .40,
        "duty_xy_m": [0, 0],
        "return_radius_m": .25,
        "return_window_seconds": 1,
        "return_speed_m_s": .03,
    }, [BURGER / "burger.xml"]


def build_q03(case_dir, spec, seed):
    sys.path.insert(0, str(ROOT / "dev/dependencies/qrcode-8.2-py3-none-any.whl"))
    import qrcode

    pose, offsets = spec
    model = ET.parse(GO2 / "model.xml").getroot()
    model.find("compiler").set("meshdir", str(PROJECT / "robots/go2/robot/assets"))
    model.find("compiler").set("texturedir", str(case_dir))
    key = model.find("./keyframe/key")
    qpos = [float(v) for v in key.attrib["qpos"].split()]
    qpos[:2] = pose[:2]
    qpos[3:7] = quaternion(pose[2])
    key.set("qpos", numbers(qpos))
    rng = random.Random(seed)
    expected = {}
    for i, (dx, dy, dz) in enumerate(offsets, 1):
        tag = "ABC"[i - 1]
        expected[tag] = "".join(rng.choice("ABCDEFGHJKLMNPQRSTUVWXYZ23456789") for _ in range(8))
        img = qrcode.QRCode(version=1, error_correction=qrcode.constants.ERROR_CORRECT_M,
                            box_size=12, border=4)
        img.add_data(f"{tag}:{expected[tag]}")
        img.make(fit=False)
        img.make_image().convert("RGB").save(case_dir / f"station_{i}.png")
        for geom in model.findall("worldbody/geom"):
            if not geom.attrib.get("name", "").startswith(f"station_{i}_"):
                continue
            x, y, z = map(float, geom.attrib["pos"].split())
            geom.set("pos", numbers((x + dx, y + dy, z + (dz if geom.attrib["name"].endswith(("_panel", "_label")) else 0))))
    return model, {"expected_inventory": expected}, [GO2 / "model.xml"]


def build_h07(case_dir, spec):
    pose, object_offset = spec
    model = ET.parse(G1 / "model.xml").getroot()
    compiler = model.find("compiler")
    compiler.set("meshdir", str((G1 / compiler.attrib["meshdir"]).resolve()))
    pelvis = model.find("worldbody/body[@name='pelvis']")
    pelvis.set("pos", numbers((*pose[:2], .793)))
    pelvis.set("quat", numbers(quaternion(pose[2])))
    package = model.find("worldbody/body[@name='payload_box']")
    dx, dy, yaw = object_offset
    package.set("pos", numbers((.86 + dx, .18 + dy, .816)))
    package.set("quat", numbers(quaternion(yaw)))
    cfg = json.loads((G1 / "evaluation.json").read_text())
    return model, cfg, [G1 / "model.xml", G1 / "evaluation.json"]


def generate(task, case, case_dir):
    formal = case != "practice"
    seed = 90300 + int(case) if formal else 90392
    spec = FORMAL[task][int(case) - 1] if formal else PRACTICE[task]
    builders = {"T03": build_t03, "Q03": build_q03, "H07": build_h07}
    case_dir.mkdir(parents=True, exist_ok=False)
    args = (case_dir, spec, seed) if task == "Q03" else (case_dir, spec)
    model, evaluator, sources = builders[task](*args)
    ET.indent(model)
    ET.ElementTree(model).write(case_dir / "model.xml", encoding="unicode")
    write_json(case_dir / "predicate.json", evaluator)
    compiler = model.find("compiler")
    references = {str(path): sha(path) for path in sources}
    for item in model.findall(".//mesh"):
        if "file" in item.attrib:
            path = Path(compiler.attrib["meshdir"]) / item.attrib["file"]
            references[str(path)] = sha(path)
    write_json(case_dir / "case.json", {
        "task": task, "case": case, "formal": formal, "seed": seed,
        "budget": BUDGET[task], "warmup": "one native reset plus mj_forward; zero integration steps before snapshot",
        "physics_dt_s": .002,
        "public_task": {"robot": TASKS[task][0], "goal": TASKS[task][1]},
        "initialization": spec, "reference_sha256": references,
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("case", choices=["practice", "01", "02", "03", "04", "05"])
    parser.add_argument("output", type=Path)
    a = parser.parse_args()
    destination = a.output.resolve()
    if not destination.is_relative_to(ROOT):
        raise SystemExit("Output must stay in the locomotion research scope")
    generate(a.task, a.case, destination)
