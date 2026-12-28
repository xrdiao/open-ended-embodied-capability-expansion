"""Research-side scene compilation. The controller gets only the socket."""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

PROJECT = Path("/home/sysu/atest/franka_agent_trial")
PORTFOLIO = PROJECT / "robots/portfolio/models"
XARM = Path("/home/sysu/atest/robot-baselines-expansion-20261208/portfolio/models/ufactory_xarm7")
ASSETS = {
    "P08": PORTFOLIO / "franka_emika_panda/panda.xml",
    "X02": XARM / "xarm7.xml",
    "A05": PORTFOLIO / "aloha/scene.xml",
}
INTERFACE = {
    "P08": {"robot": "Franka Panda", "goal": "把桌上的单张票据收进票据盘。",
            "cameras": ["overhead", "overview", "wrist"], "steps": 1400},
    "X02": {"robot": "UFACTORY xArm7", "goal": "按送检单把样品盒放到对应的检测槽，并报告缺件。",
            "cameras": ["overhead", "overview", "wrist"], "steps": 2000},
    "A05": {"robot": "ALOHA 2", "goal": "把左侧取货口的样品送入右侧检测槽。",
            "cameras": ["overhead_cam", "worms_eye_cam", "wrist_cam_left", "wrist_cam_right"],
            "steps": 1800},
}
JOINTS = {
    "P08": [f"joint{i}" for i in range(1, 8)] + ["finger_joint1"],
    "X02": [f"joint{i}" for i in range(1, 8)] + ["left_driver_joint"],
    "A05": [f"{arm}/{joint}" for arm in ("left", "right") for joint in
            ("waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate", "left_finger")],
}
KEYS = {"P08": "home", "X02": "home", "A05": "neutral_pose"}
CONTROL_HZ = 20
WARMUP_STEPS = 10
SIZE = (640, 360)
COLORS = ("0.9 .55 .12 1", ".2 .60 .85 1", ".66 .33 .73 1", ".2 .7 .45 1")
GLYPHS = {
    "1": "00100 01100 00100 00100 00100 00100 01110",
    "2": "01110 10001 00001 00010 00100 01000 11111",
    "3": "11110 00001 00001 01110 00001 00001 11110",
    "4": "00010 00110 01010 10010 11111 00010 00010",
    "A": "01110 10001 10001 11111 10001 10001 10001",
    "B": "11110 10001 10001 11110 10001 10001 11110",
    "C": "01111 10000 10000 10000 10000 10000 01111",
}


def expanded(path):
    root = ET.parse(path).getroot()
    for include in root.findall("include"):
        i = list(root).index(include)
        root.remove(include)
        for element in expanded(path.parent / include.attrib["file"]):
            root.insert(i, element)
            i += 1
    return root


def numbers(values):
    return " ".join(format(float(x), ".12g") for x in values)


def box(parent, name, xyz, half, rgba, **attrs):
    return ET.SubElement(parent, "geom", type="box", name=name, pos=numbers(xyz),
                         size=numbers(half), rgba=rgba, **attrs)


def label(parent, name, text, x, y, z, size):
    rows = GLYPHS[text].split()
    # Merge contiguous horizontal pixels into one visual-only geom.
    for i, row in enumerate(rows):
        j = 0
        while j < len(row):
            end = j + 1
            if row[j] == "1":
                while end < len(row) and row[end] == "1":
                    end += 1
                box(parent, f"{name}-{i}-{j}",
                    (x + ((j + end - 1) * 0.5 - 2) * size, y + (3-i) * size, z),
                    ((end-j) * size * .5, size * .5, .00011), ".04 .05 .06 1",
                    contype="0", conaffinity="0", mass="0")
            j = end


def tray(world, name, x, y, bottom, hx, hy, rgba):
    box(world, name+"_bottom", (x, y, bottom-.003), (hx+.004, hy+.004, .003), rgba)
    for side in (-1, 1):
        box(world, f"{name}_x{side}", (x+side*(hx+.002), y, bottom+.008),
            (.002, hy+.004, .008), rgba)
        box(world, f"{name}_y{side}", (x, y+side*(hy+.002), bottom+.008),
            (hx, .002, .008), rgba)


def free_box(world, name, xy, yaw, z, half, rgba):
    body = ET.SubElement(world, "body", name=name, pos=numbers([*xy,z]),
                         euler=numbers([0,0,math.radians(yaw)]))
    ET.SubElement(body, "freejoint", name=name)
    box(body, name+"_shell", (0,0,0), half, rgba, friction="1.15 .008 .0005",
        density="480", condim="4")
    return body


def paper(world, row):
    x, y = row["ticket_xy"]
    theta = math.radians(row["ticket_yaw"])+math.pi
    dx = .013
    root = ET.SubElement(world,"body",name="receipt",pos=numbers(
        [x-3*dx*math.cos(theta),y-3*dx*math.sin(theta),.0012]),
        euler=numbers([0,0,theta]))
    ET.SubElement(root, "freejoint", name="receipt")
    panels = []
    body = root
    for i in range(7):
        if i:
            body = ET.SubElement(body,"body",name=f"receipt_segment_{i}",pos=numbers([dx,0,0]))
            turn = (row["curl_m"]/.014)*(.29 if i==5 else .59 if i==6 else 0.)
            ET.SubElement(body,"joint",name=f"receipt_bend_{i}",axis="0 -1 0",
                          range="-.9 .95",springref=str(turn),stiffness=".028",
                          armature=".000008",damping=".0002")
        name = f"paper_panel_{i}"
        box(body,name,(0,0,0),(dx*.5+.00004,.026,.00043),
            ".96 .96 .84 1" if i%2==0 else ".91 .92 .81 1",density="1000",
            contype="2",conaffinity="1",friction=".72 .004 .0001",condim="3",solref=".006 1")
        if i:
            panels.append((f"receipt_bend_{i}", turn))
    return {"targets":[{"id":"receipt","tray":[*row["tray_xy"],.006,.067,.053]}],
            "paper_initial_bend":panels}

def sample_boxes(world, row):
    slots = {"A": (.36,.235), "B": (.485,.235), "C": (.61,.235)}
    places = [(.35,-.203), (.48,-.215), (.61,-.201)]
    geometry = {"targets": [], "missing": [], "order": row["order"]}
    for symbol, (x,y) in slots.items():
        tray(world, "slot_"+symbol, x, y, .006, .043,.040, ".18 .40 .28 1")
        box(world, "plate_"+symbol, (x,y+.063,.004), (.022,.020,.003), ".94 .94 .90 1",
            contype="0", conaffinity="0")
        label(world, "slotglyph_"+symbol, symbol, x,y+.063,.0071,.0045)
    for position, article in enumerate(row["samples"]):
        if article:
            key = str(article)
            x,y = places[position]
            dx,dy,yaw = row["pose_jitter"][position]
            body = free_box(world, f"sample_{key}", (x+dx,y+dy), yaw, .0193,
                            (.026,.022,.019), COLORS[article-1])
            box(body, "sample_label_"+key, (0,0,.0191), (.014,.014,.00012), ".94 .94 .90 1",
                contype="0", conaffinity="0", mass="0")
            label(body, "sample_glyph_"+key, key, 0,0,.01926,.0034)
            geometry["targets"].append(
                {"id": f"sample_{key}", "tray": [*slots[row["order"][key]], .006, .043,.040],
                 "half": [.026,.022,.019]})
    geometry["missing"] = sorted(set(row["order"]) - {str(i) for i in row["samples"] if i})
    return geometry


def handoff(world, row):
    for old in list(world):
        if old.get("name") == "table" or old.get("mesh") in ("tabletop","tablelegs"):
            world.remove(old)
        if old.get("class") == "frame":
            old.set("contype","0")
            old.set("conaffinity","0")
    for side in (-1, 1):
        box(world, "pickup_support" if side < 0 else "delivery_support", (side*.493,.06,-.021),
            (.121,.32,.02), ".22 .26 .28 1")
    x,y = row["pickup_xy"]
    # The sample overhangs the inner edge of a narrow pickup shelf.
    box(world, "pickup_lip", (x-.026,y,.013), (.038,.043,.013), ".40 .52 .58 1")
    half = [.056,.019,.019]
    free_box(world, "sample", (x,y), row["sample_yaw"], .0453, half, ".9 .61 .11 1")
    tray(world, "detector", *row["tray_xy"], .012, .075, .036, ".18 .46 .30 1")
    return {"targets":[{"id":"sample","tray":[*row["tray_xy"],.012,.075,.036],"half":half}]}


def compile_case(row, output):
    task = row["task"]
    asset = ASSETS[task]
    model = expanded(asset)
    model.set("model", "core8_"+task)
    for compiler in model.findall("compiler"):
        compiler.set("meshdir", str(asset.parent / "assets"))
        compiler.set("texturedir", str(asset.parent / "assets"))
    world = model.find("worldbody")
    key = model.find("keyframe").find(f"key[@name='{KEYS[task]}']")
    init = {name: [float(x) for x in key.attrib[name].split()] for name in ("qpos","ctrl")}
    model.remove(model.find("keyframe"))
    if task != "A05":
        box(world, "table", (.53,0,-.025), (.27,.43,.025), ".24 .27 .30 1")
        ET.SubElement(world, "geom", name="floor", type="plane", size="2 2 .04",
                      pos="0 0 -.65", rgba=".22 .24 .25 1")
        ET.SubElement(world, "light", pos="0.50 -0.2 1.5", directional="true", dir=".1 .25 -1")
        ET.SubElement(world, "camera", name="overhead", pos=".52 .02 .97",
                      quat="1 0 0 0", fovy="42")
        ET.SubElement(world, "camera", name="overview", pos=".99 -.89 .66",
                      xyaxes=".90 .43 0 -.19 .40 .89", fovy="48")
        mount = world.find(".//body[@name='hand']") if task == "P08" else world.find(".//site[@name='link_tcp']/..")
        if task == "P08":
            ET.SubElement(mount, "site", name="panda_tcp", pos="0 0 .1034", size=".002", rgba="0 0 0 0")
        ET.SubElement(mount, "camera", name="wrist", pos=".040 -.02 .065",
                      xyaxes="0 1 0 1 0 0", fovy="62")
    else:
        # Scene.xml appends a second worldbody. XML may contain several worldbody sections.
        world = model.findall("worldbody")[-1]
    if task == "P08":
        tray(world, "receipt_tray", *row["tray_xy"], .006, .067, .053, ".16 .50 .33 1")
        metadata = paper(world,row)
    elif task == "X02":
        metadata = sample_boxes(world,row)
    else:
        metadata = handoff(world,row)
    if task == "P08":
        option = model.find("option")
        if option is None:
            option = ET.SubElement(model, "option")
        option.set("integrator", "implicitfast")
        option.set("timestep", ".001")
    output.write_bytes(ET.tostring(model, encoding="utf-8"))
    return init, metadata


def practice_row(task, seed):
    import random
    rng = random.Random(seed)
    if task == "P08":
        return {"task":task,"seed":seed,"ticket_xy":[.34+rng.uniform(-.009,.009),-.10],
                "ticket_yaw":rng.uniform(-13,13),"curl_m":.014 if seed % 2 else 0.,
                "tray_xy":[.57,.16]}
    if task == "X02":
        ids = rng.sample([1,2,3,4],3)
        row = {"task":task,"seed":seed,"samples":ids.copy(),
               "order":dict(zip(map(str,ids),rng.sample("ABC",3))),
               "pose_jitter":[[rng.uniform(-.01,.01),rng.uniform(-.01,.01),
                               rng.uniform(-20,20)] for _ in range(3)]}
        if seed % 3 == 0:
            row["samples"][seed%3] = None
        return row
    return {"task":task,"seed":seed,"pickup_xy":[-.448,.135+rng.uniform(-.012,.012)],
            "sample_yaw":rng.uniform(-9,9),"tray_xy":[.473,.167+rng.uniform(-.02,.02)]}
