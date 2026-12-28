"""Materialize reproducible baseline admission checks and per-case missing rows."""
import csv
from importlib.util import find_spec
import json
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

from cases import ROOT, SCOUT, sha, write_json

BASE = ROOT / "baselines"
SOURCE = BASE / "src"
UPSTREAM = BASE / "upstream"


def revision(path):
    return subprocess.check_output(["git", "-C", path, "rev-parse", "HEAD"], text=True).strip()


def lfs_files(index):
    return {row["path"]: {"bytes": row["size"], "provider_sha256": row["lfs"]["oid"]}
            for row in json.loads(index.read_text()) if row["path"].endswith(".safetensors")}


def m1():
    repos = {
        "rosclaw": ("ROSClaw/rosclaw", "m1-meta"),
        "rosclaw-ros2": ("ROSClaw/rosclaw-ros2", "m1-ros2"),
        "rosclaw-plugin": ("ROSClaw/rosclaw-plugin", "m1-plugin"),
    }
    pkg = SOURCE / "m1-ros2/rosclaw_bringup/config"
    plugin = SOURCE / "m1-plugin/src/tools"
    inputs = [UPSTREAM / "m1_arxiv",
              pkg / "turtlebot3/perception.yaml", pkg / "go2/perception.yaml",
              pkg / "go2/safety_policy.yaml", plugin / "ros2-publish.ts",
              plugin / "ros2-service.ts", plugin / "ros2-camera.ts"]
    profile = {
        "source": {key: {"repository": f"https://github.com/{remote}", "commit": revision(SOURCE / local)}
                   for key, (remote, local) in repos.items()},
        "paper": "https://arxiv.org/abs/2603.26997",
        "paper_artifact_http_status": 401,
        "source_identity_evidence": "The paper lists Marcus Anthony Arnett. The ROS2 repo commit is authored by Marcus Arnett; its stack names OpenDive links, ROSClaw OpenClaw plugin, and TurtleBot3/Go2/G1 profiles.",
        "source_sha256": {str(path.relative_to(ROOT)): sha(path) for path in inputs},
        "backend_requirement": "OpenClaw model gateway and an authorized enrolled provider; paper parity uses GPT-5.2.",
        "runtime_observed": {
            "openclaw_in_path": bool(shutil.which("openclaw")),
            "colcon_in_path": bool(shutil.which("colcon")),
            "rosbridge_importable": find_spec("rosbridge_server") is not None,
            "rclpy_importable": find_spec("rclpy") is not None,
            "provider_env_names_present": {name: bool(os.environ.get(name)) for name in
                                           ["OPENAI_API_KEY", "ANTHROPIC_API_KEY", "GEMINI_API_KEY", "GOOGLE_API_KEY"]},
        },
        "closures": 0, "trained_weights": "None separately furnished by ROSClaw; decisions require the provider model.",
        "T03": {
            "native_source_profile": "TurtleBot3. Stock docs explicitly distinguish Burger without camera and Waffle.",
            "compatible_raw_inputs": "LaserScan, odometry and ROS 2 introspection.",
            "needed_adaptation": "Keep native drive enable as a service and pass fresh stamped base-frame velocity through the original publish API; verify plugin safety validation for TwistStamped. No added camera, navigation skill or default enable.",
            "blocker": "No authorized OpenClaw decision backend in the task-scoped sysu environment; source-only ROS discovery does not qualify as a formal method rollout.",
        },
        "Q03": {
            "native_source_profile": "Go2 ROS profile expects a ROS CompressedImage topic and a ROS cmd_vel transport.",
            "observed_simulation_interface": "Original Go2 EDU simulator exposes SDK2-only front RGB JPEG and SportClient/DDS. Its public API does not provide the profile's depth-image stream.",
            "needed_adaptation": "A verified SDK2-to-ROS bridge for the same RGB JPEG, proprioception and movement; record changing the profile to RGB. Recheck original model gateway and vision service. No synthetic depth, QR decoder or task logic in the shim.",
            "blocker": "ROSClaw OpenClaw model access is unprovisioned, and no verified same-scene SDK2-to-ROS profile was deployed. Stock Go2 profile cannot consume the task simulator's native streams.",
        },
    }
    return profile


def groot():
    profile_src = SOURCE / "r5/uni_robot_agent/integrations/isaaclab_arena"
    recipe = SOURCE / "r5/uni_robot_agent/services/actor/recipes/arena_g1_gr00t.toml"
    v8_meta_file = UPSTREAM / "v8_current_meta"
    r5_meta_file = UPSTREAM / "v8_pinned_meta"
    v8_meta = json.loads(v8_meta_file.read_text())["new_embodiment"]
    v8_config_file = UPSTREAM / "v8_current_config.json"
    r5_config_file = UPSTREAM / "r5_pinned_config.json"
    v8_config = json.loads(v8_config_file.read_text())
    r5_config = json.loads(r5_config_file.read_text())
    v8_revision = json.loads((UPSTREAM / "v8_api").read_text())["sha"]
    h_plant = SCOUT / "robots/g1/g1_sim/plant.py"
    model = ET.parse(ROOT / "dev/scenes/H07/model.xml")
    names = {node.attrib.get("name") for node in model.findall(".//joint")}
    import tomllib
    config = tomllib.loads(recipe.read_text())
    def find_mapping(node):
        if "observation_mapping" in node:
            return node["observation_mapping"]
        for value in node.values():
            if isinstance(value, dict):
                found = find_mapping(value)
                if found is not None:
                    return found
        return None
    mapping = find_mapping(config)
    expected = {name for group in mapping.values() for name in group}
    assert len(expected) == 31 and expected <= names
    assert "def crouch(self, enabled)" in h_plant.read_text()
    binding_src = profile_src / "action_binding.py"
    assert 'environment.metadata.get("wbc") != "homie_v2"' in binding_src.read_text()
    return {
        "V8": {
            "checkpoint": "https://huggingface.co/nvidia/GN1x-Tuned-Arena-G1-Loco-Manipulation",
            "revision": v8_revision, "weights": lfs_files(UPSTREAM / "v8_tree"),
            "processor": "Official GR00T N1.6/T5; no inference was started.",
            "training": "NVIDIA Isaac Lab Arena G1 locomanipulation demonstration dataset.",
            "input_check": {"head_rgb": True, "reference_r5_recipe_matching_joint_names": len(expected),
                            "hf_current_embodiment_tag": v8_meta["embodiment_tag"],
                            "hf_current_state_groups": list(v8_meta["modalities"]["state"]),
                            "hf_current_action_groups": list(v8_meta["modalities"]["action"])},
            "checkpoint_config": {"action_horizon": v8_config["action_horizon"],
                                  "config_sha256": sha(v8_config_file), "metadata_sha256": sha(v8_meta_file)},
            "output_check": "H07 has no synchronized 50 Hz 28 upper-body joints + planar velocity + continuously commanded ground-relative pelvis height on its existing WBC. The high/low control modes are exclusive, and Boolean crouch inhibits nonzero velocity.",
            "source_sha256": {"h07_plant": sha(h_plant), "arena_profile": sha(recipe), "arena_action_binding": sha(binding_src)},
            "blocker": "Frozen weights cannot be executed with an equivalent physical action interface. Requires a validated compatible whole-body adapter or training for the frozen H07 interface.",
            "weights_downloaded": False, "gpu_started": False,
        },
        "R5": {
            "source": "https://github.com/Open-RUA/uni-robot-agent",
            "commit": revision(SOURCE / "r5"),
            "arena_commit": "aad4f25f44cc439c363c2b60f1fd170dfd10d2a5",
            "gr00t_n1_6_commit": "9b37aa1ce69c73c6d165233fa88128283bba4508",
            "weight_revision": "dfe74af855007f26093f362cd2d7a2f404b64b93",
            "checkpoint_config": {"action_horizon": r5_config["action_horizon"],
                                  "config_sha256": sha(r5_config_file), "metadata_sha256": sha(r5_meta_file)},
            "weights": lfs_files(UPSTREAM / "v8_pinned_tree"),
            "planner_actor_separation": "Uni-Robot-Agent planner/optional reviewer call actor_act; GR00T predicts action chunks; native Homie V2 supplies balance, legs and waist.",
            "contract": "Requires isaaclab_arena, g1_wbc_joint and Homie V2 at 50 Hz, head RGB, 31 joint observations and one coordinated assembly. It admits only the Arena shelf-to-bin task with native proximity predicate.",
            "blocker": "Original R5 admits a different task and native coordinated WBC. Frozen H07 requires two tables, release and stable tray support on MuJoCo Dex3. The required native action and environment contract has no verified same-scene binding.",
            "weights_downloaded": False, "gpu_started": False,
        },
    }


def main():
    info = {"M1": m1(), **groot()}
    write_json(BASE / "admission.json", info)
    routes = [("T03", "M1"), ("Q03", "M1"), ("H07", "V8"), ("H07", "R5")]
    rows = []
    for task, method in routes:
        freeze = ROOT / "frozen" / task / "freeze.json"
        cases = json.loads(freeze.read_text())["cases"]
        blocker = (info[method][task] if method == "M1" else info[method])["blocker"]
        rows.extend({"task": task, "case": case, "method": method, "status": "missing",
                     "planned": 1, "started": 0, "valid": 0, "success": "",
                     "freeze_sha256": sha(freeze), "private_trajectory": "",
                     "blocker": blocker, "evidence": "baselines/admission.json"}
                    for case in sorted(cases))
    with (BASE / "formal-cases.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps({"planned": len(rows), "started": 0, "valid": 0, "missing": len(rows)}))


if __name__ == "__main__":
    main()
