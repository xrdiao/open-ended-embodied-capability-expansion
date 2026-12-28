"""Robot sensor profiles and native actuator metadata."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np

CAMERAS = {
    "universal_robots_ur5e": ("scene_overview",),
    "unitree_go2": ("front_rgbd",),
    "aloha": ("overhead_cam", "wrist_cam_left", "wrist_cam_right"),
    "franka_panda": ("scene_overview",),
    "ufactory_xarm7": ("scene_overview", "scene_oblique_left", "scene_oblique_right"),
    "anybotics_anymal_c": ("scene_overview", "scene_gauge_view", "scene_gauge_raised", "scene_gauge_close"),
}
MODEL_FILES = {
    "universal_robots_ur5e": "ur5e.xml", "unitree_go2": "go2.xml", "aloha": "aloha.xml",
}
GRIPPERS = {
    "universal_robots_ur5e": {"scene_gripper": ["scene_gripper_left", "scene_gripper_right"]},
    "unitree_go2": {},
    "aloha": {f"{side}/gripper": [f"{side}/left_finger", f"{side}/right_finger"]
              for side in ("left", "right")},
}
PANDA_GRIPPER_JOINTS = ("finger_joint1", "finger_joint2")
XARM7_GRIPPER_JOINTS = ("right_driver_joint", "left_driver_joint")
IMU_SENSORS = {"gyro": "imu_gyro", "accelerometer": "imu_accel"}


def go2_overlay(root):
    base = root.find(".//body[@name='base']")
    if base is None or base.find("site[@name='imu']") is None:
        raise ValueError("Go2 base or upstream imu site missing")
    ET.SubElement(base, "camera", name="front_rgbd", pos="0.35 0 0.105",
                  xyaxes="0 -1 0 0.309017 0 0.951057", fovy="65")
    sensor = ET.SubElement(root, "sensor")
    for kind, name in IMU_SENSORS.items():
        ET.SubElement(sensor, kind, name=name, site="imu")


def xarm7_sensor_overlay(path):
    """Add public RGB-D viewpoints without editing the frozen scene asset."""
    spec = mujoco.MjSpec.from_file(str(path))
    target = np.array([0.55, 0.0, 0.51])
    for label, eye in (("left", [-0.20, 0.92, 0.95]), ("right", [-0.20, -0.92, 0.95])):
        back = np.array(eye) - target
        back /= np.linalg.norm(back)
        right = np.cross([0.0, 0.0, 1.0], back)
        right /= np.linalg.norm(right)
        up = np.cross(back, right)
        spec.worldbody.add_camera(name=f"scene_oblique_{label}", pos=eye,
                                  xyaxes=[*right, *up], fovy=42)
    return spec.compile()


def anymal_sensor_overlay(path):
    """Mount a public second gauge view out of the quadruped's approach envelope."""
    spec = mujoco.MjSpec.from_file(str(path))
    eye = np.array([2.55, 0.0, 1.16])
    aim = np.array([2.727, 0.0, 0.81])
    back = eye-aim
    back /= np.linalg.norm(back)
    right = np.cross([0., 0., 1.], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    spec.worldbody.add_camera(name="scene_gauge_raised", pos=eye,
                              xyaxes=[*right, *up], fovy=48)
    # The public frontal survey measures a dial surface near x=2.736, center z=0.81.
    # A panel-side camera keeps the robot behind its viewing origin during inspection.
    spec.worldbody.add_camera(name="scene_gauge_close", pos=[2.705, 0., .81],
                              xyaxes=[0., -1., 0., 0., 0., 1.], fovy=153.)
    model = spec.compile()
    model.vis.map.znear = min(model.vis.map.znear, .002)
    return model


def load_live(path, robot):
    if robot == "anybotics_anymal_c":
        model = anymal_sensor_overlay(path)
    elif robot == "ufactory_xarm7":
        model = xarm7_sensor_overlay(path)
    elif robot != "unitree_go2":
        model = mujoco.MjModel.from_xml_path(str(path))
    else:
        root = ET.parse(path).getroot()
        for compiler in root.findall("compiler"):
            for attribute in ("assetdir", "meshdir", "texturedir"):
                if attribute in compiler.attrib:
                    compiler.set(attribute, str((path.parent / compiler.get(attribute)).resolve()))
        go2_overlay(root)
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    for name in CAMERAS[robot]:
        model.camera(name)
    return model


def named_joints(model):
    types = (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)
    return [(j, name) for j, kind in enumerate(model.jnt_type) if kind in types
            and (name := mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j))]


def split_gripper_spec(model, actuator, gain, bias):
    """Describe a calibrated fixed-tendon position servo in native ctrl units."""
    tendon = model.tendon(int(model.actuator_trnid[actuator.id, 0]))
    start = int(model.tendon_adr[tendon.id])
    wraps = slice(start, start + int(model.tendon_num[tendon.id]))
    joints = [model.joint(int(i)) for i in model.wrap_objid[wraps]]
    weights = model.wrap_prm[wraps].tolist()
    profiles = {
        "actuator8": (PANDA_GRIPPER_JOINTS, mujoco.mjtJoint.mjJNT_SLIDE,
                      0.04, 2000 * 0.04 / 255, 2000.0, 20.0, 70.0, "m", "N"),
        "gripper": (XARM7_GRIPPER_JOINTS, mujoco.mjtJoint.mjJNT_HINGE,
                    0.85, 0.333, 100.0, 10.0, 50.0, "rad", "N*m"),
    }
    if actuator.name not in profiles:
        raise ValueError(f"Unsupported fixed-tendon actuator: {actuator.name}")
    names, joint_type, joint_max, expected_gain, kp, kv, force, unit, effort_unit = profiles[actuator.name]
    if (tendon.name != "split"
            or not np.all(model.wrap_type[wraps] == mujoco.mjtWrap.mjWRAP_JOINT)
            or tuple(joint.name for joint in joints) != names
            or weights != [0.5, 0.5]
            or any(j.type[0] != joint_type or j.range.tolist() != [0, joint_max] for j in joints)
            or actuator.ctrlrange.tolist() != [0, 255]
            or model.actuator_biastype[actuator.id] != mujoco.mjtBias.mjBIAS_AFFINE
            or not np.allclose([gain, *bias[:3]], [expected_gain, 0, -kp, -kv], rtol=0, atol=1e-11)
            or not model.actuator_forcelimited[actuator.id] or actuator.forcerange.tolist() != [-force, force]):
        raise ValueError(f"Unexpected calibrated split transmission: {actuator.name}")
    return {
        "name": actuator.name, "joint": None, "mode": "position",
        "transmission": {"type": "fixed_tendon", "name": tendon.name,
                         "joint_coefficients": dict(zip(names, weights))},
        "command_unit": "native_ctrl_0_to_255", "position_unit": unit, "velocity_unit": f"{unit}/s",
        "effort_unit": effort_unit, "command_range": actuator.ctrlrange.tolist(),
        "actuator_force_range": actuator.forcerange.tolist(), "tendon_position_range": [0.0, joint_max],
        "command_to_position_scale": gain / -float(bias[1]), "kp": float(-bias[1]), "kv": float(-bias[2]),
    }


def actuator_specs(model):
    """Describe supported direct-drive actuators and calibrated split grippers."""
    specs = []
    for i in range(model.nu):
        actuator = model.actuator(i)
        name = actuator.name
        if (not name or not np.array_equal(model.actuator_gear[i], [1, 0, 0, 0, 0, 0])
                or model.actuator_dyntype[i] != mujoco.mjtDyn.mjDYN_NONE
                or model.actuator_gaintype[i] != mujoco.mjtGain.mjGAIN_FIXED
                or not model.actuator_ctrllimited[i]):
            raise ValueError(f"Unsupported actuator transmission or bounds: {name}")
        gain = float(model.actuator_gainprm[i, 0])
        bias = model.actuator_biasprm[i]
        transmission = model.actuator_trntype[i]
        if transmission == mujoco.mjtTrn.mjTRN_TENDON:
            specs.append(split_gripper_spec(model, actuator, gain, bias))
            continue
        if transmission != mujoco.mjtTrn.mjTRN_JOINT:
            raise ValueError(f"Unsupported actuator transmission: {name}")
        joint = model.joint(int(model.actuator_trnid[i, 0]))
        if not joint.name or joint.type[0] not in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
            raise ValueError(f"Unsupported joint for actuator {name}")
        hinge = joint.type[0] == mujoco.mjtJoint.mjJNT_HINGE
        if (model.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_AFFINE
                and gain > 0 and bias[0] == 0 and bias[1] == -gain and bias[2] <= 0):
            mode = "position"
        elif model.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_NONE and gain == 1:
            mode = "effort"
        else:
            raise ValueError(f"Unsupported actuator control law: {name}")
        specs.append({
            "name": name, "joint": joint.name, "mode": mode,
            "command_unit": ("rad" if hinge else "m") if mode == "position" else ("N*m" if hinge else "N"),
            "position_unit": "rad" if hinge else "m", "velocity_unit": "rad/s" if hinge else "m/s",
            "effort_unit": "N*m" if hinge else "N",
            "command_range": actuator.ctrlrange.tolist(),
            "actuator_force_range": actuator.forcerange.tolist() if model.actuator_forcelimited[i] else None,
            "joint_actuator_force_range": model.jnt_actfrcrange[joint.id].tolist() if model.jnt_actfrclimited[joint.id] else None,
            "joint_range": joint.range.tolist() if joint.limited[0] else None,
            "kp": gain if mode == "position" else None,
            "kv": float(-bias[2]) if mode == "position" else None,
        })
    if not specs or len({spec["mode"] for spec in specs}) != 1:
        raise ValueError("Expected one native command mode across all actuators")
    return specs
