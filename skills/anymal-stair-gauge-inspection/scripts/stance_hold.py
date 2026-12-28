"""Check four-foot support using public model kinematics and a public terrain map."""
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from public_quadruped import JOINTS


class Support:
    def __init__(self, public_model, terrain):
        robot_xml = Path(public_model).with_name("anymal_c.xml")
        tree = ET.parse(robot_xml)
        root = tree.getroot()
        root.remove(root.find("asset"))
        for parent in root.iter():
            for geom in list(parent.findall("geom")):
                if "mesh" in geom.attrib:
                    parent.remove(geom)
                else:
                    geom.attrib.pop("material", None)
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.data = mujoco.MjData(self.model)
        self.terrain = terrain
        self.base = self.model.body("base").id
        free = next(j for j in range(self.model.njnt) if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
        self.root = int(self.model.jnt_qposadr[free])
        self.joints = [int(self.model.joint(name).qposadr[0]) for name in JOINTS]
        self.feet = []
        for leg in ("LF", "RF", "LH", "RH"):
            foot_body = self.model.body(f"{leg}_SHANK").id
            spheres = np.flatnonzero((self.model.geom_bodyid == foot_body) &
                                     (self.model.geom_type == mujoco.mjtGeom.mjGEOM_SPHERE))
            if len(spheres) != 1:
                raise ValueError(f"Expected one sphere foot on {leg}")
            self.feet.append(int(spheres[0]))

    def geometry(self, state):
        pos = state["pos"]
        quat = Rotation.from_matrix(state["rot"]).as_quat(scalar_first=True)
        self.data.qpos[self.root:self.root + 7] = np.r_[pos, quat]
        self.data.qpos[self.joints] = state["q"]
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        feet = self.data.geom_xpos[self.feet].copy()
        clearance = feet[:, 2] - self.model.geom_size[self.feet, 0] - self.terrain.height(feet[:, :2])
        edges = ConvexHull(feet[:, :2]).equations
        com = self.data.subtree_com[self.base]
        margin = float(np.min(-(edges[:, :2] @ com[:2] + edges[:, 2])))
        return clearance, margin

    def candidate(self, state):
        if (np.linalg.norm(state["pos"][:2] - self.terrain.goal[:2]) >= .075 or
                np.linalg.norm(state["v"]) >= .10 or np.linalg.norm(state["omega"]) >= .24 or
                np.max(np.abs(state["dq"])) >= 1.7 or state["rot"][2, 2] < .97):
            return None
        clearance, margin = self.geometry(state)
        if np.max(np.abs(clearance)) > .024 or margin < .065:
            return None
        return {"foot_clearances_m": clearance.tolist(), "com_support_margin_m": margin}



def level_feet(support, state):
    clearance, _ = support.geometry(state)
    lower_reference = float(np.mean(np.sort(clearance)[:2]))
    corrections = np.zeros(len(JOINTS))
    for leg, foot, z in zip(("LF", "RF", "LH", "RH"), support.feet, clearance):
        delta_z = np.clip(lower_reference - z, -.045, 0.)
        jac = np.zeros((3, support.model.nv))
        mujoco.mj_jacGeom(support.model, support.data, jac, None, foot)
        indices = [i for i, name in enumerate(JOINTS) if name.startswith(leg + "_")]
        dof_ids = [int(support.model.joint(JOINTS[i]).dofadr[0]) for i in indices]
        leg_jac = jac[:, dof_ids]
        delta_joint = leg_jac.T @ np.linalg.solve(leg_jac @ leg_jac.T + .0016*np.eye(3),
                                                 np.array([0., 0., delta_z]))
        corrections[indices] = np.clip(delta_joint, -.20, .20)
    return corrections


class StandHandoff:
    def __init__(self, policy, support, robot, event):
        self.policy = policy
        self.support = support
        self.robot = robot
        self.event = event
        self.anchor = None
        self.since = None
        self.start_target = None

    def target(self, state, command):
        if self.anchor is not None and (np.linalg.norm(command) > .01 or state["rot"][2,2] < .91):
            self.event("support_hold_released", stamp=state["stamp"], pose=state["pos"])
            self.anchor = None
        if self.anchor is None and self.robot.last_position is not None and not np.any(command):
            details = self.support.candidate(state)
            if details:
                correction = level_feet(self.support, state)
                self.start_target = self.robot.last_position.copy()
                self.anchor = self.start_target + correction
                self.since = state["stamp"]
                self.event("support_hold_handoff", stamp=self.since, pose=state["pos"],
                           stance_joint_delta=correction, **details)
        if self.anchor is None:
            return self.policy.target(state, command)
        blend = np.clip((state["stamp"]-self.since)/250_000_000.,0.,1.)
        return ((1.-blend)*self.start_target + blend*self.anchor - .024*state["dq"])
