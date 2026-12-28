"""Kinematic and inertial model used by the balance controller."""

import xml.etree.ElementTree as ET

import mujoco
import numpy as np


def model_for_control(with_floor=False):
    root = ET.Element("mujoco", model="g1_balance")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    ET.SubElement(root, "option", timestep="0.002", gravity="0 0 -9.81",
                  integrator="implicitfast", cone="elliptic")
    world = ET.SubElement(root, "worldbody")
    if with_floor:
        ET.SubElement(world, "geom", type="plane", size="5 5 .1",
                      friction=".8 .025 .003", condim="4")

    def vec(values):
        return " ".join(str(v) for v in values)

    def body(parent, name, pos, mass, com, inertia, axis=None, limits=None,
             euler=None, armature=.012, damping=.1):
        kwargs = {} if euler is None else {"euler": vec(euler)}
        elem = ET.SubElement(parent, "body", name=name, pos=vec(pos), **kwargs)
        ET.SubElement(elem, "inertial", pos=vec(com), mass=str(mass),
                      diaginertia=vec(inertia))
        if axis is not None:
            ET.SubElement(elem, "joint", name=name, type="hinge", axis=axis,
                          range=vec(limits), armature=str(armature),
                          damping=str(damping))
        return elem

    pelvis = body(world, "pelvis", (0, 0, 0), 3.81, (0, 0, -.076),
                  (.016, .012, .014))
    ET.SubElement(pelvis, "freejoint", name="floating_base")
    for side, sign in (("left", 1), ("right", -1)):
        pitch = body(pelvis, side+"_hip_pitch", (0, sign*.064452, -.1027),
                     1.35, (.003, sign*.046, -.024), (.002, .002, .002),
                     "0 1 0", (-2.53, 2.88), armature=.025)
        roll = body(pitch, side+"_hip_roll", (0, sign*.052, -.030465),
                    1.52, (.026, 0, -.037), (.004, .004, .002),
                    "1 0 0", (-.52, 2.96) if sign==1 else (-2.96, .52),
                    euler=(0, -.1745329252, 0), armature=.025)
        yaw = body(roll, side+"_hip_yaw", (.025001, 0, -.12412),
                   1.70, (-.045, 0, -.058), (.006, .007, .003),
                   "0 0 1", (-2.76, 2.76), armature=.02)
        knee = body(yaw, side+"_knee", (-.078273, sign*.0021489, -.17734),
                    1.93, (.005, 0, -.12), (.015, .015, .002),
                    "0 1 0", (-.087, 2.88),
                    euler=(0, .1745329252, 0), armature=.026)
        ankle = body(knee, side+"_ankle_pitch", (0, -sign*.0000944, -.30001),
                     .074, (0, 0, -.008), (.00005, .00006, .00005),
                     "0 1 0", (-.87, .52), armature=.012)
        foot = body(ankle, side+"_ankle_roll", (0, 0, -.017558),
                    .61, (.026, 0, -.016), (.0007, .002, .002),
                    "1 0 0", (-.26, .26), armature=.012)
        if with_floor:
            for x in (-.05, .115):
                for y in (-.027, .027):
                    ET.SubElement(foot, "geom", type="sphere", pos=vec((x, y, -.03)),
                                  size=".005", friction=".8 .025 .003", condim="4")

    waist = body(pelvis, "waist_yaw", (0, 0, 0), .244, (-.004,0,.025),
                 (.0004,.0004,.0003), "0 0 1", (-2.62,2.62))
    waist = body(waist, "waist_roll", (-.0039635,0,.044), .09, (0,0,0),
                 (.00015,.00015,.00015), "1 0 0", (-.52,.52))
    torso = body(waist, "torso", (0,0,0), 9.2, (-.006,0,.145),
                 (.175,.135,.09), "0 1 0", (-.52,.52))
    for side, sign in (("left", 1), ("right", -1)):
        pitch = body(torso, side+"_shoulder_pitch", (.0039563, sign*.10022, .24778),
                     .72, (0, sign*.032, -.012), (.001,.001,.001),
                     "0 1 0", (-3.09, 2.67), euler=(sign*.279309, 0, 0),
                     armature=.008)
        roll = body(pitch, side+"_shoulder_roll", (0, sign*.038, -.013831),
                    .64, (0, sign*.008, -.042), (.001,.001,.0007),
                    "1 0 0", (-1.59,2.25) if sign==1 else (-2.25,1.59),
                    euler=(-sign*.27925, 0, -sign*.0002), armature=.008)
        yaw = body(roll, side+"_shoulder_yaw", (0, sign*.00624, -.1032),
                   .73, (.009, 0, -.037), (.0019,.0018,.0007),
                   "0 0 1", (-2.62,2.62), armature=.008)
        elbow = body(yaw, side+"_elbow", (.015783,0,-.080518),
                     .60, (.057, sign*.002, -.008), (.001,.002,.002),
                     "0 1 0", (-1.05,2.09), armature=.008)
        wrist = body(elbow, side+"_wrist_roll", (.100,sign*.0018879,-.01),
                     .10, (.012,0,0), (.00004,.00007,.00007),
                     "1 0 0", (-1.97,1.97), armature=.003)
        wrist = body(wrist, side+"_wrist_pitch", (.038,0,0),
                     .08, (.012,0,0), (.00004,.00007,.00007),
                     "0 1 0", (-1.61,1.61), armature=.003)
        body(wrist, side+"_wrist_yaw", (.046,0,0),
             .31, (.045,0,0), (.0002,.0007,.0007),
             "0 0 1", (-1.61,1.61), armature=.003)

    if with_floor:
        actuators = ET.SubElement(root, "actuator")
        for joint in root.iter("joint"):
            ET.SubElement(actuators, "motor", joint=joint.attrib["name"])

    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
