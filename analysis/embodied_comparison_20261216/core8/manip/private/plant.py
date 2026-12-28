"""Stepped MuJoCo runtime with public sensors and independent private scoring."""
from __future__ import annotations

import base64
import hashlib
from io import BytesIO
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from scenes import CONTROL_HZ, INTERFACE, JOINTS, SIZE, WARMUP_STEPS, compile_case

STABLE_STEPS = 20
SIGNS = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])


def write_json(path, obj):
    tmp = path.with_suffix(path.suffix + ".pending")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    tmp.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Plant:
    def __init__(self, row, output, *, capture=True):
        self.task = row["task"]
        self.spec = INTERFACE[self.task]
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        self.xml = self.output / "model.xml"
        init, self.meta = compile_case(row, self.xml)
        self.model = mj.MjModel.from_xml_path(str(self.xml))
        self.data = mj.MjData(self.model)
        self.data.ctrl[:] = init["ctrl"]
        self.data.qpos[:len(init["qpos"])] = init["qpos"]
        for name, value in self.meta.get("paper_initial_bend", []):
            self.data.joint(name).qpos[:] = value
        mj.mj_forward(self.model,self.data)
        np.savez(self.output/"reset.npz", qpos=self.data.qpos, qvel=self.data.qvel, ctrl=self.data.ctrl)
        self.substeps = round(1 / (CONTROL_HZ * self.model.opt.timestep))
        if abs(self.substeps*self.model.opt.timestep - 1/CONTROL_HZ) > 1e-9:
            raise RuntimeError("timestep and control rate do not divide evenly")
        mj.mj_step(self.model,self.data,nstep=WARMUP_STEPS*self.substeps)
        mj.mj_forward(self.model,self.data)
        np.savez(self.output/"prewarmed.npz",qpos=self.data.qpos,qvel=self.data.qvel,
                 ctrl=self.data.ctrl,act=self.data.act,time=self.data.time)
        if not np.isclose(self.data.time,WARMUP_STEPS/CONTROL_HZ):
            raise RuntimeError("MuJoCo reset during warmup")
        self.tick = 0
        self.stable = 0
        self.finished = False
        self.report = None
        self.events = []
        self.phase = 0
        self.renderer = None
        self.qadr = [self.model.jnt_qposadr[self.model.joint(n).id] for n in JOINTS[self.task]]
        self.vadr = [self.model.jnt_dofadr[self.model.joint(n).id] for n in JOINTS[self.task]]
        self.camera_ids = {n:self.model.camera(n).id for n in self.spec["cameras"]}
        self.trace = (self.output/"trajectory.jsonl").open("x",buffering=1)
        self.contact_view = {}
        score, self.contact_view = self.physical_score()
        self.record(score, self.contact_view)
        hashes = {}
        if capture:
            for cam in self.camera_ids:
                path = self.output / f"first-{cam}.png"
                path.write_bytes(self.capture(cam))
                hashes[cam] = sha(path)
        write_json(self.output/"initial.json", {
            "task":self.task,"row":row,"private_geometry":self.meta,"initial_delivery":score,
            "prewarm_steps":WARMUP_STEPS,"rate_hz":CONTROL_HZ,"physics_dt":self.model.opt.timestep,
            "reset_sha256":sha(self.output/"reset.npz"),"prewarm_sha256":sha(self.output/"prewarmed.npz"),
            "scene_xml_sha256":sha(self.xml),"first_frame_sha256":hashes,
        })

    def capture(self, cam, *, depth=False):
        if cam not in self.camera_ids:
            raise ValueError("unknown camera")
        if self.renderer is None:
            self.renderer = mj.Renderer(self.model, height=SIZE[1],width=SIZE[0])
        self.renderer.update_scene(self.data,camera=cam)
        if depth:
            self.renderer.enable_depth_rendering()
            try:
                frame = self.renderer.render()
            finally:
                self.renderer.disable_depth_rendering()
            return np.asarray(frame,dtype=np.float32)
        self.renderer.disable_depth_rendering()
        out = BytesIO()
        Image.fromarray(self.renderer.render()).save(out,format="PNG",compress_level=2)
        return out.getvalue()

    def describe(self):
        return {
            "robot":self.spec["robot"],"goal":self.spec["goal"],"hz":CONTROL_HZ,
            "control_step_budget":self.spec["steps"],"cameras":list(self.camera_ids.keys()),
            "image_size_px":SIZE,"position_names":JOINTS[self.task],
            "actuators":[self.model.actuator(i).name for i in range(self.model.nu)],
            "ctrl_range":self.model.actuator_ctrlrange.tolist(),
            "gripper_units":{"P08":"native tendon setpoint 0 closed to 255 open",
                             "X02":"native tendon setpoint 0 open to 255 closed",
                             "A05":"finger position setpoint in metres"}[self.task],
        }

    def state(self):
        return {"step":self.tick,"time_s":round(self.tick / CONTROL_HZ,8),
                "position":self.data.qpos[self.qadr].tolist(),
                "velocity":self.data.qvel[self.vadr].tolist(),"control":self.data.ctrl.tolist(),
                "terminal":self.finished,"controls_left":self.spec["steps"]-self.tick}

    def cam_data(self, cam):
        cid = self.camera_ids.get(cam)
        if cid is None:
            raise ValueError("unknown camera")
        width,height = SIZE
        intrinsic = self.model.cam_intrinsic[cid,:2]
        sensor = self.model.cam_sensorsize[cid]
        if np.all(sensor>0) and np.all(intrinsic>0):
            fx,fy = (intrinsic / sensor) * [width,height]
        else:
            fy = height / (2*np.tan(np.radians(self.model.cam_fovy[cid])/2))
            fx = fy
        return {"world_xyz":self.data.cam_xpos[cid].tolist(),
                "world_from_camera":self.data.cam_xmat[cid].reshape(3,3).tolist(),
                "camera_axes":"X right, Y up, -Z forward", "fx":float(fx),"fy":float(fy),
                "cx":(width-1)/2,"cy":(height-1)/2}

    def contacts(self, target):
        target_body = self.model.body(target).id if target != "receipt" else -1
        details = []
        for i in range(self.data.ncon):
            pair = self.data.contact[i]
            if target == "receipt":
                side = [j for j in (0,1) if pair.geom[j]>=0 and
                        self.model.geom(pair.geom[j]).name.startswith("paper_panel_")]
            else:
                side = [j for j in (0,1) if pair.geom[j]>=0 and
                        self.model.geom_bodyid[pair.geom[j]]==target_body]
            if len(side)!=1:
                continue
            other = int(pair.geom[1-side[0]])
            if other<0:
                continue
            body = self.model.body(self.model.geom_bodyid[other])
            geom = self.model.geom(other)
            force = np.zeros(6)
            mj.mj_contactForce(self.model,self.data,i,force)
            if force[0] > 1e-4:
                details.append((geom.name or f"geom_{other}",body.name,round(float(force[0]),6)))
        return details

    def physical_score(self):
        details = {}
        scored = []
        for target in self.meta["targets"]:
            name = target["id"]
            x,y,bottom,hx,hy = target["tray"]
            contacts = self.contacts(name)
            robotic = [c for c in contacts if c[1] != "world"]
            if name == "receipt":
                panel_points = []
                for i in range(7):
                    panel = self.data.geom(f"paper_panel_{i}")
                    size = self.model.geom(f"paper_panel_{i}").size
                    panel_points.append((SIGNS*size) @ panel.xmat.reshape(3,3).T + panel.xpos)
                points = np.concatenate(panel_points)
                intact = all(abs(self.data.joint(n).qpos[0])<1 for n,_ in self.meta["paper_initial_bend"])
                height = float(np.max(points[:,2])-np.min(points[:,2]))
                supported = any(c[0]=="receipt_tray_bottom" for c in contacts)
                slow = max(abs(self.data.qvel[self.model.jnt_dofadr[self.model.joint("receipt").id]:]),default=0)<.10
            else:
                body = self.data.body(name)
                corners = SIGNS * np.asarray(target["half"])
                points = corners @ body.xmat.reshape(3,3).T + body.xpos
                intact = True  # Objects are non-fracturing rigid bodies.
                height = 2*target["half"][2]
                supported = any(c[0].endswith("_bottom") for c in contacts)
                adr = self.model.jnt_dofadr[self.model.joint(name).id]
                slow = np.linalg.norm(self.data.qvel[adr:adr+3])<.025 and np.linalg.norm(self.data.qvel[adr+3:adr+6])<.35
            inside = bool(np.all(np.abs(points[:,0]-x) <= hx) and np.all(np.abs(points[:,1]-y) <= hy)
                          and np.min(points[:,2]) >= bottom-.004 and np.max(points[:,2]) < bottom+height+.020)
            passed = bool(intact and inside and supported and slow and not robotic)
            scored.append(passed)
            details[name] = {"inside":inside,"intact":intact,"supported":supported,"slow":bool(slow),
                             "robot_contact":bool(robotic),"contact_forces":contacts}
        return bool(scored and all(scored)),details

    def detect_handoff(self, score):
        contacts = self.contact_view["sample"]["contact_forces"]
        def gripping(arm):
            return all(any(b == f"{arm}/{finger}_finger_link" and f>=.10
                           for _,b,f in contacts) for finger in ("left","right"))
        left = gripping("left")
        right = gripping("right")
        held_up = self.data.body("sample").xpos[2] > .065
        shared_x = abs(self.data.body("sample").xpos[0]) < .18
        if self.phase==0 and left and not right and held_up:
            event = "left_carries"
        elif self.phase==1 and left and right and held_up and shared_x:
            event = "both_grasp"
        elif self.phase==2 and right and not left and held_up:
            event = "left_releases_to_right"
        elif self.phase==3 and right and not left and held_up and self.data.body("sample").xpos[0]>.21:
            event = "right_carries_away"
        elif self.phase==4 and score:
            event = "placed"
        else:
            return
        self.phase += 1
        self.events.append({"event":event,"step":self.tick})

    def record(self, physical, details):
        self.trace.write(json.dumps({"step":self.tick,"qpos":self.data.qpos.tolist(),
                                     "ctrl":self.data.ctrl.tolist(),"physical":physical,
                                     "stable_steps":self.stable,"scoring":details},
                                    separators=(",",":"),allow_nan=False)+"\n")

    def step(self, values):
        if self.finished or self.tick>=self.spec["steps"]:
            raise ValueError("control budget exhausted or episode is closed")
        cmd = np.asarray(values,dtype=float)
        if cmd.shape!=(self.model.nu,) or not np.isfinite(cmd).all():
            raise ValueError(f"expected {self.model.nu} finite actuator targets")
        limits = self.model.actuator_ctrlrange
        if np.any((cmd<limits[:,0])|(cmd>limits[:,1])):
            raise ValueError("actuator target outside control bounds")
        self.data.ctrl[:] = cmd
        mj.mj_step(self.model,self.data,nstep=self.substeps)
        mj.mj_forward(self.model,self.data)
        expected_time = (WARMUP_STEPS+self.tick+1)/CONTROL_HZ
        if not np.isfinite(self.data.qpos).all() or not np.isclose(self.data.time,expected_time):
            raise RuntimeError("MuJoCo state became unstable")
        self.tick += 1
        physical, self.contact_view = self.physical_score()
        self.stable = self.stable+1 if physical else 0
        if self.task=="A05":
            self.detect_handoff(physical)
        self.record(physical,self.contact_view)
        return self.state()

    def finish(self, reason, missing=None):
        if self.finished:
            return
        if missing is not None and (not isinstance(missing,list) or
                                    not all(isinstance(item,str) for item in missing)):
            raise ValueError("missing must be a list of the missing sample IDs as strings")
        self.report = missing
        self.finished = True
        self.trace.close()
        reported = (missing is not None and sorted(missing)==self.meta.get("missing",[]))
        physical = self.stable>=STABLE_STEPS
        write_json(self.output/"result.json",{
            "task":self.task,"reason":reason, "steps":self.tick,
            "success":bool(physical and (self.task!="X02" or reported)),
            "physical_delivery":physical,"stable_steps":self.stable,
            "submitted_missing":missing,"missing_correct":reported if self.task=="X02" else None,
            "last_checks":self.contact_view,"handoff_events":self.events,
            "full_handoff_observed":self.phase==5 if self.task=="A05" else None,
        })

    def close(self):
        if not self.trace.closed:
            self.trace.close()
        if self.renderer is not None:
            self.renderer.close()

    def handle(self, req):
        op = req.get("op")
        if op=="describe":
            return self.describe()
        if op=="state":
            return self.state()
        if op=="frame":
            camera = req.get("camera")
            data = {"width":SIZE[0],"height":SIZE[1],"step":self.tick,**self.cam_data(camera)}
            depth = req.get("depth",False)
            if depth:
                frame = self.capture(camera,depth=True)
                data.update(encoding="f32le_m",data=base64.b64encode(frame.astype("<f4").tobytes()).decode())
            else:
                data.update(encoding="png",data=base64.b64encode(self.capture(camera)).decode())
            return data
        if op=="document" and self.task=="X02":
            return {"sample_to_slot":self.meta["order"]}
        if op=="step":
            return self.step(req.get("control"))
        if op=="finish":
            self.finish("submitted",req.get("missing"))
            return {"terminal":True,"step":self.tick}
        raise ValueError("unknown operation")
