"""Autonomous local Go2 inspection using only its public ROS observations."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
from time import monotonic

import numpy as np
from PIL import Image
import rclpy

from go2_io import Go2IO
from navigation import Terrain
from observe import frame, lidar_points, markers, project
from policy import Go2RoughPolicy, NOMINAL
from robot_runtime import RobotContext
from task_harness import TaskHarness
from verify_report import verify_report

GRAPH = "a2a7a5a3ba44a52719f741cda8d7ceb2e44a41c9032cde921133be901ae4c41b"
WEIGHTS = "48c2e1ea4fb3cad2acc36ce2989cea9ac674c1ccd1e93544611860a673237e3e"


def heading_error(vector, rotation):
    body = rotation[:2,:2].T @ vector
    return np.arctan2(body[1],body[0])


class Inspection:
    def __init__(self, io, policy, config):
        self.io, self.policy, self.config = io, policy, config
        self.out = io.evidence
        self.terrain = Terrain()
        self.sources = dict(front=0,down=0,lidar=0)
        self.targets = {}
        self.colors = config["colors"]
        self.capture = {key:[] for key in self.colors}
        self.future, self.pending = None, None
        self.last_capture_request = 0
        self.target_key = None
        self.last_view = 0
        self.done = False
        self.last_periodic = 0
        self.events = (self.out/"events.jsonl").open("x",buffering=1)
        self.dwell = None
        self.nav_status = {}
        self.last_markers = {}
        self.best = {}
        self.waypoint = None
        self.last_plan = 0
        self.explore_yaw = None
        self.last_novel = 0
        self.phase = "awaiting_sensors"
        self.cap_name = None
        self.peak_tilt = 0.
        self.min_height = 10.
        self.level = 0.
        self.mapped_after_rise = False
        self.last_map = 0
        self.exploration = []
        self.search_started = None
        self.abort_reason = None

    def event(self, event, **kwargs):
        state = self.io.latest
        t = state["stamp_ns"]/1e9 if state else None
        self.events.write(json.dumps(dict(event=event,t=t,**kwargs))+"\n")

    def update_view(self, state, *, update_targets=True):
        loaded = state["odom"].loaded
        self.level = float(np.median(state["odom"].soles_world[loaded, 2])) if loaded.any() else state["pos"][2] - .30
        self.terrain.mark_feet(state)
        for cam, stride in (("front",4),("down",6)):
            sample = frame(self.io,cam,self.sources[cam])
            if sample is None:
                continue
            self.sources[cam] = sample[0]
            if self.mapped_after_rise:
                self.terrain.add(project(sample,stride),self.level,camera=True)
            if cam == "front":
                if update_targets:
                    detections = markers(sample,self.colors)
                    self.last_markers = detections
                    for target,item in detections.items():
                        old = self.targets.get(target)
                        item["stamp_ns"] = sample[0]
                        point = np.array(item["xyz"])
                        if old is not None and np.linalg.norm(point-np.asarray(old["xyz"])) > .75:
                            if item["depth"] > old["depth"]+.5:
                                continue
                        if old is None:
                            self.last_novel = state["stamp_ns"]
                            self.event("new_visual_candidate",target=target,view=item)
                        self.targets[target] = item
                if state["stamp_ns"] - self.last_view > 2_500_000_000:
                    self.last_view=state["stamp_ns"]
                    Image.fromarray(sample[1]).save(self.out/"latest.new",format="JPEG",quality=75)
                    (self.out/"latest.new").replace(self.out/"latest.jpg")
                    if self.config.get("save_view_history",False):
                        Image.fromarray(sample[1]).save(self.out/f"view-{sample[0]}.jpg",quality=80)
        cloud = lidar_points(self.io,self.sources["lidar"])
        if cloud is not None:
            self.sources["lidar"] = cloud[0]
            if self.mapped_after_rise:
                self.terrain.add(cloud[1],self.level)

    def capture_update(self,state):
        if self.future is None or not self.future.done():
            return
        target, source, started = self.pending
        reply = self.future.result()
        self.future, self.pending = None, None
        raw = {"success":reply.success,"message":reply.message,"request_source_ns":source,
               "request_state_ns":started,"target_id":target}
        try:
            content = json.loads(reply.message)
        except (json.JSONDecodeError,TypeError):
            content = {}
        raw["response"] = content
        path = self.out/f"capture-{target}-{started}.json"
        path.write_text(json.dumps(raw,indent=2)+"\n")
        self.event("capture_response",target=target,receipt=path.name,success=reply.success)
        cid = content.get("capture_id")
        if reply.success and cid and not any(x["capture_id"]==cid for x in self.capture[target]):
            self.capture[target].append(dict(capture_id=cid,receipt=path.name))
            self.waypoint = None
            self.explore_yaw = None

    def ask_capture(self,target,view,state):
        if self.future is not None or state["stamp_ns"]-self.last_capture_request < 550_000_000:
            return
        client = self.io.capture_clients[target]
        if not client.service_is_ready():
            return
        from std_srvs.srv import Trigger
        self.future = client.call_async(Trigger.Request())
        self.pending = target,view["stamp_ns"],state["stamp_ns"]
        self.last_capture_request = state["stamp_ns"]
        self.event("capture_request",target=target,view=view)

    def flat_route(self,state,target,desired):
        pos = state["pos"][:2]
        stamp = state["stamp_ns"]
        if stamp-self.last_plan > 620_000_000:
            self.last_plan = stamp
            self.terrain.update(self.level,anchor=pos)
            path, goal = self.terrain.route(pos,target,desired)
            self.waypoint = path[0] if path else None
            self.nav_status = dict(waypoint=None if not path else path[0].tolist(),
                                   route_goal=None if goal is None else goal.tolist(),
                                   traversable_cells=int(self.terrain.free.sum()),level=self.level,
                                   observed_surface=self.terrain.surface_level,
                                   current_clear=bool(self.terrain.clear(pos)),
                                   nearby_obstacles=self.terrain.nearby_obstacles(pos).tolist())
        return self.waypoint

    def command(self,state):
        pos, rot = state["pos"][:2], state["rot"]
        sec = state["stamp_ns"]/1e9
        remaining = [k for k in self.colors if len(self.capture[k])<self.config.get("captures_per_target",2)]
        if not remaining:
            self.done = True
            self.phase = "acquisition_complete"
            return np.zeros(3)
        visible = [k for k in remaining if k in self.targets]
        available = [k for k in visible if self.best.get(k,{}).get("retry",0) < sec]
        chosen = min(available,key=lambda k: np.linalg.norm(np.asarray(self.targets[k]["xyz"][:2])-pos)) if available else None
        if self.target_key in available:
            chosen = self.target_key
        if chosen != self.target_key:
            self.target_key = chosen
            self.waypoint, self.dwell = None, None
            if chosen is not None:
                self.best[chosen] = dict(start=sec, closest=10.,progress=sec)
                self.search_started = None
                self.event("selected_target",target=chosen)
        if chosen is None:
            self.phase="visual_search"
            return self.search(state)
        view = self.targets[chosen]
        vector = np.asarray(view["xyz"][:2])-pos
        distance=np.linalg.norm(vector)
        error=heading_error(vector,rot)
        recently_seen=state["stamp_ns"]-view["stamp_ns"]<1_250_000_000
        desired=self.config.get("standoff",.87)
        progress = self.best[chosen]
        if distance < progress["closest"]-.14:
            progress["closest"],progress["progress"] = distance,sec
        if recently_seen and view["depth"]<self.config.get("max_capture_depth",1.15) and abs(error)<.29 and distance<desired+.26:
            self.phase = "hold_for_capture"
            slow = np.linalg.norm(state["v"][:2])<.18 and np.linalg.norm(state["omega"])<.6
            if slow:
                self.dwell = sec if self.dwell is None else self.dwell
                if sec-self.dwell>.22:
                    self.ask_capture(chosen,view,state)
            else:
                self.dwell=None
            return np.zeros(3)
        self.dwell=None
        if sec-progress["progress"] > self.config.get("stall_s",16):
            self.event("target_stalled",target=chosen,distance=distance,nav=self.nav_status)
            progress["retry"] = sec+9
            self.target_key = None
            self.waypoint = None
            self.last_plan = 0
            return np.zeros(3)
        waypoint = self.flat_route(state,np.asarray(view["xyz"][:2]),desired)
        if waypoint is None:
            self.phase="observe_blocked_target"
            if abs(error)>.20 and self.rotation_clear(state):
                return np.array([0.,0.,np.sign(error)*.57])
            return np.zeros(3)
        move = waypoint-pos
        if np.linalg.norm(move)<.12:
            self.waypoint = None
        steer = heading_error(move,rot)
        self.phase="approach_observed_target"
        return self.steer(state,steer,np.linalg.norm(move))

    def rotation_clear(self,state):
        x,y = self.terrain.grid(state["pos"][:2])
        return not self.terrain.hazards[max(0,x-3):x+4,max(0,y-3):y+4].any()

    def search(self,state):
        t = state["stamp_ns"]/1e9
        pos = state["pos"][:2]
        if self.search_started is None:
            self.search_started = t
            self.exploration.append(pos.copy())
        if t-self.search_started < 21 and self.rotation_clear(state):
            return np.array([0.,0.,self.config.get("search_turn",.68)])
        if self.explore_yaw is None or np.linalg.norm(self.explore_yaw-pos)<.21:
            self.terrain.update(self.level,anchor=pos)
            candidates = self.terrain.world(np.argwhere(self.terrain.free))
            if len(candidates):
                center_distance = np.linalg.norm(candidates-pos,axis=1)
                recent = np.asarray(self.exploration[-12:])
                novelty = np.min(np.linalg.norm(candidates[:,None,:]-recent[None,:,:],axis=2),axis=1)
                score = novelty - np.abs(center_distance-1.5)
                for ix in np.argsort(score)[-100:][::-1]:
                    point = candidates[ix]
                    if self.terrain.clearance(pos,point):
                        self.explore_yaw = point
                        self.exploration.append(point.copy())
                        break
        if self.explore_yaw is None:
            return np.zeros(3)
        delta = self.explore_yaw-pos
        return self.steer(state, heading_error(delta,state["rot"]),np.linalg.norm(delta))

    def steer(self,state, angle, distance):
        turning = abs(angle)>.50
        yaw = float(np.clip(1.7*angle,-.68,.68)) if abs(angle)>.10 else 0.
        if turning:
            if self.rotation_clear(state):
                return np.array([0.,0.,yaw])
            return np.zeros(3)
        pace = self.config.get("speed",.40)
        return np.array([min(pace,max(.25,1.2*distance)),0.,yaw])

    def execute(self, ctx):
        io = self.io
        until = monotonic()+10.
        while monotonic()<until:
            io.spin()
            state = io.update()
            if state and io.enabled is False and frame(io,"front") is not None and frame(io,"down") is not None and lidar_points(io,0) is not None:
                break
        else:
            raise RuntimeError("Did not receive synchronized public sensors and disabled control")
        initial = state["q"].copy()
        start = state["stamp_ns"]
        self.update_view(state)
        io.enable()
        self.event("enable",initial_joints=initial.tolist())
        last_ns = 0
        deadline = monotonic()+self.config.get("wall_s",180)
        sim_deadline = start+self.config.get("sim_s",90)*1e9
        last_publish = monotonic()
        lost_since = None
        while monotonic()<deadline:
            io.spin(.005)
            state = io.update()
            if io.fault:
                raise RuntimeError(io.fault)
            if state is None or state["stamp_ns"] <= last_ns:
                if monotonic()-last_publish > .85:
                    raise RuntimeError("No fresh synchronized feedback")
                continue
            last_ns = state["stamp_ns"]
            elapsed=(last_ns-start)/1e9
            if last_ns>sim_deadline:
                self.abort_reason = "observation-guided mission time budget exhausted"
                break
            tilt=float(np.degrees(np.arccos(np.clip(state["rot"][2,2],-1,1))))
            self.peak_tilt = max(self.peak_tilt,tilt)
            if elapsed>3.8:
                self.min_height=min(self.min_height,float(state["pos"][2]-self.level))
            if tilt>26 or (elapsed>4 and state["pos"][2]-self.level<.13):
                raise RuntimeError(f"Instability limit: tilt={tilt:.1f}, height={state['pos'][2]-self.level:.3f}")
            if io.enabled is False and elapsed>.55:
                raise RuntimeError("Driver disabled control during execution")
            if np.count_nonzero(state["force"]>3.)<2 and elapsed>3:
                lost_since=last_ns if lost_since is None else lost_since
                if last_ns-lost_since>280_000_000:
                    raise RuntimeError("Sustained loss of multi-foot support")
            else:
                lost_since=None
            if elapsed >= 3.35 and not self.mapped_after_rise:
                self.terrain = Terrain()
                self.sources = dict(front=0,down=0,lidar=0)
                self.mapped_after_rise = True
            if last_ns - self.last_map > 200_000_000:
                self.last_map = last_ns
                self.update_view(state)
            self.capture_update(state)
            if elapsed<3.6:
                self.phase="rise"
                u=np.clip(elapsed/2.6,0,1)
                f=u*u*(3-2*u)
                target = initial*(1-f) + NOMINAL*f
                cmd=np.zeros(3)
                io.publish(target,state,kp=55.,kd=2.)
            else:
                if min(last_ns-s for s in self.sources.values())>1_800_000_000 or last_ns-max(self.sources["front"],self.sources["lidar"])>1_650_000_000:
                    self.phase="wait_for_perception"
                    cmd=np.zeros(3)
                else:
                    cmd=self.command(state)
                target=self.policy.target(state,cmd,lambda xy:self.terrain.height(xy,self.terrain.surface_level if self.terrain.free.any() else self.level))
                mix=np.clip((elapsed-3.6)/.65,0,1)
                io.publish((1-mix)*NOMINAL+mix*target,state,kp=38.,kd=.72)
            last_publish=monotonic()
            if last_ns-self.last_periodic>700_000_000:
                self.last_periodic=last_ns
                self.event("control_sample",phase=self.phase,xy=state["pos"][:2].tolist(),
                           height=float(state["pos"][2]),yaw=float(np.arctan2(state["rot"][1,0],state["rot"][0,0])),
                           command=cmd.tolist(),goal=self.target_key,velocity=state["v"].tolist(),
                           support=int(state["odom"].loaded.sum()),tilt=tilt,nav=self.nav_status,
                           markers=self.last_markers)
            if self.done and self.future is None:
                break
        self.abort_reason = self.abort_reason or (None if self.done else "local controller wall-time limit")
        return {"ok":self.done,"captures":self.capture,"reason":self.abort_reason}


def close_driver(root,out):
    path = out/"driver-stop.log"
    with path.open("w") as stream:
        ret=subprocess.run(["./stop_robot.sh"],cwd=root,stdout=stream,stderr=subprocess.STDOUT,timeout=20)
    try:
        receipt=json.loads(path.read_text())
    except json.JSONDecodeError:
        receipt={}
    return {"closed":ret.returncode==0 and receipt.get("stopped") is True,
            "evidence":[str(path)],"receipt":receipt}


def run(args):
    root=Path.cwd()
    config=json.loads(args.config.read_text())
    out=args.evidence.resolve()
    out.mkdir(parents=True,exist_ok=True)
    rclpy.init()
    io=Go2IO(root,out)
    ctx=RobotContext(out/"skill-trace",library_roots=[root/"skills"],
                     resource_roots=[root/"work/assets"],max_observation_age_s=.9)
    ctx.bind(io)
    harness=TaskHarness(out/"task.json",task_id=config["task_id"],goal=(root/"TASK.txt").read_text(),
                        evidence_roots=[out],required_stop_checks=("control_disabled","hold_confirmed","driver_closed"))
    controller=None
    failure=None
    try:
        model=ctx.artifact(GRAPH, legacy_path=root/"work/assets/policy.onnx")
        ctx.artifact(WEIGHTS, legacy_path=root/"work/assets/policy.onnx.data")
        controller=Inspection(io,Go2RoughPolicy(model),config)
        wait = monotonic()+14
        while ctx.refresh() is None or not io.snapshot()["fresh"]:
            if monotonic()>wait:
                raise TimeoutError("No source-aligned public state")
            io.spin(.01)
            io.update()
        harness.attach(ctx)
        harness.register("inspect_public_go2",controller.execute,role="act",
                         source="go2-rough-effort-locomotion + contact odometry + public RGB-D and LiDAR")
        result=harness.call("inspect_public_go2",decision_id="local-inspection",
                            rationale="Reach and acquire requested color-marked targets from fresh sensors",
                            arguments={},evidence_refs=[])
        (out/"motion.json").write_text(json.dumps(result,indent=2)+"\n")
    except BaseException as exc:
        failure=f"{type(exc).__name__}: {exc}"
    finally:
        try:
            stop=io.stop()
        except BaseException as exc:
            stop={"status":"stop_unconfirmed","error":str(exc)}
        summary=dict(captures={} if controller is None else controller.capture,
                     failure=failure, abort_reason=None if controller is None else controller.abort_reason,
                     command_count=io.steps,peak_tilt_deg=None if controller is None else controller.peak_tilt,
                     stop=stop)
        (out/"execution.json").write_text(json.dumps(summary,indent=2)+"\n")
        # Capture evidence can be decoded while control stays disabled.
        until=monotonic()+config.get("report_wait_s",0)
        while monotonic()<until and not (out/"report-ready").exists() and any(summary["captures"].values()):
            io.spin(.05)
            io.update()
        reviewed = None
        if (out/"result.json").exists():
            try:
                reviewed = verify_report(root,out,config["colors"])
            except (OSError, ValueError, KeyError, TypeError) as exc:
                reviewed = {"satisfied":False,"reason":f"{type(exc).__name__}: {exc}"}
            (out/"report-verification.json").write_text(json.dumps(reviewed,indent=2)+"\n")
        try:
            if harness.runtime is not None:
                def verify_physical():
                    tail = stop.get("samples") or []
                    stamp = tail[-1]["stamp_ns"] if tail else None
                    return dict(confirmed=bool(stop.get("stable")),epoch=io.epoch,
                                source_stamp_ns=stamp,evidence=[str(out/"stop.json")])
                def verify_goal(_, snapshot):
                    return dict(reviewed,epoch=snapshot["epoch"],source_stamp_ns=snapshot["stamp_ns"])
                report=harness.stop_session(stop=io.stop,verify_physical=verify_physical,
                    close_driver=lambda:close_driver(root,out),reason="inspection attempt ended",
                    verify_goal=verify_goal if reviewed and reviewed["satisfied"] else None)
                (out/"harness-stop.json").write_text(json.dumps(report,indent=2)+"\n")
                if report.get("checks",{}).get("driver_closed"):
                    if (harness.state.get("goal_check") or {}).get("accepted"):
                        outcome = harness.finish_task()
                        (out/"task-completion.json").write_text(json.dumps(outcome,indent=2)+"\n")
                else:
                    try:
                        ctx.close()
                    finally:
                        close_driver(root,out)
            else:
                ctx.close()
                close_driver(root,out)
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("evidence",type=Path)
    parser.add_argument("config",type=Path)
    def interrupt(signum, stack):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM,interrupt)
    run(parser.parse_args())
