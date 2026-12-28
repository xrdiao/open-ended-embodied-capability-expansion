"""Compose Go2 inspection using source-aligned public onboard odometry."""
from argparse import ArgumentParser
import json
from pathlib import Path
import signal
import subprocess
from time import monotonic
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation

from go2_io import AXIS_MAJOR, Go2IO, actuator_feedback, named, xyz
from mission import GRAPH, WEIGHTS, heading_error
from observe import frame, lidar_points
from policy import Go2RoughPolicy, HIGH, LEGS, LOW, NOMINAL
from robot_runtime import RobotContext
from support_sweep import build_footprint, sweep_rejection
from task_harness import TaskHarness
from tiered_terrain import TieredTerrain
from view_inspection import ViewInspection


TASK = "inspection_v2_001"
COLORS = {"P1": "green", "P2": "blue", "P3": "purple"}
MOTION = "go2-observed-gauge-viewpoint"
BRIDGE_GAP = "go2-goal-navigation-gait-bridge"


class PublicOdometryIO(Go2IO):
    """Pair public odometry with actuator, joint and foot data by source stamp."""

    def __init__(self, workspace, evidence):
        super().__init__(workspace, evidence, state_queue_depth=25, sensor_queue_depth=20)
        self.create_subscription(Odometry, "/base/odometry_estimate",
                                 lambda msg: self._sample("odom", msg), qos_profile_sensor_data)

    def update(self):
        sources = ("joint", "act", "feet", "odom")
        epochs = set.intersection(*(set(self.sensors[key]) for key in sources))
        last = self.latest["stamp_ns"] if self.latest else 0
        for ns in sorted(t for t in epochs if t > last):
            joint, act, feet, odom = (self.sensors[key][ns] for key in sources)
            if odom.header.frame_id != "odom_estimate" or odom.child_frame_id != "base_link":
                raise ValueError("Unexpected frames in the public odometry estimate")
            q = named(joint, self.joint_names, "position")
            dq = named(joint, self.joint_names, "velocity")
            force = named(feet, LEGS, "effort")
            p = odom.pose.pose
            orientation = p.orientation
            rot = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w]).as_matrix()
            pos = xyz(p.position)
            v = xyz(odom.twist.twist.linear)
            omega = xyz(odom.twist.twist.angular)
            layout = actuator_feedback(act)
            feedback = np.array([layout[name]["command"] for name in AXIS_MAJOR])
            if not np.isfinite(np.r_[q, dq, force, pos, v, omega, feedback]).all():
                raise ValueError("Non-finite public feedback")
            loaded = force > np.where(self.latest["odom"].loaded if self.latest else False, 3., 6.)
            soles = self.kin.feet_body(q) @ rot.T + pos
            soles[:, 2] -= self.kin.radii_m
            support = SimpleNamespace(loaded=loaded, soles_world=soles)
            self.latest = dict(stamp_ns=ns, epoch=self.epoch, q=q, dq=dq, force=force,
                               command_feedback=feedback, pos=pos, rot=rot, v=v,
                               omega=omega, odom=support)
            self.arrived = monotonic()
            self.pose_history[ns] = (pos, rot)
            while len(self.pose_history) > 200:
                self.pose_history.pop(next(iter(self.pose_history)))
        return self.latest


class GuardedInspection(ViewInspection):
    def __init__(self, io, policy, config):
        super().__init__(io, policy, config)
        self.footprint = None
        self.rejection = None
        self.origin = None
        self.heading = None
        self.travel = 0.
        self.turn = 0.
        self.steady_since = None
        self.course_latched = False
        self.course = config["course"]
        self.last_tracking_turn = False
        self.recovery_since = None
        self.first_target = config.get("first_target")
        self.preference_applied = False

    def update_view(self, state, **kwargs):
        last_map = self.last_terrain_update
        super().update_view(state, **kwargs)
        if self.last_terrain_update != last_map and isinstance(self.terrain, TieredTerrain):
            self.footprint = build_footprint(self.terrain)

    def practice_command(self, state):
        stamp = state["stamp_ns"]
        yaw = np.arctan2(state["rot"][1, 0], state["rot"][0, 0])
        if self.origin is None:
            self.origin = state["pos"][:2].copy()
            self.heading = yaw
            self.event("course_start", course=self.course)
        shift = np.linalg.norm(state["pos"][:2] - self.origin)
        angle = abs(np.arctan2(np.sin(yaw-self.heading), np.cos(yaw-self.heading)))
        self.travel = max(self.travel, float(shift))
        self.turn = max(self.turn, float(angle))
        quiet = (np.linalg.norm(state["v"][:2]) < .09 and np.linalg.norm(state["omega"]) < .33
                 and state["odom"].loaded.sum() >= 3)
        self.course_latched |= self.course == "stance" or (shift >= .60 and angle >= .62)
        if self.course_latched:
            reached = self.course == "stance" or (shift >= .60 and angle >= .38)
            self.phase = "course_dwell"
            if not quiet:
                self.steady_since = None
            elif self.steady_since is None:
                self.steady_since = stamp
            elif stamp-self.steady_since >= 650_000_000 and reached:
                self.done = True
                self.event("course_arrival", displacement_m=float(shift), yaw_change_rad=float(angle),
                           supporting_feet=int(state["odom"].loaded.sum()))
            return np.zeros(3)
        if self.travel < .68:
            self.phase = "course_translate"
            return np.array([.28, 0., 0.])
        self.phase = "course_turn"
        return np.array([0., 0., .55])

    def track(self, state, delta, desired_heading):
        distance = np.linalg.norm(delta)
        if distance < .12:
            return np.zeros(3)
        rotation = state["rot"]
        angle = heading_error(delta, rotation)
        turn = abs(angle) > (.25 if self.last_tracking_turn else .52)
        self.last_tracking_turn = turn
        if turn:
            if not self.rotation_clear(state):
                return np.zeros(3)
            return np.array([0., 0., np.copysign(.55, angle)])
        lateral = np.clip((rotation[:2, :2].T @ delta)[1]*.32, -.065, .065)
        speed = min(.30, max(.225, .32*distance))
        return np.array([speed, lateral, np.clip(1.13*angle, -.23, .23)])

    def command(self, state):
        if not self.course and not self.preference_applied and self.first_target in self.targets:
            self.target_key = self.first_target
            self.preference_applied = True
            self.event("selected_target", target=self.target_key, reason="alternate first observed approach")
        requested = self.practice_command(state) if self.course else super().command(state)
        stamp = state["stamp_ns"]
        if self.phase == "recover_balance":
            if self.recovery_since is None:
                self.recovery_since = stamp
            elif stamp-self.recovery_since > 3_000_000_000:
                self.abort_reason = "body did not regain quiet supported balance"
                self.done = True
        else:
            self.recovery_since = None
        if not np.any(requested):
            return requested
        fresh = [self.sources[key] and 0 <= stamp-self.sources[key] <= 1_300_000_000
                 for key in ("front", "down", "lidar")]
        tilt = np.degrees(np.arccos(np.clip(state["rot"][2, 2], -1., 1.)))
        reason = None
        if tilt > 12. or state["odom"].loaded.sum() < 2:
            reason = "insufficient_current_stability"
        elif not (fresh[2] and (fresh[0] or fresh[1])) or stamp-self.last_terrain_update > 1_300_000_000:
            reason = "range_sources_stale"
        else:
            requested = np.clip(requested, [-.25, -.24, -.55], [.32, .24, .55])
            reason = sweep_rejection(self.terrain, self.footprint, state, requested, self.level, max_step=.085)
            if reason is None:
                # Compare prospective feet on the same observed elevation patch.
                rotation = state["rot"][:2, :2]
                feet = state["odom"].soles_world[:, :2] + rotation @ (requested[:2]*.55)
                height = self.terrain.height(feet, self.level)
                if np.ptp(height) > .105:
                    reason = "cross_support_height_span"
        if reason != self.rejection:
            self.event("motion_screen", rejection=reason, requested=requested.tolist())
        self.rejection = reason
        return np.zeros(3) if reason else requested

    def execute(self, ctx):
        result = super().execute(ctx)
        if self.abort_reason:
            result.update(ok=False, reason=self.abort_reason)
        return result

    def lower_before_release(self, state, resting_joints):
        if state["odom"].loaded.sum() != 4 or np.linalg.norm(state["v"][:2]) > .09:
            self.event("lower_before_release_skipped", reason="no quiet four-foot stance")
            return
        kin = self.io.kin
        start = state["stamp_ns"]
        last = start
        center = state["pos"].copy()
        yaw = np.arctan2(state["rot"][1, 0], state["rot"][0, 0])
        yaw_only = Rotation.from_euler("z", yaw).as_matrix()
        anchors = kin.feet_body(state["q"]) @ state["rot"].T + center
        level = np.median(anchors[:, 2]-kin.radii_m)
        rest = np.median(kin.radii_m-kin.feet_body(resting_joints)[:, 2])
        release_height = level + float(np.clip(rest, .09, .14))
        q = np.clip(state["q"].copy(), LOW, HIGH)
        kp, kd = 48., 1.85
        support_effort = state["command_feedback"].copy()
        basis = np.eye(len(q))*.0005
        deadline = monotonic()+19.
        while monotonic() < deadline:
            self.io.spin(.004)
            sample = self.io.update()
            if self.io.fault or self.io.enabled is not True:
                break
            if not sample or sample["stamp_ns"] <= last:
                continue
            last = sample["stamp_ns"]
            elapsed = (last-start)/1e9
            if (sample["rot"][2, 2] < .972 or sample["odom"].loaded.sum() < 2
                    or np.linalg.norm(sample["pos"][:2]-center[:2]) > .105):
                break
            u = float(np.clip(elapsed/4.2, 0., 1.))
            pose = center.copy()
            pose[2] += u*u*(3.-2.*u)*(release_height-center[2])
            foot_targets = ((anchors-pose) @ yaw_only).ravel()
            feet = kin.feet_body(q).ravel()
            jac = np.column_stack([(kin.feet_body(q+dq).ravel()-feet)/.0005 for dq in basis])
            error = foot_targets-feet
            delta = np.linalg.solve(jac.T@jac + .0005*np.eye(len(q)), jac.T@error)
            q = np.clip(q+np.clip(delta, -.045, .045), LOW, HIGH)
            hold = (1.-u*.52)*support_effort
            self.io.publish(q + hold/kp, sample, kp=kp, kd=kd)
            if elapsed >= 4.85:
                self.event("lower_before_release", loaded=int(sample["odom"].loaded.sum()),
                           height_m=float(sample["pos"][2]-level))
                return
        self.event("lower_before_release_interrupted")

    def centered_capture(self, state, key, view):
        x0, y0, x1, y1 = view["box"]
        if (min(x1-x0, y1-y0) < 23 or min(x0, y0, 640-x1, 360-y1) < 12
                or state["odom"].loaded.sum() < 3):
            self.dwell = None
            return None
        return super().centered_capture(state, key, view)


def write_json(path, data):
    partial = path.with_suffix(".tmp")
    partial.write_text(json.dumps(data, indent=2) + "\n")
    partial.replace(path)


def close_driver(root, out, practice):
    name = "practice_stop.sh" if practice else "stop_robot.sh"
    path = out/"driver-stop.log"
    with path.open("a") as log:
        reply = subprocess.run(["./"+name], cwd=root, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True, timeout=18, check=False)
        log.write(reply.stdout)
    try:
        receipt = json.loads(reply.stdout)
    except json.JSONDecodeError:
        receipt = {}
    return dict(closed=reply.returncode == 0 and receipt.get("stopped") is True,
                receipt=receipt, evidence=[str(path)])


def await_observation(io):
    deadline = monotonic()+18.
    while monotonic() < deadline:
        io.spin(.01)
        state = io.update()
        if (state and io.snapshot()["fresh"] and io.enabled is False
                and 0 <= io.clock-state["stamp_ns"] < 140_000_000 and frame(io, "front") is not None
                and frame(io, "down") is not None and lidar_points(io, 0) is not None):
            return
    raise TimeoutError("No source-paired public camera, range and onboard state while disabled")


def course_record(harness, out, controller, outcome, stop, course, failure):
    success = bool(outcome and outcome.get("ok") and stop.get("stable") and stop.get("zero_effort_confirmed"))
    result = dict(course=course, reached=success, failure=failure,
                  displacement_m=controller.travel if controller else None,
                  yaw_change_rad=controller.turn if controller else None,
                  final_screen=controller.rejection if controller else None,
                  commands=controller.io.steps if controller else 0, stop=stop)
    evidence = out/"course.json"
    write_json(evidence, result)
    if success:
        harness.record_motion_practice(course, "reached", evidence_refs=[evidence], skill=MOTION)
        return
    reason = dict(classification="composition_failure", generalizable=True,
                  hypothesis="Fresh supported stance and observed clearance may not persist through velocity-gait transitions.",
                  capability_class="go2_gait_navigation", description="Maintain and verify supported arrival while following observed onboard terrain.",
                  attempted=[dict(approach=f"Public odometry effort-gait {course} course with local sweep",
                                  source="Public Go2 ROS practice and fixed Isaac Lab Go2 rough checkpoint",
                                  result=failure or (outcome or {}).get("reason") or str(result["final_screen"]))],
                  status="open", closed_by=None)
    harness.gap(BRIDGE_GAP, reason, evidence_refs=[evidence])
    harness.record_motion_practice(course, "protected" if failure else "blocked",
                                   evidence_refs=[evidence], skill=MOTION, gap=BRIDGE_GAP)


def run(args):
    root = Path.cwd()
    out = args.evidence.resolve()
    out.mkdir(parents=True, exist_ok=True)
    harness = TaskHarness(root/"work/inspection-task.json", task_id=TASK,
                          goal=(root/"TASK.txt").read_text(), evidence_roots=[root/"work", root/"evidence"],
                          required_stop_checks=("control_disabled", "hold_confirmed", "driver_closed"))
    controller = io = None
    outcome = failure = None
    stop = {}
    rclpy.init()
    try:
        io = PublicOdometryIO(root, out)
        with RobotContext(out/"skill-trace", library_roots=[root/"skills"],
                          resource_roots=[root/"work/assets"]) as ctx:
            ctx.bind(io)
            await_observation(io)
            harness.attach(ctx)
            if args.course:
                harness.request_capability("Go2 supported viewpoint transition on observed terrain")
            else:
                write_json(out/"readiness.json", harness.require_formal_motion([MOTION]))
            model = ctx.resource(root/"work/assets/policy.onnx", GRAPH)
            ctx.resource(root/"work/assets/policy.onnx.data", WEIGHTS)
            controller = GuardedInspection(io, Go2RoughPolicy(model), dict(
                colors=COLORS, course=args.course, sim_s=args.seconds, wall_s=args.wall,
                first_target=args.first_target,
                captures_per_target=1, standoff=.96, save_view_history=not args.course))
            harness.register("inspect_public_go2", controller.execute, role="act",
                             source="go2-onboard-gauge-inspection + go2-rough-effort-locomotion + public odometry")
            try:
                # Registry and ONNX preparation can outlive the prior state sample.
                # Resynchronize again before the runtime motion gate.
                await_observation(io)
                outcome = harness.call("inspect_public_go2", decision_id=out.name,
                                       rationale=args.course or "Observe and acquire readable instrument viewpoints",
                                       arguments={}, evidence_refs=[])
            except BaseException as exc:
                failure = f"{type(exc).__name__}: {exc}"
            def stop_and_record():
                nonlocal stop
                stop = io.stop()
                if args.course:
                    course_record(harness, out, controller, outcome, stop, args.course, failure)
                return stop
            harness.stop_session(stop=stop_and_record,
                verify_physical=lambda: dict(confirmed=stop["stable"], epoch=io.epoch,
                    source_stamp_ns=stop["samples"][-1]["stamp_ns"] if stop["samples"] else None,
                    evidence=[str(out/"stop.json")]),
                close_driver=lambda: close_driver(root, out, args.course),
                reason="Inspection session ended")
    except BaseException as exc:
        failure = f"{type(exc).__name__}: {exc}"
    finally:
        if io is not None and not stop:
            try:
                stop = io.stop()
            except Exception as exc:
                stop = {"error": f"{type(exc).__name__}: {exc}"}
        closed = close_driver(root, out, args.course) if not (out/"driver-stop.log").exists() else None
        if rclpy.ok():
            rclpy.shutdown()
        summary = dict(failure=failure, outcome=outcome, stop=stop, fallback_close=closed,
                       captures=controller.capture if controller else {}, commands=io.steps if io else 0,
                       peak_tilt_deg=controller.peak_tilt if controller else None,
                       abort_reason=controller.abort_reason if controller else None)
        write_json(out/"execution.json", summary)
        print(json.dumps({k: v for k, v in summary.items() if k != "stop"}), flush=True)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("--course", choices=["stance", "translation-turn"])
    parser.add_argument("--first-target", choices=COLORS)
    parser.add_argument("--seconds", type=float, default=100.)
    parser.add_argument("--wall", type=float, default=280.)
    def interrupt(signum, stack):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM, interrupt)
    run(parser.parse_args())
