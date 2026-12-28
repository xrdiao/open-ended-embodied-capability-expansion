"""Persistent task lifecycle above RobotContext; no robot policy or agent launcher."""
from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict, is_dataclass
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import tempfile
import time
from typing import Callable
from uuid import uuid4


class TaskStateError(RuntimeError):
    pass


def plain(value):
    if is_dataclass(value):
        return plain(asdict(value))
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if value is None or type(value) in (str, int, bool):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    raise TypeError("Only finite, public JSON evidence can be persisted")


def digest(value):
    return sha256(json.dumps(plain(value), sort_keys=True,
                             ensure_ascii=False, separators=(",", ":")).encode()).hexdigest()


class TaskHarness:
    """One caller owns a task. Existing RobotContext owns each control session.

    A session stop, an ordinary failed call and an unavailable decision provider
    never complete the task. The host supplies decisions and robot-specific
    verifiers. No fixed task phases, motion methods, automatic reset or retry.
    """

    SCHEMA = "robot-task-harness-v1"
    ROLES = ("observe", "act", "recover", "repair")
    STOP_CHECKS = ("control_disabled", "hold_confirmed",
                   "physical_stability_confirmed", "driver_closed")

    def __init__(self, state_path, *, goal=None, task_id=None, evidence_roots=(),
                 required_stop_checks=STOP_CHECKS):
        self.path = Path(state_path).resolve()
        self.roots = tuple(Path(p).resolve() for p in evidence_roots)
        self.runtime = None
        self.entries = {}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            self.state = json.loads(self.path.read_text())
            if self.state.get("schema") != self.SCHEMA:
                raise TaskStateError("Unsupported task state")
            if goal is not None and digest(goal) != self.state["goal_sha256"]:
                raise TaskStateError("The original goal cannot be replaced on resume")
            if task_id is not None and task_id != self.state["task_id"]:
                raise TaskStateError("Task identifier does not match")
            self._revision = self.state["revision"]
        else:
            if not isinstance(goal, str) or not goal.strip() or not task_id:
                raise ValueError("A new task needs its original goal and identifier")
            checks = tuple(required_stop_checks)
            if not checks or any(c not in self.STOP_CHECKS for c in checks):
                raise ValueError("Unknown or empty stop requirements")
            self._revision = -1
            self.state = {
                "schema": self.SCHEMA, "revision": -1, "task_id": str(task_id),
                "goal": goal, "goal_sha256": digest(goal), "task_status": "active",
                "required_stop_checks": list(checks), "sessions": [],
                "facts": {}, "gaps": {}, "attempts": {}, "last_feedback": None,
                "goal_check": None, "process_safe": None, "boundary": None,
                "next_required": "agent_decision", "effect_revision": 0,
            }
            self._save()

    def _save(self):
        # Crash-safe replacement, with stale-writer detection. This is not a
        # multi-process ownership protocol; the host must keep one task caller.
        if self.path.exists():
            disk = json.loads(self.path.read_text())
            if disk["revision"] != self._revision:
                raise TaskStateError("Another writer advanced the task; reopen and reconcile")
        elif self._revision >= 0:
            raise TaskStateError("Task state disappeared")
        self.state["revision"] = self._revision + 1
        fd, name = tempfile.mkstemp(prefix=".task-state-", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w") as out:
                json.dump(plain(self.state), out, ensure_ascii=False, indent=2,
                          allow_nan=False)
                out.flush()
                os.fsync(out.fileno())
            os.replace(name, self.path)
            directory = os.open(self.path.parent, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            if os.path.exists(name):
                os.unlink(name)
        self._revision = self.state["revision"]

    def _active(self):
        if self.state["task_status"] != "active":
            raise TaskStateError("Task is not active")
        if self.state["boundary"] is not None:
            raise TaskStateError("The recorded external boundary must be explicitly resolved")

    def evidence(self, paths):
        refs = []
        for item in paths:
            p = Path(item["path"] if isinstance(item, dict) else item).resolve()
            if not p.is_file() or not any(p.is_relative_to(r) for r in self.roots):
                raise ValueError("Evidence must be an existing file in authorized roots")
            hasher = sha256()
            with p.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    hasher.update(block)
            fingerprint = hasher.hexdigest()
            if isinstance(item, dict) and item.get("sha256") != fingerprint:
                raise ValueError("Evidence content changed since it was recorded")
            refs.append({"path": str(p), "sha256": fingerprint, "bytes": p.stat().st_size})
        return refs

    @property
    def session(self):
        return self.state["sessions"][-1] if self.state["sessions"] else None

    def attach(self, runtime):
        self._active()
        if self.runtime is not None:
            raise TaskStateError("Stop the current session before attaching another")
        if self.session and self.session["status"] != "stopped":
            raise TaskStateError("Previous session outcome needs explicit reconciliation")
        snap = runtime.refresh()
        if not snap or not snap.get("fresh") or snap.get("health", "ok") != "ok":
            raise TaskStateError("Attach requires fresh public feedback")
        if not isinstance(snap.get("epoch"), str) or type(snap.get("stamp_ns")) is not int:
            raise ValueError("Public feedback needs an epoch and source timestamp")
        self.runtime = runtime
        self.entries = {}
        self.state["goal_check"] = None
        self.state["sessions"].append({
            "id": uuid4().hex, "epoch": snap["epoch"], "status": "attached",
            "start_stamp_ns": snap["stamp_ns"], "trace": str(runtime.trace.root),
            "stop": None,
        })
        self.state["next_required"] = "agent_decision"
        self._save()
        return deepcopy(self.session)

    def register(self, name, entry, *, role, requires=(), source=None,
                 verify=None, on_error=None, motion=None):
        if self.runtime is None or role not in self.ROLES:
            raise ValueError("Attach a runtime and choose a capability role")
        if motion is None:
            if role in ("recover", "repair"):
                raise ValueError("Recovery/repair entries must declare whether they issue motion")
            motion = role == "act"
        if type(motion) is not bool or (role == "observe" and motion):
            raise ValueError("Declare motion explicitly; observation must be read-only")
        # Recovery must remain callable while ordinary motion is gated.
        # Its own implementation is responsible for safe local handling and
        # RobotContext.confirm_recovery; the harness never clears that latch.
        self.runtime.register(name, entry, requires=requires, motion=motion,
                              source=source, verify=verify, on_error=on_error)
        self.entries[name] = {"role": role, "motion": motion, "requires": list(requires),
                              "source": source}

    def _public(self):
        if self.runtime is None:
            return None, None
        status = self.runtime.status()
        snap = self.runtime.refresh()
        return snap, status

    def _unresolved(self):
        return [key for key, row in self.state["attempts"].items()
                if row["status"] in ("running", "outcome_unknown")]

    def remember(self, name, value, *, source_stamp_ns, max_age_s, evidence_refs,
                 requires=()):
        snap, status = self._public()
        if not snap or snap.get("fresh") is not True or snap.get("health", "ok") != "ok":
            raise TaskStateError("Physical facts need current public observations")
        if (type(source_stamp_ns) is not int or not math.isfinite(max_age_s)
                or max_age_s <= 0):
            raise ValueError("Fact freshness must use a real source timestamp")
        now = snap.get("clock_stamp_ns", snap["stamp_ns"])
        if not 0 <= now - source_stamp_ns <= int(max_age_s * 1e9):
            raise ValueError("Fact evidence is stale or from the future")
        refs = self.evidence(evidence_refs)
        if not refs:
            raise ValueError("A fact needs public evidence")
        for key in requires:
            c = status["conditions"].get(key, {})
            if c.get("status") != "valid" or c.get("invalidated"):
                raise TaskStateError("Fact depends on an unconfirmed condition")
        self.state["facts"][name] = {
            "value": plain(value), "epoch": snap["epoch"],
            "session_id": self.session["id"], "source_stamp_ns": source_stamp_ns,
            "max_age_ns": int(max_age_s * 1e9), "requires": list(requires),
            "evidence": refs,
        }
        self._save()

    def request_capability(self, need, *, input_types=(), output_type=None, k=5):
        """Push matching descriptors, not an automatic algorithm decision."""
        from robot_runtime.cap_dispatch import locate_workspace, append
        from robot_runtime.cap_registry import Registry, supplied_types
        ws=locate_workspace(self.path.parent)
        if ws is None:return []
        roots=[ws/"skills"]
        results=Registry(roots).search(need,input_types=input_types,output_type=output_type,k=k,supplied=supplied_types(ws))
        append(ws,{"phase":"request","route":"retrieval","task_id":self.state["task_id"],"need":str(need)[:300],"input_types":list(input_types),"output_type":output_type,"matches":[{"name":r["name"],"entry_status":r["entry_status"],"unmet_dependencies":r["unmet_dependencies"]} for r in results],"time_ns":time.time_ns()})
        return results

    def record_motion_practice(self, level, outcome, *, evidence_refs, skill=None,
                               gap=None):
        """Record a self-designed level against a live practice run."""
        from robot_runtime.cap_dispatch import locate_workspace, run_binding

        self._active()
        binding = run_binding(locate_workspace(self.path.parent))
        if binding["run_kind"] != "practice":
            raise TaskStateError("Record a course level during its bound practice run")
        if not isinstance(level, str) or not level.strip() or outcome not in (
                "reached", "blocked", "protected", "timeout"):
            raise ValueError("Supply a course level and an observed outcome")
        if outcome == "reached" and not skill:
            raise ValueError("Record the motion skill for a reached level")
        if outcome != "reached" and gap not in self.state["gaps"]:
            raise ValueError("Record the evidenced gap before a blocked course level")
        refs = self.evidence(evidence_refs)
        if not refs:
            raise ValueError("Motion practice needs public evidence")
        row = dict(level=level, outcome=outcome, run=binding["run"], skill=skill,
                   gap=gap, evidence=refs)
        self.state.setdefault("motion_practice", []).append(row)
        self._save()
        return deepcopy(row)

    def motion_readiness(self, required_skills):
        """Return readiness evidence. The launcher still owns the official budget."""
        from robot_runtime.cap_dispatch import locate_workspace
        from robot_runtime.cap_registry import Registry

        if isinstance(required_skills, str):
            raise TypeError("Pass the collection of required motion abilities")
        workspace = locate_workspace(self.path.parent)
        required = set(required_skills)
        ready = set()
        if workspace is not None:
            roots = [workspace/"skills"]
            for name, (_, _, card) in Registry(roots).records().items():
                spec = card.get("signature") or {}
                if spec.get("motion") is True and card["unified"] and card["entry_status"] == "callable":
                    ready.add(name)
        missing = sorted(required - ready)
        blockers = [row for row in self.state.get("motion_practice", [])
                    if row["outcome"] != "reached" and row["gap"] in self.state["gaps"]
                    and (not row["skill"] or row["skill"] in missing)]
        return {"ready": not missing, "missing": missing, "practice_blockers": deepcopy(blockers)}


    def gap(self, name, reason, *, evidence_refs, attempted=()):
        refs = self.evidence(evidence_refs)
        if not reason or not refs:
            raise ValueError("A capability gap needs a reason and public evidence")
        if any(key not in self.state["attempts"] for key in attempted):
            raise ValueError("Unknown attempted decision")
        self.state["gaps"][name] = {"reason": reason, "evidence": refs,
                                    "attempted": list(attempted), "status": "open"}
        self._save()

    def packet(self):
        snap, status = self._public()
        valid, expired = {}, {}
        for name, row in self.state["facts"].items():
            reason = None
            if (snap is None or snap.get("fresh") is not True or snap.get("health", "ok") != "ok" or
                    not self.session or self.session["status"] != "attached"):
                reason = "no active fresh observation"
            elif (row["epoch"] != snap["epoch"] or
                  row["session_id"] != self.session["id"]):
                reason = "new session or observation epoch"
            elif not 0 <= snap.get("clock_stamp_ns", snap["stamp_ns"]) - row["source_stamp_ns"] <= row["max_age_ns"]:
                reason = "source evidence expired"
            elif any(status["conditions"].get(k, {}).get("status") != "valid" or
                     status["conditions"].get(k, {}).get("invalidated")
                     for k in row["requires"]):
                reason = "maintained condition invalidated"
            if reason:
                expired[name] = reason
            else:
                valid[name] = row
        observation = None if snap is None else {
            k: snap.get(k) for k in ("epoch", "stamp_ns", "clock_stamp_ns",
                                     "fresh", "health")
        }
        return deepcopy({
            "task_id": self.state["task_id"], "goal": self.state["goal"],
            "goal_sha256": self.state["goal_sha256"],
            "task_status": self.state["task_status"],
            "next_required": self.state["next_required"], "session": self.session,
            "observation": observation, "runtime": status,
            "valid_facts": valid, "invalid_facts": expired,
            "feedback": self.state["last_feedback"], "gaps": self.state["gaps"],
            "unresolved_calls": self._unresolved(), "capabilities": self.entries,
            "boundary": self.state["boundary"],
        })

    @staticmethod
    def _summary(result):
        if not isinstance(result, dict):
            return {"ok": False, "status": "unconfirmed",
                    "reason": "No explicit public result"}
        return plain({k: result[k] for k in
                      ("ok", "status", "reason", "epoch", "conditions",
                       "unmet_conditions", "source_stamp_ns") if k in result})

    def _feedback(self, key, result):
        summary = self._summary(result)
        row = self.state["attempts"][key]
        row["status"] = summary.get("status", "unconfirmed")
        row["result"] = summary
        row["ended_at_ns"] = time.time_ns()
        self.state["last_feedback"] = {
            "decision_id": key, "entry": row["entry"], "role": row["role"],
            "result": summary, "trace": row["trace"], "evidence": row["evidence"],
        }
        self.state["next_required"] = (
            "reconcile_outcome" if self._unresolved() else "agent_decision")
        self._save()

    def call(self, entry, *, decision_id, rationale, arguments=None, evidence_refs=()):
        self._active()
        arguments = {} if arguments is None else plain(arguments)
        signature = digest({"entry": entry, "arguments": arguments})
        if decision_id in self.state["attempts"]:
            old = self.state["attempts"][decision_id]
            if old["signature"] != signature:
                raise TaskStateError("A decision ID cannot change its action")
            if old["status"] in ("running", "outcome_unknown"):
                raise TaskStateError("Uncertain action must be reconciled, never resent")
            return deepcopy(old["result"])
        if not isinstance(decision_id, str) or not decision_id or not rationale:
            raise ValueError("Every decision needs a stable ID and a rationale")
        if self.runtime is None or not self.session or self.session["status"] != "attached":
            raise TaskStateError("A current control session is required")
        if entry not in self.entries:
            raise ValueError("Select a registered public capability")
        spec = self.entries[entry]
        if self._unresolved() and spec["role"] != "observe":
            raise TaskStateError("Only observation is allowed with an unresolved action")
        refs = self.evidence(evidence_refs)
        snap, status = self._public()
        self.state["attempts"][decision_id] = {
            "entry": entry, "arguments": arguments, "role": spec["role"],
            "signature": signature, "rationale": rationale, "evidence": refs,
            "session_id": self.session["id"], "epoch": self.session["epoch"],
            "trace": str(self.runtime.trace.root), "status": "running",
            "started_at_ns": time.time_ns(),
        }
        if spec["role"] != "observe":
            self.state["effect_revision"] += 1
            self.state["goal_check"] = None
        self._save()  # Before any external effect.
        try:
            if snap["epoch"] != self.session["epoch"]:
                result = {"ok": False, "status": "blocked",
                          "reason": "Observation epoch changed; reconcile and open a new session"}
            elif spec["motion"] and status["recovery_required"]:
                result = {"ok": False, "status": "blocked",
                          "reason": "Recovery confirmation is required before another action"}
            else:
                with self.runtime.trace.span("task.decision",
                        {"decision_id": decision_id, "rationale": rationale,
                         "evidence": refs, "entry": entry, "arguments": arguments}) as span:
                    result = self.runtime.run(entry, expected_epoch=snap["epoch"], **arguments)
                    # A 'recovered' string cannot clear the public runtime gate.
                    after = self.runtime.status()
                    if (spec["role"] == "recover" and result.get("ok") is True
                            and after["recovery_required"]):
                        result = {"ok": False, "status": "stop_unconfirmed",
                                  "reason": "Recovery returned without fresh runtime confirmation"}
                    span.output(result, ok=result.get("ok") is True)
            self._feedback(decision_id, result)
            return result
        except BaseException as error:
            self._feedback(decision_id, {
                "ok": False, "status": "outcome_unknown",
                "reason": f"{type(error).__name__}: {error}; reconcile public evidence"})
            raise

    def reconcile(self, decision_id, result, *, evidence_refs):
        row = self.state["attempts"].get(decision_id)
        if not row or row["status"] not in ("running", "outcome_unknown"):
            raise TaskStateError("No uncertain action for that ID")
        refs = self.evidence(evidence_refs)
        if not refs or not isinstance(result, dict) or result.get("status") not in (
                "succeeded", "blocked", "retryable_failure", "safety_abort",
                "stop_unconfirmed", "unconfirmed", "rejected"):
            raise ValueError("Reconciliation needs a public result and evidence")
        row["evidence"] += refs
        self._feedback(decision_id, result)

    def _fresh_verdict(self, verdict, snap, *, flag, max_age_s=.5, after_stamp_ns=None):
        stamp = verdict.get("source_stamp_ns")
        refs = self.evidence(verdict.get("evidence", ()))
        if snap is None:
            return False, refs
        now = snap.get("clock_stamp_ns", snap.get("stamp_ns"))
        valid = (verdict.get(flag) is True and bool(refs) and snap.get("fresh") is True
                 and snap.get("health", "ok") == "ok"
                 and verdict.get("epoch") == snap.get("epoch") == self.session["epoch"]
                 and type(stamp) is int and type(now) is int
                 and math.isfinite(max_age_s) and max_age_s > 0
                 and 0 <= now - stamp <= max_age_s * 1e9
                 and (after_stamp_ns is None or stamp > after_stamp_ns))
        return valid, refs

    def check_goal(self, verifier: Callable, *, max_age_s=.5, after_stamp_ns=None):
        self._active()
        if self._unresolved():
            raise TaskStateError("Resolve uncertain effects before verifying the goal")
        snap, status = self._public()
        if (snap is None or not snap.get("fresh") or status["recovery_required"]
                or snap.get("health", "ok") != "ok"
                or snap["epoch"] != self.session["epoch"]):
            raise TaskStateError("Goal verification needs fresh confirmed robot state")
        verdict = plain(verifier(self.state["goal"], snap))
        if not isinstance(verdict, dict):
            raise ValueError("Goal verifier must return an evidence-bearing verdict")
        # A slow verifier must not test freshness against its old input clock.
        latest, after = self._public()
        accepted, refs = self._fresh_verdict(
            verdict, latest, flag="satisfied", max_age_s=max_age_s,
            after_stamp_ns=after_stamp_ns)
        accepted = accepted and not after["recovery_required"]
        if verdict.get("process_safe") is False:
            self.state["process_safe"] = False
        elif verdict.get("process_safe") is True and self.state["process_safe"] is not False:
            self.state["process_safe"] = True
        self.state["goal_check"] = {
            "accepted": accepted, "goal_sha256": self.state["goal_sha256"],
            "session_id": self.session["id"], "epoch": latest.get("epoch"),
            "effect_revision": self.state["effect_revision"], "evidence": refs,
            "source_stamp_ns": verdict.get("source_stamp_ns"),
            "reason": verdict.get("reason", ""), "final_stop_check": False,
        }
        with self.runtime.trace.span("task.goal_check", {"goal": self.state["goal"]}) as span:
            span.output(self.state["goal_check"], ok=accepted)
        self._save()
        return deepcopy(self.state["goal_check"])

    def stop_session(self, *, stop, verify_physical, close_driver, reason,
                     verify_goal=None):
        """Stop through public entries. Optional final verifier runs AFTER stop."""
        self._active()
        if self.runtime is None or not self.session or self.session["status"] != "attached":
            raise TaskStateError("No attached session to stop")
        if not reason:
            raise ValueError("Session stop needs a reason")
        before, _ = self._public()
        before_stamp = None if before is None else before.get("stamp_ns")
        self.session["status"] = "stopping"
        # A previous success is historical evidence, not the final condition.
        self.state["goal_check"] = None
        self._save()
        report = {"reason": reason, "control": None, "physical": None,
                  "runtime_close": None, "driver": None, "errors": [],
                  "before_stamp_ns": before_stamp, "runtime_closed": False}
        checks = dict.fromkeys(self.STOP_CHECKS, False)
        try:
            report["control"] = plain(stop())
            if isinstance(report["control"], dict):
                checks["control_disabled"] = report["control"].get("control_disabled") is True
                checks["hold_confirmed"] = report["control"].get("hold_confirmed") is True
        except BaseException as error:
            report["errors"].append(f"control stop: {type(error).__name__}: {error}")
        try:
            physical = plain(verify_physical())
            latest, _ = self._public()
            if isinstance(physical, dict):
                good, refs = self._fresh_verdict(
                    physical, latest, flag="confirmed", after_stamp_ns=before_stamp)
                physical["evidence"] = refs
                checks["physical_stability_confirmed"] = good
            report["physical"] = physical
        except BaseException as error:
            report["errors"].append(f"physical state: {type(error).__name__}: {error}")
        can_close = all(checks[k] for k in self.state["required_stop_checks"]
                        if k != "driver_closed")
        if can_close and verify_goal is not None:
            try:
                self.check_goal(verify_goal, after_stamp_ns=before_stamp)
            except Exception as error:
                report["goal_error"] = f"{type(error).__name__}: {error}"
                self.state["goal_check"] = None
        if can_close:
            # Goal verification may take time. Its success cannot preserve an
            # older physical-stability sample across that delay or an epoch reset.
            latest, _ = self._public()
            physical = report["physical"]
            good, _ = self._fresh_verdict(
                physical, latest, flag="confirmed", after_stamp_ns=before_stamp)
            checks["physical_stability_confirmed"] = good
            can_close = all(checks[k] for k in self.state["required_stop_checks"]
                            if k != "driver_closed")
        if can_close:
            # Recheck immediately before losing observation access.
            goal = self.state["goal_check"]
            if goal is not None and goal["accepted"]:
                latest, current = self._public()
                valid, _ = self._fresh_verdict(
                    dict(goal, satisfied=True), latest, flag="satisfied",
                    after_stamp_ns=before_stamp)
                goal["accepted"] = valid and not current["recovery_required"]
                goal["final_stop_check"] = goal["accepted"]
            try:
                closed = plain(self.runtime.close())
                report["runtime_close"] = closed
                report["runtime_closed"] = (
                    isinstance(closed, dict)
                    and closed.get("control_disabled") is True
                    and closed.get("hold_confirmed") is True
                    and closed.get("status") not in ("stop_unconfirmed", "safety_abort")
                    and not closed.get("error"))
            except BaseException as error:
                report["errors"].append(f"runtime close: {type(error).__name__}: {error}")
            # Do not cover an unconfirmed runtime shutdown by killing its driver.
            if report["runtime_closed"]:
                try:
                    driver = plain(close_driver())
                    if isinstance(driver, dict):
                        refs = self.evidence(driver.get("evidence", ()))
                        driver["evidence"] = refs
                        checks["driver_closed"] = driver.get("closed") is True and bool(refs)
                    report["driver"] = driver
                except BaseException as error:
                    report["errors"].append(f"driver close: {type(error).__name__}: {error}")
        report["checks"] = checks
        confirmed = (report["runtime_closed"]
                     and all(checks[k] for k in self.state["required_stop_checks"]))
        self.session["stop"] = report
        self.session["status"] = "stopped" if confirmed else "stop_unconfirmed"
        self.state["next_required"] = "agent_decision" if confirmed else "confirm_session_stop"
        if not confirmed:
            self.state["goal_check"] = None
        self._save()
        if confirmed:
            self.runtime = None
            self.entries = {}
        return deepcopy(report)

    def reconcile_session_stop(self, *, report, evidence_refs):
        """Recover a stopped session receipt after a host/process interruption."""
        if not self.session or self.session["status"] == "stopped":
            raise TaskStateError("No unresolved session")
        refs = self.evidence(evidence_refs)
        if not refs or report.get("runtime_closed") is not True or any(report.get("checks", {}).get(k) is not True
                           for k in self.state["required_stop_checks"]):
            raise ValueError("Every required stop check needs explicit evidence")
        self.session["stop"] = plain(dict(report, evidence=refs))
        self.session["status"] = "stopped"
        self.state["goal_check"] = None  # Do not resurrect a pre-crash success claim.
        self.state["next_required"] = "reconcile_outcome" if self._unresolved() else "agent_decision"
        self.runtime = None
        self.entries = {}
        self._save()

    def finish_task(self):
        self._active()
        goal = self.state["goal_check"]
        if (not goal or goal["accepted"] is not True or goal.get("final_stop_check") is not True
                or self._unresolved()
                or not self.session or self.session["status"] != "stopped"
                or goal["session_id"] != self.session["id"]
                or goal["epoch"] != self.session["epoch"]
                or goal["effect_revision"] != self.state["effect_revision"]
                or goal["goal_sha256"] != self.state["goal_sha256"]):
            raise TaskStateError("Task completion requires verified goal and confirmed session stop")
        self.state["task_status"] = "succeeded"
        self.state["next_required"] = None
        self._save()
        return {"task_status": "succeeded", "goal": deepcopy(goal),
                "process_safe": self.state["process_safe"],
                "stop": deepcopy(self.session["stop"])}

    def suspend(self, *, kind, reason, evidence_refs):
        """Record an actual external boundary, not an ordinary technical failure."""
        self._active()
        if kind not in ("user_cancelled", "permission", "budget", "host_unavailable"):
            raise ValueError("Technical failures need another decision, not a task boundary")
        refs = self.evidence(evidence_refs)
        if not reason or not refs:
            raise ValueError("A real boundary needs its reason and evidence")
        if self.session and self.session["status"] != "stopped":
            raise TaskStateError("Confirm session stop before suspending the host loop")
        self.state["boundary"] = {"kind": kind, "reason": reason, "evidence": refs}
        self.state["task_status"] = "cancelled" if kind == "user_cancelled" else "active"
        self.state["next_required"] = None if kind == "user_cancelled" else "external_boundary"
        self._save()

    def resume_boundary(self, *, reason, evidence_refs):
        if self.state["task_status"] != "active" or self.state["boundary"] is None:
            raise TaskStateError("No resumable external boundary")
        refs = self.evidence(evidence_refs)
        if not reason or not refs:
            raise ValueError("Boundary removal requires actual authorization/resource evidence")
        self.state["boundary_resolution"] = {
            "prior": self.state["boundary"], "reason": reason, "evidence": refs}
        self.state["boundary"] = None
        self.state["next_required"] = "agent_decision"
        self._save()

    def drive(self, decide, *, verify_goal=None, stop_session=None):
        """Serve a host Agent callback; no model service or Work wake-up is invented."""
        try:
            while self.state["task_status"] == "active":
                if self.state["boundary"] is not None:
                    return {"status": "suspended", "packet": self.packet()}
                packet = self.packet()
                if decide is None:
                    return {"status": "needs_agent", "packet": packet}
                decision = decide(packet)
                if decision is None:
                    return {"status": "needs_agent", "packet": self.packet()}
                try:
                    if not isinstance(decision, dict):
                        raise ValueError("Agent decision must be a mapping")
                    kind = decision.get("kind")
                    if kind == "call":
                        self.call(decision["entry"], decision_id=decision["id"],
                                  rationale=decision["rationale"],
                                  arguments=decision.get("arguments"),
                                  evidence_refs=decision.get("evidence", ()))
                    elif kind == "check_goal":
                        if verify_goal is None:
                            raise TaskStateError("Host has not supplied a goal verifier")
                        self.check_goal(verify_goal)
                    elif kind == "stop_session":
                        if stop_session is None:
                            raise TaskStateError("Host has not supplied public stop callbacks")
                        stop_session(self, decision["reason"])
                    elif kind == "finish_task":
                        return self.finish_task()
                    elif kind == "suspend":
                        self.suspend(kind=decision["boundary"], reason=decision["reason"],
                                     evidence_refs=decision["evidence"])
                        return {"status": "suspended", "packet": self.packet()}
                    else:
                        raise ValueError("Unknown Agent decision kind")
                except (ValueError, TypeError, KeyError, TaskStateError) as error:
                    # Persistence/ownership conflicts must not be overwritten.
                    if json.loads(self.path.read_text())["revision"] != self._revision:
                        raise
                    self.state["last_feedback"] = {
                        "decision_id": decision.get("id") if isinstance(decision, dict) else None,
                        "result": {"ok": False, "status": "decision_rejected",
                                   "reason": f"{type(error).__name__}: {error}"},
                    }
                    self.state["next_required"] = (
                        "reconcile_outcome" if self._unresolved() else "agent_decision")
                    self._save()
            return {"status": self.state["task_status"], "packet": self.packet()}
        except BaseException:
            # A host/process failure leaves the task open. Its local safety
            # callbacks handle the session; unresolved calls are not resent.
            if (stop_session is not None and self.runtime is not None and
                    self.session and self.session["status"] == "attached"):
                stop_session(self, "Agent host interrupted; task remains unresolved")
            raise
