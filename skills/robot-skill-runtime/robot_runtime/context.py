"""Reusable robot skill calls, live conditions and explicit execution evidence.

The local transport inherits RAX Context.call/value/images unchanged. It does
not start a second agent or expose a remote control server.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, is_dataclass
from collections import deque
from functools import wraps
import threading
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import time
from typing import Callable, Mapping

_VENDOR = Path(__file__).resolve().parents[1] / "vendor"
_spec = importlib.util.spec_from_file_location("_ara_rax_context", _VENDOR / "rax/runtime.py")
_rax = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_rax)
from .tracing import TraceRecorder
from .motion import MotionSafety
from .cap_dispatch import CapabilitySession, locate_workspace, append, event_base, finish, run_binding, capability_subgoal
from .cap_types import Result


@dataclass(frozen=True)
class ConditionSample:
    status: str
    source_stamp_ns: int | None
    reason: str = ""
    measured: Mapping | None = None


@dataclass
class _Watch:
    check: Callable
    max_age_ns: int
    max_wall_age_s: float
    epoch: str
    status: str = "unknown"
    reason: str = "not observed"
    source_stamp_ns: int | None = None
    received_at: float | None = None
    armed: bool = False
    invalidated: bool = False
    measured: object = None
    evidence_epoch: str | None = None


@dataclass(frozen=True)
class _Entry:
    function: Callable
    requires: tuple[str, ...]
    motion: bool
    source: str | None
    verify: Callable | None
    on_error: Callable | None


def plain(value):
    """JSON-safe public data; never converts an unknown value into success."""
    if is_dataclass(value):
        return plain(asdict(value))
    if isinstance(value, Mapping):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    raise TypeError(f"Not a public JSON value: {type(value).__name__}")


def _synchronized(function):
    @wraps(function)
    def call(self, *args, **kwargs):
        with self._guard:
            return function(self, *args, **kwargs)
    return call


class RobotContext(_rax.Context):
    """One local caller, one public backend, persistent conditions across calls.

    Conditions are necessary evidence, not automatic proofs of task success.
    Only skill-supplied checkers establish their meaning. A lost condition
    stays invalid until an explicit fresh revalidation.
    """

    def __init__(self, output_dir, *, library_roots=(), resource_roots=(),
                 monotonic=time.monotonic, max_observation_age_s=.5, workspace=None):
        # RAX's socket transport is intentionally replaced by local dispatch.
        self.trace = TraceRecorder(output_dir)
        self.workspace = locate_workspace(workspace or output_dir)
        self._cap_session = None
        self._motion_safety = None
        self._guard = threading.RLock()
        self._pending_condition_events = deque()
        self._fault_epoch = self._fault_stamp = None
        self.library_roots = tuple(Path(p).resolve() for p in library_roots)
        self.resource_roots = tuple(Path(p).resolve() for p in resource_roots)
        self._clock = monotonic
        if not math.isfinite(max_observation_age_s) or max_observation_age_s <= 0:
            raise ValueError("Observation age limit must be finite and positive")
        self._max_observation_age = max_observation_age_s
        self._backend = None
        self._latest = None
        self._latest_received = None
        self._entries = {}
        self._watches = {}
        self._resource_cache = {}
        self._closed = False
        self._motion_active = False
        self._recovery_required = False
        self._epoch_invalid = False
        self._program_ok = True
        self.shutdown = None

    @property
    def epoch(self):
        return None if self._latest is None else self._latest.get("epoch")

    def bind(self, backend):
        if self._backend is not None and self._backend is not backend:
            raise RuntimeError("Close the current context before replacing its backend")
        self._backend = backend
        observed = backend.snapshot()
        if observed:
            self.observe(observed)
        return backend

    @_synchronized
    def observe(self, observation, *, _refreshed=False):
        """Receive ONLY the public backend's snapshot; usable for honest replay."""
        if not isinstance(observation, Mapping):
            raise TypeError("Public observation must be a mapping")
        if "epoch" not in observation or "stamp_ns" not in observation:
            raise ValueError("Public observation lacks epoch/source timestamp")
        updated = dict(observation)
        previous = self._latest
        previous_stamp = None if previous is None else previous.get("stamp_ns")
        stamp = updated.get("stamp_ns")
        if (_refreshed and updated.get("epoch_valid") is True and previous is not None
                and updated["epoch"] == previous["epoch"]
                and isinstance(stamp, int) and isinstance(previous_stamp, int) and stamp < previous_stamp):
            self._evaluate()
            return
        if previous is None or updated["epoch"] != previous["epoch"]:
            self._latest_received = self._clock()
            self._epoch_invalid = False
        elif isinstance(stamp, int) and isinstance(previous_stamp, int):
            if stamp < previous_stamp:
                self._epoch_invalid = True
            elif stamp > previous_stamp:
                self._latest_received = self._clock()
            old_clock = previous.get("clock_stamp_ns", previous_stamp)
            new_clock = updated.get("clock_stamp_ns", stamp)
            if isinstance(old_clock, int) and isinstance(new_clock, int) and new_clock < old_clock:
                self._epoch_invalid = True
        if self._epoch_invalid:
            updated.update(health="epoch_invalid", fresh=False)
        self._latest = updated
        self._evaluate()

    def refresh(self):
        if self._backend is not None:
            observed = self._backend.snapshot()
            if observed:
                self.observe(observed, _refreshed=True)
            elif self._latest is not None:
                with self._guard:
                    self._latest = dict(self._latest, fresh=False, health="feedback_unavailable")
        self._evaluate()
        return self._latest

    @_synchronized
    def watch(self, name, check, *, max_age_s, max_wall_age_s=None):
        if name in self._watches:
            raise ValueError("Condition already exists; explicitly revalidate or release it")
        if self.epoch is None:
            raise RuntimeError("A public observation is required before registering a condition")
        wall_age = max_age_s if max_wall_age_s is None else max_wall_age_s
        if not (math.isfinite(max_age_s) and max_age_s > 0
                and math.isfinite(wall_age) and wall_age > 0):
            raise ValueError("Condition freshness limits must be finite and positive")
        self._watches[name] = _Watch(check, int(max_age_s * 1e9), wall_age, self.epoch)
        self._evaluate()
        return self.condition(name)

    @_synchronized
    def revalidate(self, name):
        """Explicitly reconsider current evidence; never reuses a historical latch."""
        self.refresh()
        previous = self._watches[name]
        previous.invalidated = False
        previous.armed = False
        previous.epoch = self.epoch
        # Revalidation cannot make the same historical sample younger.
        self._evaluate()
        return self.condition(name)

    @_synchronized
    def release(self, name, *, reason):
        if not reason:
            raise ValueError("Releasing a maintained condition needs a reason")
        previous = self.condition(name)
        del self._watches[name]
        self._pending_condition_events.append(("condition.release",
            {"name": name, "reason": reason}, previous, True))

    @_synchronized
    def _evaluate(self):
        observed = self._latest
        if observed is None:
            return
        now_source = observed.get("clock_stamp_ns", observed["stamp_ns"])
        now_wall = self._clock()
        if (self._latest_received is None or
                now_wall - self._latest_received > self._max_observation_age):
            observed = dict(observed, fresh=False, health="feedback_stale")
            self._latest = observed
        for name, watch in tuple(self._watches.items()):
            previous = (watch.status, watch.reason, watch.invalidated)
            status, reason, source = "unknown", "missing public evidence", None
            measured = None
            try:
                sample = watch.check(observed)
                if not isinstance(sample, ConditionSample):
                    raise TypeError("Condition checker must return ConditionSample")
                status, reason, source = sample.status, sample.reason, sample.source_stamp_ns
                measured = plain(sample.measured)
                if status not in ("valid", "violated", "unknown"):
                    raise ValueError("Unknown condition status")
                source_backwards = False
                if isinstance(source, int):
                    if watch.evidence_epoch != observed["epoch"]:
                        watch.evidence_epoch = observed["epoch"]
                        watch.source_stamp_ns = source
                        watch.received_at = now_wall
                    elif watch.source_stamp_ns is None or source > watch.source_stamp_ns:
                        watch.source_stamp_ns = source
                        watch.received_at = now_wall
                    elif source < watch.source_stamp_ns:
                        source_backwards = True
                if watch.epoch != observed["epoch"]:
                    status, reason = "unknown", "observation epoch changed"
                elif observed.get("fresh") is False:
                    status, reason = "unknown", "public backend feedback is not fresh"
                elif observed.get("health", "ok") != "ok":
                    status, reason = "unknown", "public backend is not healthy"
                elif source is None:
                    status, reason = "unknown", "condition evidence has no source timestamp"
                elif not isinstance(source, int) or not isinstance(now_source, int):
                    status, reason = "unknown", "invalid source timestamp"
                elif source > now_source or now_source - source > watch.max_age_ns:
                    status, reason = "unknown", "condition evidence is stale or from the future"
                else:
                    if source_backwards:
                        status, reason = "unknown", "condition source timestamp moved backwards"
                    if watch.received_at is None or now_wall - watch.received_at > watch.max_wall_age_s:
                        status, reason = "unknown", "condition evidence stopped updating"
            except Exception as error:
                status, reason = "unknown", f"condition checker failed: {type(error).__name__}: {error}"
            if watch.armed and status != "valid":
                watch.invalidated = True
            if watch.invalidated:
                if status == "valid":
                    reason = "fresh evidence returned; explicit revalidation is required"
                status = "violated" if status == "violated" else "unknown"
            elif status == "valid":
                watch.armed = True
            watch.status, watch.reason = status, reason
            watch.measured = measured
            current = (watch.status, watch.reason, watch.invalidated)
            if current != previous:
                self._pending_condition_events.append(("condition.update",
                    {"name": name, "observed_wall_time_ns": time.time_ns()},
                    self.condition(name), status == "valid"))

    def flush_trace(self):
        """Persist queued condition changes outside the high-frequency sensor thread."""
        with self._guard:
            events = list(self._pending_condition_events)
            self._pending_condition_events.clear()
        for name, inputs, output, ok in events:
            with self.trace.span(name, inputs) as span:
                span.output(output, ok=ok)

    @_synchronized
    def condition(self, name):
        watch = self._watches[name]
        return {"name": name, "status": watch.status, "reason": watch.reason,
                "source_stamp_ns": watch.source_stamp_ns, "epoch": watch.epoch,
                "invalidated": watch.invalidated, "measured": watch.measured}

    def status(self):
        self.refresh()
        return {"epoch": self.epoch, "closed": self._closed,
                "recovery_required": self._recovery_required,
                "health": None if self._latest is None else self._latest.get("health"),
                "conditions": {name: self.condition(name) for name in self._watches}}

    def register(self, name, function, *, requires=(), motion=False,
                 source=None, verify=None, on_error=None):
        if name in self._entries or not callable(function):
            raise ValueError("A distinct callable entry is required")
        self._entries[name] = _Entry(function, tuple(requires), bool(motion),
                                    None if source is None else str(source), verify, on_error)

    def run(self, name, *, expected_epoch=None, **arguments):
        """Use RAX's unmodified value/call parsing over the local transport."""
        return self.value(name, _runtime_epoch=expected_epoch, **arguments)

    subgoal=staticmethod(capability_subgoal)

    def capabilities(self):
        if self._cap_session is None:
            self._cap_session = CapabilitySession(self.workspace, self.library_roots or None, owner=self)
        return self._cap_session

    def call(self, name, *pos, **arguments):
        """Positional goal selects typed registry. Existing registered MCP calls remain compatible."""
        if pos:
            if len(pos)!=1:raise TypeError("call(name, goal, **params)")
            return self.capabilities().call(name,pos[0],**arguments)
        if name not in self._entries and "goal" in arguments:
            return self.capabilities().call(name,arguments.pop("goal"),**arguments)
        return super().call(name,**arguments)

    def configure_motion_safety(self, *, snapshot, stop, verify_arrival, max_tilt_deg):
        """Bind thread-safe public measurements and the local stop service."""
        if self._closed or self._cap_session and self._cap_session.active_motion is not None:
            raise RuntimeError("configure motion safety before opening a stream")
        if (not all(callable(x) for x in (snapshot, stop, verify_arrival))
                or not math.isfinite(max_tilt_deg) or not 0 < max_tilt_deg <= 35):
            raise ValueError("require safety callbacks and a tilt guard between 0 and 35 degrees")
        self._motion_safety = MotionSafety(snapshot, stop, verify_arrival, max_tilt_deg)

    def open(self, name, goal, **arguments):
        return self.capabilities().open(name, goal, **arguments)

    def _invoke_cap_motion(self,name,fn,args,sig):
        # Existing motion guard owns conditions, epoch, recovery and backend lifecycle.
        if self._backend is None:return Result("rejected",reason="motion requires bound backend")
        key="_cap_motion_"+name+"_"+fn.__module__
        if key not in self._entries:
            def invoke(ctx,**kwargs):
                r=fn(ctx,**kwargs)
                if not isinstance(r,Result):return {"ok":False,"status":"unconfirmed","reason":"missing explicit Result"}
                return {"ok":r.ok,"status":"succeeded" if r.ok else "unconfirmed","typed_status":r.status,"typed_value":r.value,"reason":r.reason}
            self.register(key,invoke,motion=True,requires=sig.get("conditions",()),source=name)
        out=self.run(key,expected_epoch=self.epoch,**args)
        val=out.get("value") or {}
        if out["ok"] and isinstance(val,dict) and val.get("typed_status")=="effective":return Result("effective",val.get("typed_value"),val.get("reason",""))
        status=val.get("typed_status") if isinstance(val,dict) else None
        if out["status"] in ("blocked","rejected"):status="rejected"
        elif out["status"] in ("safety_abort","stop_unconfirmed","retryable_failure"):status="unknown"
        return Result(status if status in ("degraded","rejected","timeout","unknown") else "unknown",reason=out.get("reason",""))

    def request(self,method,params):
        if method!="tools/call" or self.workspace is None or params.get("name","").startswith("_cap_motion_"):
            return self._request_legacy(method,params)
        name=params["name"];t=time.monotonic();e=event_base(name,"unregistered","legacy",params.get("arguments",{}));status="unknown";reason=""
        entry=self._entries.get(name);e["registered_source"]=entry.source if entry else None; e.update(run_binding(self.workspace))
        append(self.workspace,dict(e,phase="start",status="unknown"))
        try:
            out=self._request_legacy(method,params);j=json.loads(out["content"][0]["text"]);status=j.get("status","unknown");reason=j.get("reason","");return out
        finally:finish(self.workspace,e,t,status,reason)

    def _request_legacy(self, method, params):
        if self._closed:
            raise RuntimeError("Robot context is closed")
        if method == "initialize":
            return {"protocolVersion": _rax.PROTOCOL_VERSION,
                    "capabilities": {"tools": {}},
                    "serverInfo": {"name": "robot-skill-runtime-local", "version": "1"}}
        if method == "tools/list":
            return {"tools": [{"name": n, "description": e.source or "public entry",
                              "inputSchema": {"type": "object"}}
                             for n, e in self._entries.items()]}
        if method != "tools/call":
            raise ValueError("Unsupported local transport method")
        name = params["name"]
        arguments = dict(params.get("arguments", {}))
        epoch = arguments.pop("_runtime_epoch", None)
        self.refresh()
        self.flush_trace()
        with self.trace.span(name, {"arguments": arguments, "expected_epoch": epoch}) as span:
            if name not in self._entries:
                result = self._result("rejected", "unknown public entry")
            else:
                entry = self._entries[name]
                unmet = [n for n in entry.requires
                         if n not in self._watches or self._watches[n].status != "valid"]
                if unmet:
                    result = self._result("blocked", "required conditions are not confirmed",
                                          unmet_conditions=unmet)
                elif entry.motion and (self._latest is None or epoch != self.epoch):
                    result = self._result("blocked", "motion requires the current observation epoch")
                elif entry.motion and (self._latest.get("health", "ok") != "ok"
                                       or not self._latest.get("fresh", False)):
                    result = self._result("blocked", "public robot feedback is unavailable")
                elif entry.motion and self._recovery_required:
                    result = self._result("stop_unconfirmed", "fresh recovery confirmation is required")
                elif entry.motion and (self._motion_active or self._cap_session is not None
                                       and self._cap_session.active_motion is not None):
                    result = self._result("blocked", "another motion call is active")
                else:
                    try:
                        if entry.motion:
                            self._motion_active = True
                        value = entry.function(self, **arguments)
                        self.refresh()
                        result = self._normalise(entry, value)
                        lost = [n for n in entry.requires
                                if n not in self._watches or self._watches[n].status != "valid"]
                        changed_epoch = entry.motion and self.epoch != epoch
                        stale_after = entry.motion and (self._latest is None or not self._latest.get("fresh", False)
                                                       or self._latest.get("health", "ok") != "ok")
                        if lost or changed_epoch or stale_after:
                            if result["status"] not in ("stop_unconfirmed", "safety_abort"):
                                result = self._result("retryable_failure",
                                    "public feedback expired during the call" if stale_after else
                                    "observation epoch changed during the call" if changed_epoch else
                                    "a required condition was lost during the call",
                                    value=plain(value), unmet_conditions=lost)
                            else:
                                result["unmet_conditions"] = lost
                                result["epoch_changed"] = changed_epoch
                        if entry.motion and (lost or changed_epoch or stale_after or
                                             result["status"] in ("stop_unconfirmed", "safety_abort")):
                            self._mark_recovery_required()
                    except Exception as error:
                        recovery = None
                        if entry.motion:
                            self._mark_recovery_required()
                            if entry.on_error is not None:
                                try:
                                    recovery = plain(entry.on_error(self, error))
                                except Exception as recovery_error:
                                    recovery = {"error": str(recovery_error)}
                        result = self._result("stop_unconfirmed" if entry.motion else "retryable_failure",
                                              f"{type(error).__name__}: {error}", recovery=recovery)
                    finally:
                        if entry.motion:
                            self._motion_active = False
            span.output(result, ok=result["ok"])
        self.flush_trace()
        return {"content": [{"type": "text",
                             "text": json.dumps(result, ensure_ascii=False, allow_nan=False)}],
                "isError": False}

    def _mark_recovery_required(self):
        self._recovery_required = True
        self._program_ok = False
        self._fault_epoch = self.epoch
        self._fault_stamp = None if self._latest is None else self._latest.get("stamp_ns")

    def confirm_recovery(self, check, *, max_age_s=.2):
        """A skill supplies recovery and fresh public confirmation, not a fixed fallback."""
        self.refresh()
        sample = check(self._latest)
        if not isinstance(sample, ConditionSample):
            raise TypeError("Recovery checker must return ConditionSample")
        now_source = None if self._latest is None else self._latest.get("clock_stamp_ns", self._latest["stamp_ns"])
        valid = (self._latest is not None and self._latest.get("fresh", False)
                 and self._latest.get("health", "ok") == "ok" and sample.status == "valid"
                 and isinstance(sample.source_stamp_ns, int) and isinstance(now_source, int)
                 and 0 <= now_source - sample.source_stamp_ns <= max_age_s * 1e9
                 and (self._fault_epoch != self.epoch or self._fault_stamp is None
                      or sample.source_stamp_ns > self._fault_stamp))
        if valid:
            self._recovery_required = False
        result = {"ok": valid, "status": "succeeded" if valid else "stop_unconfirmed",
                  "reason": sample.reason, "source_stamp_ns": sample.source_stamp_ns,
                  "measured": plain(sample.measured)}
        with self.trace.span("recovery.confirm", {}) as span:
            span.output(result, ok=valid)
        return result

    def _normalise(self, entry, value):
        output = plain(value)
        # Safety and stop failures remain failures even if a target verifier is true.
        if isinstance(output, dict):
            status = output.get("status")
            if status in ("blocked", "retryable_failure", "safety_abort",
                          "stop_unconfirmed", "rejected", "unconfirmed"):
                return self._result(status, output.get("reason", status), value=output)
            if output.get("ok") is False:
                return self._result("retryable_failure", output.get("why", output.get("reason", "entry failed")),
                                    value=output)
        if entry.verify is not None:
            verdict = entry.verify(value, self._latest)
            if not isinstance(verdict, bool):
                raise TypeError("Result verifier must return bool")
            return self._result("succeeded" if verdict else "unconfirmed",
                                "public result verifier accepted" if verdict else
                                "public result verifier did not confirm the effect", value=output)
        if isinstance(output, dict):
            status = output.get("status")
            if status in ("reached", "succeeded"):
                return self._result("succeeded", output.get("reason", status), value=output)
            if output.get("ok") is True:
                return self._result("succeeded", output.get("why", output.get("reason", "entry's explicit result")),
                                    value=output)
        return self._result("unconfirmed", "returning normally does not confirm the declared effect", value=output)

    def _result(self, status, reason, **extra):
        return {"ok": status == "succeeded", "status": status, "reason": reason,
                "epoch": self.epoch,
                "conditions": {n: self.condition(n) for n in self._watches}, **extra}

    def catalog(self):
        """Read authorized public descriptors without executing their code."""
        import yaml
        entries = []
        for root in self.library_roots:
            for descriptor in sorted(root.glob("*/SKILL.md")):
                resolved = descriptor.resolve()
                if not resolved.is_relative_to(root):
                    continue
                raw = descriptor.read_text()
                blocks = raw.split("---", 2)
                if len(blocks) < 3 or blocks[0].strip():
                    continue
                meta = yaml.safe_load(blocks[1])
                if not isinstance(meta, dict):
                    continue
                entries.append({"name": meta.get("name"), "description": meta.get("description"),
                                "path": str(descriptor.parent),
                                "descriptor_sha256": hashlib.sha256(raw.encode()).hexdigest()})
        return entries

    def artifact(self, name, *, legacy_path=None):
        """Resolve a registered asset, retaining the legacy verified path in old workspaces."""
        from robot_artifact_store import artifact, enabled
        if legacy_path is not None and not any(Path(legacy_path).resolve().is_relative_to(root)
                                               for root in self.resource_roots):
            raise ValueError("Resource is outside the authorized roots")
        if enabled(self.workspace):
            return artifact(name, workspace=self.workspace, legacy_path=legacy_path)
        if legacy_path is None:
            raise FileNotFoundError("No artifact store or authorized legacy path")
        return self.resource(legacy_path, name)

    def resource(self, path, sha256):
        """Verify an authorized resource or resolve an explicitly registered legacy model."""
        resource = Path(path).resolve()
        if not any(resource.is_relative_to(root) for root in self.resource_roots):
            raise ValueError("Resource is outside the authorized roots")
        if len(sha256) != 64 or any(c not in "0123456789abcdef" for c in sha256):
            raise ValueError("A lowercase SHA256 is required")
        from robot_artifact_store import artifact, enabled
        if enabled(self.workspace):
            from robot_provenance import catalog
            if any(row.get("legacy_resource") and row["sha256"] == sha256 and row["name"] == Path(path).name
                   for row in catalog(self.workspace)):
                return artifact(sha256, workspace=self.workspace, legacy_path=Path(path))
        stat = resource.stat()
        key = (str(resource), stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns, sha256)
        if key not in self._resource_cache:
            digest = hashlib.sha256()
            with resource.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(block)
            if digest.hexdigest() != sha256:
                raise ValueError("Resource hash mismatch")
            self._resource_cache[key] = True
        return resource

    def close(self):
        if self._closed:
            return self.shutdown
        try:
            if self._cap_session is not None:
                self._cap_session.close_streams()
            if self._backend is not None:
                self.shutdown = self._backend.close()
                closing = plain(self.shutdown)
                if isinstance(closing, dict) and (closing.get("status") in ("stop_unconfirmed", "safety_abort")
                        or closing.get("control_disabled") is False or closing.get("hold_confirmed") is False):
                    self._program_ok = False
        except Exception as error:
            self._program_ok = False
            self.shutdown = {"status": "stop_unconfirmed", "reason": str(error)}
        finally:
            self._closed = True
            self.flush_trace()
            self.trace.close(program_ok=self._program_ok)
        return self.shutdown

    def __exit__(self, exc_type, exc, tb):
        if exc is not None:
            self._program_ok = False
        self.close()
