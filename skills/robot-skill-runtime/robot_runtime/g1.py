"""Public G1 session: one ROS thread, continuous feedback, explicit epoch validity.

The existing G1Ros remains the robot adapter. This module adds lifecycle and
command validation; it does not add a robot controller, perception algorithm,
or a claim that a stopped robot is physically stable.
"""
from __future__ import annotations

from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import importlib
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
from typing import Callable
import uuid

import numpy as np


class EpochInvalid(RuntimeError):
    """The local state/odometry epoch cannot safely be continued."""


@dataclass(frozen=True)
class StopReport:
    control_disabled: bool
    hold_confirmed: bool
    physical_observation: dict
    physical_stability_confirmed: bool | None = None
    reason: str = ""

    def __bool__(self):
        # Compatible with navigate(), which calls bool(io.stop()).
        return self.control_disabled and self.hold_confirmed


def _stamp(value):
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


class _RosBackend:
    def __init__(self, workspace, tactile_callback):
        interface = json.loads((workspace / "interface.json").read_text())
        model = (workspace / interface["model"]).resolve()
        if not model.is_relative_to(workspace):
            raise ValueError("Public model path must remain inside the public workspace")
        skill = Path(__file__).resolve().parents[2] / "g1-position-velocity-locomotion"
        for name in ("g1_ros", "locomotion", "onnx_gait", "navigation", "prepare"):
            existing = sys.modules.get(name)
            if existing is not None and Path(existing.__file__).resolve().parent != skill:
                raise ImportError(f"Conflicting public Skill module: {name}")
        if str(skill) not in sys.path:
            sys.path.insert(0, str(skill))
        public = importlib.import_module("g1_ros")
        self.ros = public.rclpy
        self.unavailable = public.ControlUnavailable
        self.owns_ros = not self.ros.ok()
        if self.owns_ros:
            from rclpy.signals import SignalHandlerOptions
            self.ros.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.io = public.G1Ros(model, interface)
            from sensor_msgs.msg import JointState
            from rclpy.qos import qos_profile_sensor_data
            topic = interface.get("hand_contact", {}).get("topic", "/hand/contact_force")
            self.io.create_subscription(JointState, topic, tactile_callback, qos_profile_sensor_data)
        except BaseException:
            if self.owns_ros and self.ros.ok():
                self.ros.shutdown()
            raise

    def pump_only(self):
        self.ros.spin_once(self.io, timeout_sec=.01)

    def close(self):
        try:
            self.io.destroy_node()
        finally:
            if self.owns_ros and self.ros.ok():
                self.ros.shutdown()


def _connect(workspace, tactile_callback):
    return _RosBackend(workspace, tactile_callback)


@dataclass
class _Call:
    name: str
    args: tuple
    done: threading.Event
    result: object = None
    error: BaseException | None = None


class G1Session:
    """Continuously sample public feedback on one worker-owned ROS node.

    Callbacks run on that same worker and must be fast and read-only. No callback
    may invoke enable/publish/stop/close. A callback failure is reported in health;
    it never silently disables a controller. Reopen a new session after an invalid
    epoch and re-express local goals/maps from new observations.
    """

    def __init__(self, public_workspace, on_observation: Callable | None = None):
        self.workspace = Path(public_workspace).resolve()
        self.epoch = uuid.uuid4().hex
        self._callbacks = [] if on_observation is None else [on_observation]
        self._condition = threading.Condition()
        self._calls = queue.Queue()
        self._ready = threading.Event()
        self._closed = False
        self._closing = False
        self._startup_error = None
        self._worker_error = None
        self._backend = None
        self._state = None
        self._sample_wall = 0.
        self._clock = None
        self._epoch_error = None
        self._callback_error = None
        self._tactile_error = None
        self._tactile = {"stamp_ns": None, "forces": {}}
        self._last_delivered = -1
        self._issued = deque(maxlen=128)
        self._owns_control = False
        self._last_stop = None
        self._last_emitted = None
        self._thread = threading.Thread(target=self._run, name="g1-public-feedback", daemon=True)
        self._thread.start()
        if not self._ready.wait(10.):
            self._closing = True
            self._calls.put(_Call("close", (), threading.Event()))
            raise TimeoutError("G1 backend initialization is still pending")
        if self._startup_error is not None:
            raise RuntimeError(f"G1 backend initialization failed: {self._startup_error}") from self._startup_error

    @property
    def actuators(self):
        """A copy of the public named-actuator metadata."""
        return deepcopy(self._backend.io.actuators)

    @property
    def stand(self):
        """A copy of the public model's actuator-ordered stand configuration."""
        return np.asarray(self._backend.io.stand).copy()

    @property
    def limits(self):
        """A copy of the public actuator command limits."""
        return np.asarray(self._backend.io.limits).copy()

    def add_observer(self, callback):
        if not callable(callback):
            raise TypeError("Observer must be callable")
        with self._condition:
            self._callbacks.append(callback)

    def _tactile_callback(self, message):
        try:
            names, values = list(message.name), list(message.effort)
            if len(names) != len(values) or len(set(names)) != len(names):
                raise ValueError("Malformed named tactile feedback")
            values = np.asarray(values, dtype=float)
            if not np.isfinite(values).all() or np.any(values < 0):
                raise ValueError("Invalid tactile force")
            sample = {"stamp_ns": _stamp(message.header.stamp),
                      "forces": dict(zip(names, values.tolist()))}
            with self._condition:
                self._tactile = sample
                self._tactile_error = None
        except (TypeError, ValueError, AttributeError) as error:
            with self._condition:
                self._tactile = {"stamp_ns": None, "forces": {}}
                self._tactile_error = str(error)

    def _snapshot_locked(self, issue=False):
        state = deepcopy(self._state)
        source = None if state is None else int(state.stamp_ns)
        fresh = bool(state is not None and self._epoch_error is None
                     and time.monotonic() - self._sample_wall <= .35
                     and self._clock is not None and 0 <= self._clock - source <= 80_000_000)
        health = ("closed" if self._closed else "epoch_invalid" if self._epoch_error else
                  "observer_error" if self._callback_error else
                  "waiting_for_feedback" if state is None else "ok" if fresh else "feedback_stale")
        if issue and state is not None:
            self._issued.append(state)
        tactile = deepcopy(self._tactile)
        ts = tactile["stamp_ns"]
        tactile["fresh"] = bool(fresh and ts is not None and 0 <= self._clock - ts <= 80_000_000)
        return {"epoch": self.epoch, "stamp_ns": source, "state": state,
                "clock_stamp_ns": self._clock, "epoch_valid": self._epoch_error is None,
                "tactile": tactile, "enabled": None if self._backend is None else self._backend.io.enabled,
                "health": health, "fresh": fresh,
                "error": self._worker_error or self._epoch_error or self._callback_error or self._tactile_error,
                "control_owned": self._owns_control}

    def snapshot(self):
        with self._condition:
            return self._snapshot_locked(issue=True)

    def read(self, timeout_s):
        deadline = time.monotonic() + max(0., float(timeout_s))
        with self._condition:
            while True:
                if self._epoch_error:
                    raise EpochInvalid(self._epoch_error)
                if self._closed:
                    raise RuntimeError("G1 session is closed")
                sample = self._snapshot_locked()
                if sample["fresh"] and self._state.stamp_ns > self._last_delivered:
                    result = deepcopy(self._state)
                    self._last_delivered = result.stamp_ns
                    self._issued.append(result)
                    return result
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self._condition.wait(left)

    def _require_live(self):
        with self._condition:
            sample = self._snapshot_locked()
        if not sample["epoch_valid"]:
            raise EpochInvalid(sample["error"])
        if not sample["fresh"] or sample["health"] != "ok":
            raise RuntimeError(f"Public feedback is unavailable: {sample['health']}")

    def _request(self, name, *args):
        if threading.current_thread() is self._thread:
            raise RuntimeError("Observation callbacks must not issue blocking control calls")
        with self._condition:
            if self._closed or self._closing and name != "close":
                raise RuntimeError("G1 session is closing or closed")
        call = _Call(name, args, threading.Event())
        self._calls.put(call)
        if not call.done.wait(5.):
            raise TimeoutError(f"G1 {name} outcome is pending; do not repeat the command")
        if call.error is not None:
            raise call.error
        return call.result

    def enable(self):
        return self._request("enable")

    def publish(self, state, target):
        with self._condition:
            if not any(state is issued for issued in self._issued):
                raise ValueError("Command state was not obtained from this session/epoch")
        values = np.asarray(target, dtype=float).copy()
        limits = np.asarray(self._backend.io.limits)
        if values.shape != (len(limits),) or not np.isfinite(values).all():
            raise ValueError("Expected one finite position target per named actuator")
        if np.any(values < limits[:, 0]) or np.any(values > limits[:, 1]):
            raise ValueError("Position target exceeds the public actuator range")
        return self._request("publish", state, values)

    def stop(self):
        return self._request("stop")

    def close(self):
        with self._condition:
            if self._closed:
                return self._last_stop
            self._closing = True
        result = self._request("close")
        self._thread.join(timeout=2.)
        if self._thread.is_alive():
            raise TimeoutError("G1 backend close is still pending")
        if self._worker_error:
            raise RuntimeError(self._worker_error)
        return result

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _invalidate(self, reason):
        with self._condition:
            if self._epoch_error is None:
                self._epoch_error = str(reason)
            self._condition.notify_all()

    def _poll(self):
        io = self._backend.io
        if self._epoch_error:
            self._backend.pump_only()
            state = None
        else:
            try:
                state = io.read(.01)
            except (RuntimeError, ValueError) as error:
                self._invalidate(f"State epoch interrupted: {error}")
                state = None
        now = None if io.clock is None else _stamp(io.clock)
        with self._condition:
            prior_clock = self._clock
            self._clock = now
            if now is not None and prior_clock is not None and now < prior_clock:
                self._invalidate("Source clock restarted; local goals/maps require a new epoch")
            if state is not None and self._epoch_error is None:
                if self._state is not None and not 0 < state.stamp_ns - self._state.stamp_ns <= 80_000_000:
                    self._invalidate("Discontinuous source state; local goals/maps require a new epoch")
                else:
                    self._state = state
                    self._sample_wall = time.monotonic()
                    self._condition.notify_all()
            if (self._state is not None and now is not None and
                    now - self._state.stamp_ns > 80_000_000):
                self._invalidate("Synchronized state is older than the public source-clock limit")
            sample = self._snapshot_locked()
            signature = (sample["stamp_ns"], sample["tactile"]["stamp_ns"], sample["health"], sample["enabled"],
                         sample["tactile"]["fresh"], sample["error"])
            callbacks = tuple(self._callbacks)
        if signature != self._last_emitted:
            self._last_emitted = signature
            for callback in callbacks:
                try:
                    callback(deepcopy(sample))
                except Exception as error:
                    with self._condition:
                        self._callback_error = f"Observer {type(error).__name__}: {error}"

    def _physical_observation(self):
        sample = self.snapshot()
        state = sample["state"]
        if state is None:
            return {"fresh": False, "reason": "No synchronized physical feedback"}
        return {"fresh": sample["fresh"], "stamp_ns": state.stamp_ns,
                "support_count": int(state.support_count),
                "tilt_deg": math.degrees(math.acos(float(np.clip(state.rotation[2, 2], -1., 1.)))),
                "planar_speed_mps": float(state.planar_speed),
                "angular_speed_radps": float(np.linalg.norm(state.omega)),
                "joint_velocity_norm": float(np.linalg.norm(state.dq))}

    def _stop_owned(self):
        io = self._backend.io
        if not self._owns_control:
            return StopReport(False, False, self._physical_observation(),
                              reason="No control owned by this session; no stop command sent")
        before = io.enabled_samples
        reason = ""
        try:
            held = bool(io.stop())
        except (RuntimeError, ValueError) as error:
            held = False
            reason = str(error)
        disabled = bool(io.enabled is False and io.enabled_samples > before)
        if disabled:
            self._owns_control = False
        self._poll()
        report = StopReport(disabled, held, self._physical_observation(), reason=reason)
        self._last_stop = report
        return report

    def _execute(self, call):
        io = self._backend.io
        if call.name == "enable":
            self._require_live()
            if self._owns_control:
                raise RuntimeError("This session already owns an active control call")
            self._owns_control = True  # Includes an activation whose acknowledgement may be lost.
            try:
                io.enable()
            except self._backend.unavailable:
                self._owns_control = False
                raise
            return None
        if call.name == "publish":
            self._require_live()
            if not self._owns_control:
                raise RuntimeError("This session does not own control")
            # Do not call the native publisher until this command can use a new
            # public clock. Waiting happens before the first possible send, so an
            # exception after io.publish is never interpreted as permission to retry.
            deadline = time.monotonic() + .15
            while True:
                self._require_live()
                now = None if io.clock is None else _stamp(io.clock)
                if now is not None and now > io.last_command:
                    # Original adapter still checks this exact State's age.
                    return io.publish(*call.args)
                if time.monotonic() >= deadline:
                    raise RuntimeError("No unused public command clock within 0.15 s; command not sent")
                self._poll()
        if call.name == "stop":
            return self._stop_owned()
        if call.name == "close":
            return self._stop_owned() if self._owns_control else self._last_stop
        raise ValueError(f"Unknown session operation: {call.name}")

    def _run(self):
        try:
            self._backend = _connect(self.workspace, self._tactile_callback)
        except BaseException as error:
            self._startup_error = error
            self._closed = True
            self._ready.set()
            return
        self._ready.set()
        try:
            while True:
                try:
                    call = self._calls.get_nowait()
                except queue.Empty:
                    call = None
                if call is not None:
                    try:
                        call.result = self._execute(call)
                    except BaseException as error:
                        call.error = error
                    finally:
                        call.done.set()
                    if call.name == "close":
                        break
                self._poll()
        except BaseException as error:
            self._worker_error = f"Worker {type(error).__name__}: {error}"
        finally:
            try:
                if self._owns_control:
                    self._stop_owned()
            except BaseException as error:
                self._worker_error = self._worker_error or f"Cleanup stop failed: {error}"
            finally:
                try:
                    self._backend.close()
                except BaseException as error:
                    self._worker_error = self._worker_error or f"Backend close failed: {error}"
                with self._condition:
                    self._closed = True
                    self._condition.notify_all()
                while True:
                    try:
                        pending = self._calls.get_nowait()
                    except queue.Empty:
                        break
                    pending.error = RuntimeError(self._worker_error or "G1 session worker has ended")
                    pending.done.set()
