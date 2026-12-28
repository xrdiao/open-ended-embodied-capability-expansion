"""Thin public-call tracing over the pinned, unchanged ASPIRE recorder.

Use one recorder per sequential executor. Inputs must come from the public
robot/skill interface. This module neither reads evaluators nor decides task
success; operational failures and incomplete calls remain visible.
"""
from __future__ import annotations

from collections.abc import Mapping
from contextlib import contextmanager
from pathlib import Path
import sys


def _recorder_type():
    vendor = Path(__file__).resolve().parents[1] / "vendor"
    aspire = vendor / "aspire"
    for name, module in tuple(sys.modules.items()):
        if name == "cap_harness" or name.startswith("cap_harness."):
            filename = getattr(module, "__file__", None)
            if not filename or not Path(filename).resolve().is_relative_to(aspire.resolve()):
                raise ImportError("Use a fresh process: a different cap_harness is already imported")
    for directory in (vendor / "python_deps", aspire):
        if directory.is_dir() and str(directory) not in sys.path:
            sys.path.insert(0, str(directory))
    from cap_harness.artifacts import RunRecorder
    return RunRecorder


def _status(result, explicit):
    if explicit is not None and type(explicit) is not bool:
        raise TypeError("ok must be bool or None")
    if result is None:
        return "unknown"
    has_marker = "ok" in result if isinstance(result, Mapping) else hasattr(result, "ok")
    marker = result.get("ok") if isinstance(result, Mapping) else getattr(result, "ok", None)
    if has_marker and type(marker) is not bool:
        return "unknown"
    if type(result) is bool:
        marker = result
    if marker is False or explicit is False:
        return "failure"
    if marker is True or explicit is True:
        return "success"
    return "unknown"


class _Span:
    def __init__(self, upstream):
        self._upstream = upstream
        self.status = "unknown"
        self.output_seen = False

    def output(self, result, *, ok=None):
        status = _status(result, ok)
        self._upstream.output(
            {"call_status": status, "value": result}, ok=status == "success"
        )
        self.status, self.output_seen = status, True
        return result


class TraceRecorder:
    """Record public calls in a new immutable ASPIRE run below output_dir.

    root/path is the actual run directory. ASPIRE's seed=0 is a layout sentinel,
    not a simulator seed. No simulator ticks, evaluator values or video streams
    are consumed by this wrapper; public image references may be passed as data.
    """

    def __init__(self, output_dir):
        recorder_type = _recorder_type()
        self._recorder = recorder_type(
            output_root=Path(output_dir),
            benchmark="robot-skill-runtime",
            suite="public-interface",
            task_id=0,
            task_name="public-skill-calls",
            seed=0,
            max_steps=0,
            control_frequency_hz=1.0,
            init_mode="public-interface",
            flat_layout=True,
            capture_videos=False,
            step_video=False,
        )
        self.root = self.path = self._recorder.root
        self.counts = {"success": 0, "failure": 0, "unknown": 0}
        self.closed = False
        self._active = 0

    @contextmanager
    def span(self, name, inputs=None):
        if self.closed:
            raise RuntimeError("TraceRecorder is finalized")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("name must be a non-empty string")
        with self._recorder.span(name, category="skill", inputs=inputs) as upstream:
            span = _Span(upstream)
            upstream.output(
                {"call_status": "unknown", "reason": "No output recorded"}, ok=False
            )
            self._active += 1
            try:
                yield span
            except BaseException:
                span.status = "failure"
                upstream.output(
                    {"call_status": "failure", "reason": "Call raised an exception"}, ok=False
                )
                raise
            finally:
                self.counts[span.status] += 1
                self._active -= 1

    def record(self, name, inputs, fn):
        with self.span(name, inputs) as span:
            return span.output(fn())

    def finalize(self, *, program_ok=None, error=None):
        if self.closed:
            return self.root
        if self._active:
            raise RuntimeError("Exit active spans before finalizing")
        if program_ok is None:
            program_ok = (
                self.counts["success"] > 0
                and self.counts["failure"] == 0
                and self.counts["unknown"] == 0
            )
        if type(program_ok) is not bool:
            raise TypeError("program_ok must be bool or None")
        if error is not None:
            program_ok = False
        self._recorder.finalize(
            program_ok=program_ok,
            task_success=None,
            protocol_success=None,
            termination_reason="program_error" if error is not None else "program_completed",
            program_result={"trace_only": True, "call_status_counts": dict(self.counts)},
            error=error,
        )
        self.closed = True
        return self.root

    def close(self, *, program_ok=None, error=None):
        return self.finalize(program_ok=program_ok, error=error)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, _traceback):
        error = None if exc is None else {"type": type(exc).__name__, "message": str(exc)}
        self.finalize(error=error)
        return False
