"""Offline endpoint and settling check for signed, scalar measurements."""

from dataclasses import dataclass
from math import isfinite
from typing import Iterable, Optional, Tuple


@dataclass(frozen=True)
class EndpointAssessment:
    status: str
    reasons: Tuple[str, ...] = ()
    final_error: Optional[float] = None
    worst_abs_error: Optional[float] = None
    excursion: Optional[float] = None
    peak_sample_speed: Optional[float] = None


def _finite(name: str, value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def assess_endpoint(
    phase_start: float,
    target_delta: float,
    samples: Iterable[Tuple[float, float]],
    *,
    checked_at_s: float,
    min_duration_s: float,
    max_gap_s: float,
    position_tolerance: float,
    max_excursion: float,
    max_sample_speed: float,
) -> EndpointAssessment:
    """Check a caller-selected terminal window of (time_s, position) samples."""
    phase_start = _finite("phase_start", phase_start)
    target_delta = _finite("target_delta", target_delta)
    checked_at_s = _finite("checked_at_s", checked_at_s)
    min_duration_s = _finite("min_duration_s", min_duration_s)
    max_gap_s = _finite("max_gap_s", max_gap_s)
    position_tolerance = _finite("position_tolerance", position_tolerance)
    max_excursion = _finite("max_excursion", max_excursion)
    max_sample_speed = _finite("max_sample_speed", max_sample_speed)
    if min_duration_s <= 0 or max_gap_s <= 0:
        raise ValueError("duration and gap limits must be positive")
    if min(position_tolerance, max_excursion, max_sample_speed) < 0:
        raise ValueError("position, excursion and speed limits must be nonnegative")

    times = []
    positions = []
    for timestamp, position in samples:
        timestamp = _finite("sample timestamp", timestamp)
        position = _finite("sample position", position)
        if timestamp > checked_at_s or (times and timestamp <= times[-1]):
            raise ValueError("sample times must increase strictly and be at or before checked_at_s")
        times.append(timestamp)
        positions.append(position)

    if len(times) < 2:
        return EndpointAssessment("insufficient", ("too_few_samples",))

    gaps = [_finite("sample gap", right - left) for left, right in zip(times, times[1:])]
    duration = _finite("window duration", times[-1] - times[0])
    age = _finite("last sample age", checked_at_s - times[-1])
    reasons = []
    if duration < min_duration_s:
        reasons.append("window_too_short")
    if max(gaps) > max_gap_s:
        reasons.append("sample_gap")
    if age > max_gap_s:
        reasons.append("stale")
    if reasons:
        return EndpointAssessment("insufficient", tuple(reasons))

    errors = [
        _finite("position error", (position - phase_start) - target_delta)
        for position in positions
    ]
    worst_error = max(map(abs, errors))
    excursion = _finite("excursion", max(positions) - min(positions))
    peak_speed = max(
        _finite("interval speed", abs(right - left) / gap)
        for left, right, gap in zip(positions, positions[1:], gaps)
    )
    if worst_error > position_tolerance:
        reasons.append("outside_tolerance")
    if excursion > max_excursion:
        reasons.append("excess_excursion")
    if peak_speed > max_sample_speed:
        reasons.append("excess_sample_speed")

    return EndpointAssessment(
        status="fail" if reasons else "pass",
        reasons=tuple(reasons),
        final_error=errors[-1],
        worst_abs_error=worst_error,
        excursion=excursion,
        peak_sample_speed=peak_speed,
    )
