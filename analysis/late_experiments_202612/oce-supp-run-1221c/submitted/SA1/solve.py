"""Go2 pump inspection over the line-oriented device interface."""

import base64
import binascii
import json
import math
from pathlib import Path
import sys
import wave

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view


SAMPLE_RATE = 16_000
RECORDING_SAMPLES = 10 * SAMPLE_RATE
FFT_SIZE = 1024
HOP_SIZE = 256
FFT_WINDOW = np.hanning(FFT_SIZE)
FFT_FREQUENCIES = np.fft.rfftfreq(FFT_SIZE, 1 / SAMPLE_RATE)
BAND_EDGES = (0, 80, 125, 200, 315, 500, 800, 1250, 2000, 3150, 5000, 6400)
BROAD_EDGES = (0, 100, 200, 400, 800, 1600, 3200, 6400)
BAND_STARTS = np.searchsorted(FFT_FREQUENCIES, BAND_EDGES)
BROAD_STARTS = np.searchsorted(FFT_FREQUENCIES, BROAD_EDGES)
BAND_PAIRS = np.triu_indices(len(BROAD_EDGES), 1)
SILENCE_RMS = 1.0 / 32768.0
MONITOR_NAMES = (
    "high-frequency energy",
    "band co-modulation",
    "high-frequency bursts",
    "high-frequency tonal peak",
)
MONITOR_MARGIN = np.array([1.5, 0.11, 2.5, 0.0075])
TONE_START = np.searchsorted(FFT_FREQUENCIES, 2000.0)

STOP = {"velocity": [0.0, 0.0, 0.0]}


def log(message):
    print(message, file=sys.stderr, flush=True)


def send(command):
    print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)


def read_reference(path):
    with wave.open(str(path), "rb") as recording:
        if (recording.getnchannels(), recording.getsampwidth(), recording.getframerate()) != (
            1, 2, SAMPLE_RATE
        ):
            raise ValueError("expected mono 16 kHz signed 16-bit WAV")
        samples = np.frombuffer(recording.readframes(recording.getnframes()), dtype="<i2")
    if samples.size < SAMPLE_RATE:
        raise ValueError("reference must be at least one second")
    return samples.astype(np.float64) / 32768.0


def sound_features(samples):
    centered = samples - samples.mean()
    rms = np.sqrt(np.mean(centered ** 2))
    if rms <= SILENCE_RMS:
        return None
    normalized = centered / rms

    blocks = normalized[: normalized.size // HOP_SIZE * HOP_SIZE].reshape(-1, HOP_SIZE)
    envelope = np.sqrt(np.mean(blocks ** 2, axis=1))
    low, median, high, peak = np.quantile(envelope, (0.05, 0.50, 0.95, 0.99))
    envelope_features = (
        envelope.std() / envelope.mean(),
        high / max(low, 1e-6),
        peak / max(median, 1e-6),
    )

    # Average overlapping Hann-windowed periodograms for the spectral profile.
    frames = sliding_window_view(normalized, FFT_SIZE)[::HOP_SIZE]
    power = np.abs(np.fft.rfft(frames * FFT_WINDOW, axis=1)) ** 2
    bands = np.add.reduceat(power, BAND_STARTS, axis=1)
    band_mean = bands.mean(axis=0)
    profile = 10 * np.log10(np.maximum(band_mean / band_mean.sum(), 1e-12))

    # Fluctuations in the bands covering 125 to 1250 Hz capture intermittent sounds.
    middle_db = 10 * np.log10(np.maximum(bands[:, 2:7], 1e-12))
    lower, upper = np.quantile(middle_db, (0.10, 0.90), axis=0)
    fluctuation = upper - lower

    # Adjacent and distant bands can fluctuate together when the machine surges.
    broad_db = 10 * np.log10(np.maximum(np.add.reduceat(power, BROAD_STARTS, axis=1), 1e-12))
    broad_db -= broad_db.mean(axis=0)
    broad_db /= np.maximum(np.linalg.norm(broad_db, axis=0), 1e-6)
    correlation = (broad_db.T @ broad_db)[BAND_PAIRS]

    high_band_power = bands[:, 7:].sum(axis=1)
    typical_power, peak_power = np.quantile(high_band_power, (0.50, 0.99))
    mean_spectrum = power.mean(axis=0)
    high_spectrum = mean_spectrum[TONE_START - 1:]
    tone_power = np.convolve(high_spectrum, np.ones(3), mode="valid").max()
    monitor = (
        10 * np.log10(max(np.mean(np.diff(normalized) ** 2), 1e-12)),
        np.quantile(correlation, 0.90),
        10 * np.log10(max(peak_power, 1e-12) / max(typical_power, 1e-12)),
        tone_power / mean_spectrum.sum(),
    )
    return np.concatenate((envelope_features, fluctuation, correlation, profile, monitor))


class PumpClassifier:
    """A regularized linear classifier fitted to the supplied labeled recordings."""

    def __init__(self, features, labels):
        # Retain a separate range check for strong deviations from healthy operation.
        # The labeled faults only cover a small sample of possible sounds.
        monitor_count = len(MONITOR_NAMES)
        normal_monitor = features[~labels, -monitor_count:]
        margin = np.maximum(MONITOR_MARGIN, 0.65 * normal_monitor.std(axis=0))
        self.monitor_limit = normal_monitor.max(axis=0) + margin
        features = features[:, :-monitor_count]
        normal = features[~labels]

        bands = len(BAND_EDGES)
        correlations = len(BAND_PAIRS[0])
        scale_floor = np.concatenate((
            (0.025, 0.13, 0.12),
            np.full(5, 0.70),
            np.full(correlations, 0.18),
            np.full(bands, 2.0),
        ))
        self.center = normal.mean(axis=0)
        self.scale = np.maximum(normal.std(axis=0), scale_floor)
        # Retain the relative spectral shape with reduced weight to tolerate EQ changes.
        self.scale[-bands:] /= 0.35
        predictors = (features - self.center) / self.scale
        design = np.column_stack((predictors, np.ones(len(features))))

        targets = labels.astype(float)
        weights = np.where(labels, 0.5 / labels.sum(), 0.5 / (~labels).sum())
        penalty = np.full(design.shape[1], 0.1)
        penalty[-1] = 0.0
        coef = np.zeros(design.shape[1])
        weighted_design = np.sqrt(weights[:, None]) * design
        step = 1.0 / (0.25 * np.linalg.norm(weighted_design, ord=2) ** 2 + 0.1)
        for _ in range(800):
            logits = np.clip(design @ coef, -60.0, 60.0)
            probability = 1.0 / (1.0 + np.exp(-logits))
            gradient = design.T @ (weights * (probability - targets)) + penalty * coef
            coef -= step * gradient
        self.coef = coef[:-1]
        self.bias = coef[-1]

    @classmethod
    def from_references(cls, directory):
        features = []
        labels = []
        for path in sorted(directory.glob("*.wav")):
            label = path.stem.split("_", 1)[0].lower()
            if label not in ("normal", "anomaly"):
                continue
            try:
                feature = sound_features(read_reference(path))
                if feature is None:
                    raise ValueError("silent recording")
            except (OSError, EOFError, ValueError, wave.Error) as exc:
                log(f"Skipped reference {path.name}: {exc}")
                continue
            features.append(feature)
            labels.append(label == "anomaly")
        if not labels or all(labels) or not any(labels):
            raise ValueError("reference/ must contain usable recordings for both labels")
        log(f"References loaded: {len(labels) - sum(labels)} normal, {sum(labels)} anomaly")
        return cls(np.asarray(features), np.asarray(labels, dtype=bool))

    def classify(self, samples):
        feature = sound_features(samples)
        if feature is None:
            return "anomaly", "silent recording"
        monitor_count = len(MONITOR_NAMES)
        excursions = (feature[-monitor_count:] - self.monitor_limit) / MONITOR_MARGIN
        strongest = int(np.argmax(excursions))
        score = float(((feature[:-monitor_count] - self.center) / self.scale) @ self.coef + self.bias)
        if excursions[strongest] > 0.0:
            return "anomaly", f"{MONITOR_NAMES[strongest]} above reference range, score={score:.3f}"
        return ("anomaly" if score > 0.0 else "normal"), f"score={score:.3f}"


def travel_command(dx, dy, yaw, target_heading):
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    error = math.remainder(target_heading - yaw, math.tau)
    distance = math.hypot(dx, dy)
    speed = min(0.65, 1.65 * distance)
    # Reduce lateral travel while the robot turns toward the approach heading.
    speed *= max(0.3, math.cos(error))
    return {"velocity": [
        speed * forward / distance,
        speed * left / distance,
        max(-0.55, min(0.55, 1.6 * error)),
    ]}


def main():
    classifier = None
    failure = None
    try:
        classifier = PumpClassifier.from_references(Path("reference"))
    except ValueError as exc:
        failure = str(exc)

    station = None
    samples = None
    holding = False
    still_since = None
    best_distance = math.inf
    last_progress = 0.0
    waiting_since = None

    for line in sys.stdin:
        state = json.loads(line)
        t = state["t"]
        x, y, _, w, qx, qy, qz = state["q"][:7]
        velocity = state["v"]

        if station is None:
            station = state["station"][:2]
            target_heading = math.atan2(station[1] - y, station[0] - x)

        dx, dy = station[0] - x, station[1] - y
        distance = math.hypot(dx, dy)

        if samples is None and failure is None and "pcm" in state:
            try:
                raw = base64.b64decode(state["pcm"], validate=True)
                if len(raw) != 2 * RECORDING_SAMPLES:
                    raise ValueError(f"expected {RECORDING_SAMPLES} PCM samples")
                samples = np.frombuffer(raw, dtype="<i2").astype(np.float64) / 32768.0
                log(f"Audio received at t={t:.2f}, station distance={distance:.3f} m")
            except (binascii.Error, TypeError, ValueError) as exc:
                failure = f"invalid station audio ({exc})"

        if distance < best_distance - 0.035:
            best_distance = distance
            last_progress = t

        waiting_distance = 0.14 if holding else 0.09
        if samples is None and distance <= waiting_distance:
            if waiting_since is None:
                waiting_since = t
        else:
            waiting_since = None

        if failure is None:
            upright = 1.0 - 2.0 * (qx * qx + qy * qy)
            if upright < 0.74:
                failure = "excessive body tilt"
            elif waiting_since is not None and t - waiting_since >= 2.0:
                failure = "no audio received at the station"
            elif not holding and t - last_progress >= 5.0:
                failure = "approach stalled"
            elif t >= 87.5 and (samples is None or distance > 0.25):
                failure = "time limit approaching"

        stop_distance = 0.20 if samples is not None else 0.09
        if holding:
            stop_distance += 0.05
        holding = failure is not None or distance <= stop_distance

        if holding:
            still = (
                math.hypot(*velocity[:3]) < 0.035
                and math.hypot(*velocity[3:6]) < 0.10
                and max(map(abs, velocity[6:]), default=0.0) < 0.40
            )
            if not still:
                still_since = None
            elif still_since is None:
                still_since = t
            settled = still_since is not None and t - still_since >= 1.0 - 1e-8
            if (settled and failure is not None) or (t >= 89.90 and not settled):
                log(f"Inspection failed: {failure or 'robot did not settle'}")
                send({"done": {}})
                return
            if settled and samples is not None:
                label, detail = classifier.classify(samples)
                log(
                    f"Stopped for {t - still_since:.2f} s at {distance:.3f} m from station "
                    f"at t={t:.2f}. Pump: {label} ({detail})"
                )
                send({"done": {"label": label}})
                return
            send(STOP)
        else:
            still_since = None
            yaw = math.atan2(2.0 * (w * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            send(travel_command(dx, dy, yaw, target_heading))


if __name__ == "__main__":
    main()
