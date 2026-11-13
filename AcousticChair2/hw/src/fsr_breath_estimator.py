"""Estimate a periodic breathing rate from two timestamped FSR signals.

The quality thresholds are preliminary and need validation against a reference
breathing count across different people, postures, and movement conditions.
"""

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np


WINDOW_SECONDS = 30.0
UPDATE_SECONDS = 2.0
INPUT_SAMPLE_RATE_HZ = 120
ANALYSIS_SAMPLE_RATE_HZ = 10
MIN_FREQUENCY_HZ = 0.10
MAX_FREQUENCY_HZ = 0.65
MIN_QUALITY = 0.25
MIN_AUTOCORRELATION = 0.35


@dataclass(frozen=True)
class ChannelEstimate:
    bpm: Optional[float]
    quality: float
    concentration: float
    autocorrelation: float
    reason: str


@dataclass(frozen=True)
class BreathEstimate:
    bpm: Optional[float]
    quality: float
    source: str
    channels: Tuple[ChannelEstimate, ChannelEstimate]


def _unavailable(reason: str) -> ChannelEstimate:
    return ChannelEstimate(None, 0.0, 0.0, 0.0, reason)


def estimate_channel(times: Sequence[float], raw: Sequence[float],
                     movement: Optional[Sequence[float]] = None) -> ChannelEstimate:
    """Estimate one channel using its most recent approximately 30 seconds.

    Missing samples may be interpolated only across short gaps. The quality
    score is a heuristic, not a probability or a measure of clinical accuracy.
    """
    times = np.asarray(times, dtype=float)
    raw = np.asarray(raw, dtype=float)
    if times.ndim != 1 or times.shape != raw.shape or times.size < 2:
        return _unavailable("insufficient samples")
    if movement is None:
        movement = np.zeros_like(raw)
    else:
        movement = np.asarray(movement, dtype=float)
        if movement.shape != raw.shape:
            return _unavailable("invalid movement data")

    finite_times = np.isfinite(times)
    if not finite_times.any():
        return _unavailable("invalid timestamps")
    end = times[finite_times][-1]
    window = finite_times & (times >= end - WINDOW_SECONDS)
    times, raw, movement = times[window], raw[window], movement[window]
    valid = np.isfinite(raw) & np.isfinite(movement)
    if not valid.any() or np.mean(~valid) > 0.02:
        return _unavailable("too many invalid samples")
    times, raw, movement = times[valid], raw[valid], movement[valid]
    if (times.size < WINDOW_SECONDS * INPUT_SAMPLE_RATE_HZ * 0.95 or
            times[-1] - times[0] < WINDOW_SECONDS - 0.25):
        return _unavailable("waiting for a full window")
    delta = np.diff(times)
    if np.any(delta <= 0) or np.any(delta > 0.05):
        return _unavailable("sampling gap")
    if np.any((raw < 0) | (raw > 4095)) or np.mean((raw == 0) | (raw == 4095)) > 0.01:
        return _unavailable("ADC saturated")
    if np.mean(movement != 0) > 0.05:
        return _unavailable("excess movement")

    # Interpolate the 8/9 ms timestamps, then average each 100 ms group.
    grid = np.arange(times[0], times[-1], 1.0 / INPUT_SAMPLE_RATE_HZ)
    uniform = np.interp(grid, times, raw)
    block = INPUT_SAMPLE_RATE_HZ // ANALYSIS_SAMPLE_RATE_HZ
    count = uniform.size // block
    y = uniform[:count * block].reshape(-1, block).mean(axis=1)

    # Remove a linear baseline trend before the spectral measurement.
    axis = np.arange(y.size, dtype=float)
    axis -= axis.mean()
    y = y - y.mean() - axis * np.dot(axis, y) / np.dot(axis, axis)
    freqs = np.fft.rfftfreq(8192, 1.0 / ANALYSIS_SAMPLE_RATE_HZ)
    power = np.abs(np.fft.rfft(y * np.hanning(y.size), n=8192)) ** 2
    band = (freqs >= MIN_FREQUENCY_HZ) & (freqs <= MAX_FREQUENCY_HZ)
    freqs, power = freqs[band], power[band]
    total = power.sum()
    if total <= 1e-9:
        return _unavailable("no periodic signal")
    frequency = freqs[int(np.argmax(power))]
    concentration = float(power[np.abs(freqs - frequency) < 0.04].sum() / total)

    # A smooth frequency-domain bandpass limits drift and high-frequency noise.
    # Reflection padding reduces boundary artifacts within each rolling window.
    padding = min(y.size // 2, 100)
    padded = np.pad(y, (padding, padding), mode="reflect")
    f = np.fft.rfftfreq(padded.size, 1.0 / ANALYSIS_SAMPLE_RATE_HZ)
    gain = np.zeros_like(f)
    gain[1:] = (1.0 / (1.0 + (0.08 / f[1:]) ** 6) /
                (1.0 + (f[1:] / MAX_FREQUENCY_HZ) ** 6))
    filtered = np.fft.irfft(np.fft.rfft(padded) * gain, n=padded.size)
    filtered = filtered[padding:padding + y.size]
    filtered -= filtered.mean()
    if filtered.std() < 2.0:
        return _unavailable("signal too weak")

    lag = int(round(ANALYSIS_SAMPLE_RATE_HZ / frequency))
    left, right = filtered[:-lag], filtered[lag:]
    denominator = np.sqrt(np.dot(left, left) * np.dot(right, right))
    if denominator <= 1e-9:
        return _unavailable("no periodic signal")
    autocorrelation = float(np.clip(np.dot(left, right) / denominator, -1.0, 1.0))
    quality = float(concentration * max(autocorrelation, 0.0))
    if quality < MIN_QUALITY or autocorrelation < MIN_AUTOCORRELATION:
        return ChannelEstimate(None, quality, concentration, autocorrelation,
                               "periodicity too weak")
    return ChannelEstimate(float(frequency * 60.0), quality, concentration,
                           autocorrelation, "ok")


def fuse_channels(first: ChannelEstimate, second: ChannelEstimate) -> BreathEstimate:
    """Fuse compatible estimates, or use a single clearly stronger channel."""
    channels = (first, second)
    valid = [(i, estimate) for i, estimate in enumerate(channels) if estimate.bpm is not None]
    if not valid:
        return BreathEstimate(None, 0.0, "unavailable", channels)
    if len(valid) == 1:
        index, estimate = valid[0]
        return BreathEstimate(estimate.bpm, estimate.quality, f"FSR{index + 1}", channels)

    average = (first.bpm + second.bpm) / 2.0
    tolerance = max(2.0, 0.2 * average)
    if abs(first.bpm - second.bpm) <= tolerance:
        total = first.quality + second.quality
        bpm = (first.bpm * first.quality + second.bpm * second.quality) / total
        return BreathEstimate(bpm, total / 2.0, "FSR1+FSR2", channels)

    index = 0 if first.quality >= second.quality else 1
    stronger, weaker = channels[index], channels[1 - index]
    if stronger.quality >= 2.0 * weaker.quality:
        return BreathEstimate(stronger.bpm, stronger.quality, f"FSR{index + 1}", channels)
    return BreathEstimate(None, 0.0, "disagreement", channels)
