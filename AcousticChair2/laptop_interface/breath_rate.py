"""Live breathing rate from both FSR signals, two ways.

Counting (CountRate): merged breaths (a peak on either sensor; peaks on both
within the matching window count once) are counted over the last COUNT_WINDOW_S
of usable data. A breath is only final once the MCU and the merging have had time
to report it, so the count runs FUSION_DELAY_S behind the newest sample. The
count restarts whenever no sensor has usable data (gap, movement, bad ADC); no
rate is given until COUNT_MIN_OBSERVATION_S of usable data have been seen.

FFT (estimate, LiveRate): every UPDATE_S the last WINDOW_S of raw ADC samples of each sensor is reduced to
10 Hz (block average), detrended, Hann-windowed and zero-padded. Each sensor's
power spectrum is normalised by its own median level in the breathing band, so a
weak sensor does not drown a strong one, and the two are added. The highest peak
between MIN_HZ and MAX_HZ gives the rate; if a peak at half that frequency is
nearly as strong, the half frequency is taken (the waveform's second harmonic is
sometimes stronger than the breath itself). The result is reported only when the
peak clearly stands out (CLARITY_MIN), so breath holds, movement and an empty
seat show no rate. To keep the display steady, LiveRate keeps showing the last
reliable rate for up to HOLD_S, marked as held.
"""

import math
import warnings
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.signal import find_peaks

# ----- counting --------------------------------------------------------
COUNT_WINDOW_S = 30.0
COUNT_MIN_OBSERVATION_S = 15.0

# ----- FFT ---------------------------------------------------------------
WINDOW_S = 20.0
UPDATE_S = 1.0
INPUT_HZ = 120
ANALYSIS_HZ = 10
MIN_HZ = 0.10            # 6 breaths/min
MAX_HZ = 0.70            # 42 breaths/min
ZERO_PAD = 8             # finer peak position (not finer true resolution)
HARMONIC_RATIO = 0.8     # take f/2 if its peak is at least this fraction of f's
CLARITY_MIN = 6.0        # peak power / median band power needed to report a rate
HOLD_S = 10.0            # keep showing the last reliable rate (marked held) this long
PRESENT_MIN = 200.0      # raw counts below this: nobody on the sensor
MAX_BAD_FRACTION = 0.1   # movement or missing samples allowed in the window
SMOOTHING = 3            # median of the last few accepted estimates


class CountRate:
    """Breaths per minute by counting merged breaths (see module docstring).

    Feed it as data arrives: add_usable(t, valid) for every sample time (is any
    sensor usable right now?) and add_breath(t) for every merged breath. update(now)
    returns (time, rate) for the newest final time, rate NaN when there is not yet
    enough usable data, or None when there is nothing new to report.
    """

    def __init__(self, delay_s):
        self.delay_s = delay_s
        self.reset()

    def reset(self):
        self.usable = deque()       # (time, any sensor usable)
        self.breaths = deque()      # merged breath times inside the window
        self.start = None           # start of the current run of usable data
        self.last_time = -1.0

    def add_usable(self, t, valid):
        self.usable.append((t, valid))

    def add_breath(self, t):
        self.breaths.append(t)

    def update(self, now):
        horizon = now - self.delay_s
        if horizon < 0 or horizon <= self.last_time:
            return None
        while self.usable and self.usable[0][0] <= horizon:
            t, valid = self.usable.popleft()
            if not valid:
                self.start = None
            elif self.start is None:
                self.start = t
        cutoff = max(self.start if self.start is not None else horizon,
                     horizon - COUNT_WINDOW_S)
        while self.breaths and self.breaths[0] <= cutoff:
            self.breaths.popleft()
        elapsed = horizon - cutoff
        rate = (60 * sum(t <= horizon for t in self.breaths) / elapsed
                if self.start is not None and elapsed >= COUNT_MIN_OBSERVATION_S else math.nan)
        self.last_time = horizon
        return horizon, rate


def latest_count_rate(record):
    """Most recent counted rate of the record's current epoch (NaN if none yet)."""
    rows = record.rates
    return rows[-1][2] if rows and rows[-1][0] == record.epoch else math.nan


@dataclass
class RateEstimate:
    bpm: float | None    # None when no reliable rate
    clarity: float
    sensors: str         # "", "FSR1", "FSR2" or "FSR1+FSR2"
    held: bool = False   # True: no reliable rate now; bpm is the last one, kept for HOLD_S


def _spectrum(raw, moving):
    """Normalised power spectrum of one sensor's window, or None if unusable."""
    step = INPUT_HZ // ANALYSIS_HZ
    n = len(raw) // step * step
    bad = ~np.isfinite(raw[:n]) | (moving[:n] == 1)
    if n < WINDOW_S * INPUT_HZ * 0.9 or bad.mean() > MAX_BAD_FRACTION:
        return None
    clean = np.where(bad, np.nan, raw[:n])
    if np.nanmedian(clean) < PRESENT_MIN:
        return None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)   # a block may be entirely missing
        y = np.nanmean(clean.reshape(-1, step), axis=1)
    y = np.interp(np.arange(len(y)), np.flatnonzero(np.isfinite(y)), y[np.isfinite(y)])
    t = np.arange(len(y))
    y = y - np.polyval(np.polyfit(t, y, 1), t)
    size = ZERO_PAD * len(y)
    power = np.abs(np.fft.rfft(y * np.hanning(len(y)), size)) ** 2
    freq = np.fft.rfftfreq(size, 1 / ANALYSIS_HZ)
    band = (freq >= MIN_HZ / 2) & (freq <= MAX_HZ)
    level = np.median(power[(freq >= MIN_HZ) & (freq <= MAX_HZ)])
    return freq[band], power[band] / max(level, 1e-12)


def estimate(rows_by_sensor, now):
    """Rate from rows (epoch, time_s, filtered, moving, raw) of each sensor."""
    total, used, freq = None, [], None
    for i, rows in enumerate(rows_by_sensor):
        if not rows or now - rows[-1][1] > 0.5:
            continue
        a = np.asarray(rows)
        a = a[a[:, 1] > now - WINDOW_S]
        spectrum = _spectrum(a[:, 4], a[:, 3])
        if spectrum is None:
            continue
        freq, power = spectrum
        total = power if total is None else total + power
        used.append(f"FSR{i+1}")
    if total is None:
        return RateEstimate(None, 0.0, "")
    total = total / len(used)
    # Only true local maxima count: a rising edge at MIN_HZ is leftover drift, not breathing.
    peaks = [k for k in find_peaks(total)[0] if MIN_HZ <= freq[k] <= MAX_HZ]
    if not peaks:
        return RateEstimate(None, 0.0, "+".join(used))
    k = max(peaks, key=lambda k: total[k])
    peak_hz, peak = freq[k], total[k]
    halves = [j for j in find_peaks(total)[0]
              if freq[j] >= MIN_HZ and abs(freq[j] - peak_hz / 2) <= 0.03]
    if halves:
        j = max(halves, key=lambda j: total[j])
        if total[j] >= HARMONIC_RATIO * peak:
            peak_hz, peak = freq[j], total[j]
    clarity = float(peak)
    bpm = 60.0 * peak_hz if clarity >= CLARITY_MIN else None
    return RateEstimate(bpm, clarity, "+".join(used))


class LiveRate:
    """Recompute every UPDATE_S from a Recording; smooth accepted values and hold
    the last one for HOLD_S when no reliable rate is found."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.last_update = None
        self.recent = []
        self.last_good = None        # (time, bpm) of the last reliable rate
        self.current = RateEstimate(None, 0.0, "")

    def update(self, record):
        if self.last_update is not None and record.now - self.last_update < UPDATE_S \
                and record.now >= self.last_update:
            return self.current
        self.last_update = record.now
        rows = [r[bisect_left(r, (record.epoch, record.now - WINDOW_S)):] for r in record.samples]
        rows = [[x for x in r if x[0] == record.epoch] for r in rows]
        result = estimate(rows, record.now)
        if result.bpm is None:
            self.recent = []
            if self.last_good is not None and 0 <= record.now - self.last_good[0] <= HOLD_S:
                self.current = RateEstimate(self.last_good[1], result.clarity, result.sensors, held=True)
            else:
                self.last_good = None
                self.current = result
        else:
            self.recent = (self.recent + [result.bpm])[-SMOOTHING:]
            self.current = RateEstimate(float(np.median(self.recent)), result.clarity, result.sensors)
            self.last_good = (record.now, self.current.bpm)
        return self.current
