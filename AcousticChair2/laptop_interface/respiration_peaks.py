"""Causal smoothing and delayed local maxima using acquisition timestamps."""

from collections import deque
import math


class RespirationPeaks:
    def __init__(self):
        self.reset()

    def reset(self):
        self.window = deque()
        self.timestamp = None
        self.filtered = None
        self.last_peak = None
        self.rate = None

    def update(self, timestamp_ms, value):
        t = timestamp_ms / 1000.0
        if (value is None or not math.isfinite(value) or
                (self.timestamp is not None and (t <= self.timestamp or t - self.timestamp > 0.5))):
            self.reset()
        if value is None or not math.isfinite(value):
            return None, None
        dt = t - self.timestamp if self.timestamp is not None else 0
        alpha = dt / (1 / (2 * math.pi * 0.3) + dt)
        self.filtered = value if self.filtered is None else self.filtered + alpha * (value - self.filtered)
        self.timestamp = t
        self.window.append((t, self.filtered))
        while self.window and self.window[0][0] < t - 1.2:
            self.window.popleft()
        peak = None
        if len(self.window) >= 5 and t - self.window[0][0] >= 1.0:
            points = list(self.window)
            i = min(range(len(points)), key=lambda j: abs(points[j][0] - (t - 0.5)))
            candidate = points[i]
            if (0 < i < len(points) - 1 and
                    all(candidate[1] > p[1] for j, p in enumerate(points) if j != i) and
                    (self.last_peak is None or candidate[0] - self.last_peak >= 1.5)):
                peak = candidate
                if self.last_peak is not None:
                    interval = candidate[0] - self.last_peak
                    self.rate = 60 / interval if interval <= 15 else None
                self.last_peak = candidate[0]
        if self.last_peak is not None and t - self.last_peak > 15:
            self.rate = None
        return self.filtered, peak
