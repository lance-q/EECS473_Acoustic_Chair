"""Bounded telemetry history, rendered at a fixed rate rather than per sample. NOT USING now"""

from collections import deque
import time
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QGroupBox, QGridLayout, QLabel
from .respiration_peaks import RespirationPeaks


class SensorPanel(QGroupBox):
    def __init__(self):
        super().__init__("Sensor monitoring")
        layout = QGridLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setVerticalSpacing(4)
        self.plot = pg.PlotWidget()
        self.plot.setMinimumHeight(100)
        self.plot.setLabel("left", "Respiration", units="a.u.")
        self.plot.setLabel("bottom", "Time", units="s")
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.plot.setMouseEnabled(x=False, y=False)
        self.curve = self.plot.plot(pen=pg.mkPen("#35bba9", width=2), connect="finite")
        self.peak_markers = self.plot.plot(pen=None, symbol="t", symbolSize=11,
                                           symbolBrush="#ffb454")
        self.detector = RespirationPeaks()
        self.peaks = deque(maxlen=200)
        layout.addWidget(self.plot, 0, 0, 1, 3)
        self.values = {}
        for index, (key, title, units) in enumerate([
            ("breathing_rate", "Breathing rate", "breaths/min"),
            ("heart_rate", "Heart rate", "BPM"),
            ("pressure1", "Pressure 1", "kPa"),
            ("pressure2", "Pressure 2", "kPa"),
            ("pressure3", "Pressure 3", "kPa"),
        ]):
            label = QLabel(f"{title}: — {units}")
            layout.addWidget(label, 1 + index // 3, index % 3)
            self.values[key] = (label, title, units)
        self.history = deque(maxlen=6000)
        self.started = time.monotonic()
        self.latest = None
        self.last_received = None
        self.refresh = QTimer(self)
        self.refresh.setInterval(50)
        self.refresh.timeout.connect(self.render)
        self.refresh.start()

    def shutdown(self):
        """Stop rendering and dispose of the plot before QApplication exits."""
        self.refresh.stop()
        self.plot.close()
        self.plot.deleteLater()

    def reset(self):
        self.history.clear()
        self.detector.reset()
        self.peaks.clear()
        self.peak_markers.clear()
        self.started = time.monotonic()
        self.latest = None
        self.last_received = None
        self.curve.clear()
        self.render()

    def receive(self, sample):
        self.last_received = time.monotonic()
        self.latest = sample
        elapsed = self.last_received - self.started
        value, peak = self.detector.update(sample.timestamp_ms, sample.respiration)
        self.history.append((elapsed, value if value is not None else np.nan))
        if peak is not None:
            self.peaks.append((elapsed - (sample.timestamp_ms / 1000 - peak[0]), peak[1]))

    def render(self):
        stale = self.last_received is None or time.monotonic() - self.last_received > 3
        for key, (label, title, units) in self.values.items():
            value = getattr(self.latest, key) if self.latest and not stale else None
            if key == "breathing_rate" and value is None and not stale:
                value = self.detector.rate
            label.setText(f"{title}: {value:.1f} {units}" if value is not None
                          else f"{title}: — {units}")
        if self.history:
            end = self.history[-1][0]
            while self.history and self.history[0][0] < end - 60:
                self.history.popleft()
            data = np.asarray(self.history)
            self.curve.setData(data[:, 0], data[:, 1])
            while self.peaks and self.peaks[0][0] < end - 60:
                self.peaks.popleft()
            self.peak_markers.setData([p[0] for p in self.peaks], [p[1] for p in self.peaks])
            self.plot.setXRange(max(0, end - 60), max(10, end), padding=0)
