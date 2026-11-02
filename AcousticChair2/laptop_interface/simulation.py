"""Synthetic samples follow the same SensorSample path as serial telemetry."""

import time
import numpy as np
from PySide6.QtCore import QObject, QTimer, Signal
from .protocol import SensorSample


class Simulator(QObject):
    sample = Signal(object)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.timer = QTimer(self)
        self.timer.setInterval(40)
        self.timer.timeout.connect(self.tick)
        self.rng = np.random.default_rng()

    def start(self):
        self.started = time.monotonic()
        self.timer.start()

    def stop(self):
        self.timer.stop()

    def tick(self):
        t = time.monotonic() - self.started
        wave = np.sin(2 * np.pi * 0.2 * t)
        self.sample.emit(SensorSample(
            int(t * 1000), float(wave + self.rng.normal(0, 0.025)),
            float(12.4 + 0.3 * wave + self.rng.normal(0, 0.03)),
            float(10.8 + 0.2 * wave + self.rng.normal(0, 0.03)),
            float(11.2 + 0.25 * wave + self.rng.normal(0, 0.03)),
            float(68 + 2 * np.sin(t / 8)), 12.0))
