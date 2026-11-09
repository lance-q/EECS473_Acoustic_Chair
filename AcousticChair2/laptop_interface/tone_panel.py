"""Python-generated sine samples streamed to the DAC through PCM."""
from math import gcd
import numpy as np
from PySide6.QtCore import Signal
from PySide6.QtWidgets import QGroupBox, QGridLayout, QComboBox, QSpinBox, QPushButton, QLabel
from .pcm_stream import AudioRequest


def sine_codes(rate, frequency, percent, peak):
    if not 1 <= frequency < rate / 2 or not 0 <= percent <= 100 or not 1 <= peak <= 2047:
        raise ValueError("Invalid sine parameters")
    # An integer number of periods makes repeated buffers phase-continuous.
    count = rate // gcd(rate, frequency)
    phase = 2 * np.pi * frequency * np.arange(count) / rate
    samples = np.rint(2048 + peak * percent / 100 * np.sin(phase)).astype(np.uint16)
    samples.flags.writeable = False
    return samples


class TonePanel(QGroupBox):
    play_requested = Signal(object)
    stop_requested = Signal()
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__("Python sine generator → DAC", parent)
        self.info = self.capabilities = None
        self.busy = False
        self.active_channel = None
        layout = QGridLayout(self)
        self.channel = QComboBox()
        self.frequency = QSpinBox()
        self.frequency.setRange(1, 250)
        self.frequency.setValue(50)
        self.frequency.setSuffix(" Hz")
        self.amplitude = QSpinBox()
        self.amplitude.setRange(0, 100)
        self.amplitude.setValue(20)
        self.amplitude.setSuffix("%")
        self.play_button = QPushButton("Start sine")
        self.stop_button = QPushButton("Stop sine")
        self.status = QLabel("Connect to PCM-capable firmware. Stop before changing settings.")
        self.status.setWordWrap(True)
        for column, (label, widget) in enumerate((("Channel", self.channel), ("Frequency", self.frequency), ("Amplitude", self.amplitude))):
            layout.addWidget(QLabel(label), 0, column * 2)
            layout.addWidget(widget, 0, column * 2 + 1)
        layout.addWidget(self.play_button, 1, 0)
        layout.addWidget(self.stop_button, 1, 1)
        layout.addWidget(self.status, 1, 2, 1, 4)
        self.play_button.clicked.connect(self.play)
        self.stop_button.clicked.connect(self.stop_requested.emit)
        self.refresh()

    def set_connection(self, info, capabilities):
        self.info, self.capabilities = info, capabilities
        count = info.transducer_count if info else 0
        if self.channel.count() != count:
            self.channel.clear()
            for i in range(1, count + 1):
                self.channel.addItem(f"Transducer {i}", i)
        if info:
            self.frequency.setMaximum(min(info.max_frequency_hz, (info.sample_rate_hz - 1) // 2))
        else:
            self.busy = False
            self.active_channel = None
        self.refresh()

    def refresh(self):
        ready = self.info is not None and self.capabilities is not None
        self.play_button.setEnabled(ready and not self.busy)
        self.stop_button.setEnabled(self.busy)
        for widget in (self.channel, self.frequency, self.amplitude):
            widget.setEnabled(not self.busy)

    def play(self):
        if not self.play_button.isEnabled():
            return
        info = self.info
        samples = sine_codes(info.sample_rate_hz, self.frequency.value(), self.amplitude.value(), info.max_amplitude_code)
        capacity, block = self.capabilities
        channel = self.channel.currentData()
        self.set_stream_state(f"Starting {self.frequency.value()} Hz sine…", True, channel)
        self.play_requested.emit(AudioRequest(samples, channel, info.sample_rate_hz, True, capacity, block))

    def set_stream_state(self, message, active, channel):
        self.busy = active
        self.active_channel = channel if active else None
        self.status.setText(message)
        self.refresh()
        self.changed.emit()
