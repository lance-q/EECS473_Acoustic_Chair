"""Closed-loop mode widgets; the shared SerialWorker remains the only port owner."""

import time

from PySide6.QtCore import QTimer, Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QFormLayout, QHBoxLayout, QLabel, QPushButton,
    QSpinBox, QDoubleSpinBox, QCheckBox, QComboBox,
)

from .breathing_guidance import GuidanceController, GuidanceSettings


class ClosedLoopPanel(QWidget):
    commands = Signal(object)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.controller = GuidanceController()
        self.available = self.supported = False
        self.max_frequency = 250
        layout = QVBoxLayout(self)
        description = QLabel(
            "Follow your breathing, then gently slow the upwards/downwards sweep. "
            "Learning: a 30-second observation window; brief interruptions are tolerated. "
            "If phase/rate checks are not ready by 60 seconds, learning stops with an explanation. "
            "After at least 5 minutes of guidance, a target within ±1 breath/min for 3 minutes "
            "with consistent breaths triggers a 60-second fade. The session limit also stops playback. "
            "During movement, poor data or held rate estimates, the last learned rhythm continues "
            "and automatic adaptation pauses. "
            "This mode does not classify sleep stages. Breathe comfortably; do not force deeper breaths.")
        description.setWordWrap(True)
        layout.addWidget(description)
        self.settings_widget = QWidget()
        form = QFormLayout(self.settings_widget)
        self.target = QDoubleSpinBox()
        self.target.setRange(6, 10)
        self.target.setSingleStep(.5)
        self.target.setValue(8)
        self.target.setSuffix(" breaths/min")
        self.amplitude = QSpinBox()
        self.amplitude.setRange(0, 100)
        self.amplitude.setValue(20)
        self.amplitude.setSuffix(" %")
        self.frequency = QSpinBox()
        self.frequency.setRange(1, self.max_frequency)
        self.frequency.setValue(50)
        self.frequency.setSuffix(" Hz")
        self.duration = QSpinBox()
        self.duration.setRange(5, 60)
        self.duration.setValue(20)
        self.duration.setSuffix(" minutes")
        self.reverse = QCheckBox("Highest channel number is physically lowest")
        self.polarity = QComboBox()
        self.polarity.addItem("FSR rises on inhalation", 1)
        self.polarity.addItem("FSR falls on inhalation", -1)
        for label, field in (("Target rate", self.target), ("Starting intensity", self.amplitude),
                             ("Carrier frequency", self.frequency), ("Session limit", self.duration),
                             ("Sensor direction", self.polarity), ("Channel order", self.reverse)):
            form.addRow(label, field)
        layout.addWidget(self.settings_widget)
        self.order = QLabel()
        self.order.setWordWrap(True)
        layout.addWidget(self.order)
        buttons = QHBoxLayout()
        self.start_button = QPushButton("Start learning")
        self.stop_button = QPushButton("Stop guidance")
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.stop)
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.stop_button)
        layout.addLayout(buttons)
        self.status = QLabel("Connect to firmware to enable closed-loop guidance.")
        self.status.setWordWrap(True)
        self.metrics = QLabel("Measured: —   Guide: —   Intensity: —")
        self.quality = QLabel("Signal: waiting for fresh rate and phase estimates")
        self.quality.setWordWrap(True)
        layout.addWidget(self.status)
        layout.addWidget(self.metrics)
        layout.addWidget(self.quality)
        layout.addStretch()
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.configure(False, False, 0, 250)

    def configure(self, connected, supported, count, maximum):
        """Apply negotiated firmware capabilities without opening another port."""
        self.available = connected and supported and count >= 2
        self.supported = supported
        self.max_frequency = maximum
        self.frequency.setMaximum(maximum)
        self.order.setText(f"Sweep uses all {count} outputs in channel order. "
                           "Check the physical bottom-to-top order before starting.")
        if not self.available and self.controller.active:
            self.cancel("Connection or firmware capability lost")
        if not self.controller.active:
            if connected and not supported:
                self.status.setText("Closed-loop support not confirmed. Flash firmware with GUIDE support.")
            elif connected and count < 2:
                self.status.setText("At least two transducer outputs are required.")
        self._buttons()

    def _buttons(self):
        self.start_button.setEnabled(self.available and not self.controller.active)
        self.stop_button.setEnabled(self.controller.active)
        self.settings_widget.setEnabled(not self.controller.active)

    def start(self):
        if not self.available or self.controller.active:
            return
        settings = GuidanceSettings(target_bpm=self.target.value(),
                                    amplitude_percent=self.amplitude.value(),
                                    frequency_hz=self.frequency.value(),
                                    reverse=self.reverse.isChecked(),
                                    polarity=self.polarity.currentData(),
                                    session_minutes=self.duration.value())
        commands = self.controller.start(settings, time.monotonic())
        self.commands.emit(commands)
        self._buttons()
        self.tick()

    def stop(self):
        commands = self.controller.stop()
        if commands:
            self.commands.emit(commands)
        self._buttons()
        self.render()

    def cancel(self, reason="Stopped"):
        """Cancel locally; the caller sends STOP_ALL or closes the shared worker."""
        self.controller.stop(reason)
        self._buttons()
        self.render()

    def receive(self, row):
        self.controller.feed(row, time.monotonic())

    def receive_rate(self, rate):
        self.controller.update_rate(rate.bpm if rate is not None else None,
                                    time.monotonic(), held=rate.held if rate is not None else True)

    def device_message(self, line):
        if line == "GUIDE,ACTIVE":
            self.controller.acknowledge(time.monotonic())
        elif line.startswith("ERR guide") and self.controller.active:
            self.stop()
            self.status.setText("Firmware stopped or rejected guidance; restart after checking the connection.")

    def tick(self):
        commands = self.controller.tick(time.monotonic())
        if commands:
            self.commands.emit(commands)
        self._buttons()
        self.render()

    def render(self):
        c = self.controller
        if c.active or c.stage != "Idle":
            elapsed = max(0, time.monotonic() - c.started) if c.active else 0
            text = f"{c.stage}"
            if c.stage == "Learning":
                text += (f" · {elapsed:.0f} s elapsed · {c.settings.learning_seconds:.0f} s observation window"
                         f" · {c.learning_limit:.0f} s limit · outputs OFF")
            if c.sensor is not None:
                text += f" · using FSR{c.sensor + 1}"
            if c.reason:
                text += f" · {c.reason}"
            self.status.setText(text)
        measured = f"{c.measured_bpm:.1f}" if c.measured_bpm is not None else "—"
        if c.rate_is_held and c.measured_bpm is not None:
            measured += " (last confirmed)"
        guide = f"{c.guide_bpm:.1f}" if c.guide_bpm is not None else "—"
        self.metrics.setText(f"Measured: {measured} /min   Guide: {guide} /min   Intensity: {c.intensity:.0f}%")
        if c.active and c.device_started:
            self.quality.setText(c.tracking_status if c.phase_lost_at is not None else
                                 "Signal: tracking fresh rate and phase. " + c.tracking_status)
        elif c.device_started:
            self.quality.setText(c.stage)
        else:
            self.quality.setText(c.learning_status)

    def shutdown(self):
        self.timer.stop()
        self.cancel("Stopped")
