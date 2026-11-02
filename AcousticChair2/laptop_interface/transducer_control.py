"""Four-zone requested state and widgets; no hardware state is inferred."""

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QCheckBox, QGroupBox, QGridLayout, QLabel, QPushButton, QSlider, QSpinBox,
)
from .protocol import set_zone, zone_command


class ZonePanel(QGroupBox):
    commands = Signal(object)

    def __init__(self, zone: int, minimum: int, maximum: int):
        super().__init__(f"Zone {zone} · 3 transducers")
        self.zone = zone
        self.running = False
        layout = QGridLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setVerticalSpacing(4)
        self.enabled = QCheckBox("Enabled")
        self.enabled.setChecked(True)
        layout.addWidget(self.enabled, 0, 0)
        self.state = QLabel("Stopped")
        layout.addWidget(self.state, 0, 1, 1, 2)
        self.frequency, self.frequency_slider = self.add_parameter(
            layout, 1, "Frequency (Hz)", minimum, maximum, min(max(120, minimum), maximum))
        self.amplitude, self.amplitude_slider = self.add_parameter(
            layout, 2, "Amplitude (%)", 0, 100, 0)
        self.start_button = QPushButton("Start")
        self.stop_button = QPushButton("Stop")
        layout.addWidget(self.start_button, 3, 1)
        layout.addWidget(self.stop_button, 3, 2)
        self.debounce = QTimer(self)
        self.debounce.setSingleShot(True)
        self.debounce.setInterval(150)
        self.debounce.timeout.connect(self.apply_settings)
        self.frequency.valueChanged.connect(self.schedule_settings)
        self.amplitude.valueChanged.connect(self.schedule_settings)
        self.enabled.toggled.connect(self.enable_changed)
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.stop)

    @staticmethod
    def add_parameter(layout, row, label, low, high, value):
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(low, high)
        spin = QSpinBox()
        spin.setRange(low, high)
        slider.valueChanged.connect(spin.setValue)
        spin.valueChanged.connect(slider.setValue)
        spin.setValue(value)
        layout.addWidget(QLabel(label), row, 0)
        layout.addWidget(slider, row, 1)
        layout.addWidget(spin, row, 2)
        return spin, slider

    def settings_command(self):
        return set_zone(self.zone, self.frequency.value(), self.amplitude.value())

    def schedule_settings(self):
        if self.enabled.isChecked():
            self.debounce.start()

    def apply_settings(self):
        self.commands.emit([self.settings_command()])

    def enable_changed(self, enabled):
        for widget in (self.frequency, self.frequency_slider, self.amplitude,
                       self.amplitude_slider, self.start_button):
            widget.setEnabled(enabled)
        if not enabled:
            self.stop()

    def set_running(self, running, simulated=False):
        self.running = running
        self.state.setText(("Simulated running" if simulated else "Start requested")
                           if running else "Stopped / stop requested")

    def start(self):
        if self.enabled.isChecked():
            self.debounce.stop()
            self.commands.emit([self.settings_command(), zone_command("START", self.zone)])

    def stop(self):
        self.debounce.stop()
        self.commands.emit([zone_command("STOP", self.zone)])
