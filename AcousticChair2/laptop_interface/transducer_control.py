"""One control panel per independently driven transducer output."""

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QCheckBox, QGroupBox, QGridLayout, QLabel, QPushButton, QSlider, QSpinBox,
)
from .protocol import set_zone, zone_command


class ZonePanel(QGroupBox):
    commands = Signal(object)
    SETTINGS_INTERVAL_MS = 33

    def __init__(self, zone: int, minimum: int, maximum: int):
        super().__init__(f"Transducer {zone}")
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
            layout, 1, "Frequency (Hz)", minimum, maximum, min(max(50, minimum), maximum))
        self.amplitude, self.amplitude_slider = self.add_parameter(
            layout, 2, "Amplitude (%)", 0, 100, 0)
        self.start_button = QPushButton("Start")
        self.stop_button = QPushButton("Stop")
        layout.addWidget(self.start_button, 3, 1)
        layout.addWidget(self.stop_button, 3, 2)
        self.settings_pending = False
        self.settings_timer = QTimer(self)
        self.settings_timer.setSingleShot(True)
        self.settings_timer.setInterval(self.SETTINGS_INTERVAL_MS)
        self.settings_timer.timeout.connect(self.flush_settings)
        self.frequency.valueChanged.connect(self.schedule_settings)
        self.amplitude.valueChanged.connect(self.schedule_settings)
        self.frequency_slider.sliderReleased.connect(self.flush_settings)
        self.amplitude_slider.sliderReleased.connect(self.flush_settings)
        self.enabled.toggled.connect(self.enable_changed)
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.stop)

    @staticmethod
    def add_parameter(layout, row, label, low, high, value):
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(low, high)
        slider.setTracking(True)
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
        """Send immediately, then coalesce drag events at about 30 updates/sec."""
        if self.enabled.isChecked():
            self.settings_pending = True
            if not self.settings_timer.isActive():
                self.flush_settings()

    def flush_settings(self):
        """Send the latest values on each timer tick and on slider release."""
        if self.settings_pending:
            self.settings_pending = False
            self.settings_timer.start()
            self.commands.emit([self.settings_command()])

    def cancel_pending_settings(self):
        """Discard deferred updates when stopping or changing connections."""
        self.settings_timer.stop()
        self.settings_pending = False

    def enable_changed(self, enabled):
        for widget in (self.frequency, self.frequency_slider, self.amplitude,
                       self.amplitude_slider, self.start_button):
            widget.setEnabled(enabled)
        if not enabled:
            self.stop()

    def set_running(self, running, simulated=False, confirmed=False):
        self.running = running
        if simulated:
            text = "Simulated running" if running else "Simulated stopped"
        elif confirmed:
            text = "Running (device)" if running else "Stopped (device)"
        else:
            text = "Start requested" if running else "Stopped / stop requested"
        self.state.setText(text)

    def start(self):
        if self.enabled.isChecked():
            self.cancel_pending_settings()
            self.commands.emit([self.settings_command(), zone_command("START", self.zone)])

    def stop(self):
        self.cancel_pending_settings()
        self.commands.emit([zone_command("STOP", self.zone)])
