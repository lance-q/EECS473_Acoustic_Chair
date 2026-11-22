"""Desktop orchestration; serial I/O is delegated to SerialWorker."""

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QComboBox, QPushButton, QCheckBox, QLabel,
    QScrollArea, QSizePolicy, QTabWidget, QSpinBox, QSlider, QDoubleSpinBox,
)
from .protocol import (
    parse_device_info, parse_device_state, start_all, breath_timing, respiration_start,
)
from .serial_comm import SerialWorker, available_ports
from .transducer_control import ZonePanel
from .sensing import SensingPanel


class MainWindow(QMainWindow):
    def __init__(self, frequency_min=20, frequency_max=250, show_raw=False):
        super().__init__()
        self.setWindowTitle("Acoustic Chair · Laptop Interface")
        self.resize(1100, 780)
        self.worker = None
        self.online = False
        self.device_info = None
        self.command_error = ""
        self.frequency_min = frequency_min
        self.frequency_max = frequency_max
        self.closing = False
        self.shutdown_complete = False
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        self.setCentralWidget(scroll)
        content = QWidget()
        content.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)
        scroll.setWidget(content)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        connection = QGroupBox("Connection")
        grid = QGridLayout(connection)
        grid.setContentsMargins(6, 6, 6, 6)
        grid.setVerticalSpacing(4)
        self.ports = QComboBox()
        self.ports.setEditable(True)
        self.ports.setMinimumWidth(260)
        self.refresh_button = QPushButton("Refresh ports")
        self.refresh_button.clicked.connect(self.refresh_ports)
        self.simulation = QCheckBox("Simulation mode")
        self.connect_button = QPushButton("Connect")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.connection_status = QLabel("Disconnected")
        self.connection_status.setWordWrap(True)
        grid.addWidget(self.ports, 0, 0)
        grid.addWidget(self.refresh_button, 0, 1)
        grid.addWidget(self.simulation, 0, 2)
        grid.addWidget(self.connect_button, 0, 3)
        grid.addWidget(self.connection_status, 1, 0, 1, 4)
        layout.addWidget(connection)

        self.controls = QGroupBox("Transducer control · requested settings")
        controls_layout = QVBoxLayout(self.controls)
        controls_layout.setContentsMargins(6, 6, 6, 6)
        controls_layout.setSpacing(4)
        self.zone_grid = QGridLayout()
        self.zone_grid.setVerticalSpacing(4)
        self.zones = []
        self.configure_zones(4, frequency_min, frequency_max)
        controls_layout.addLayout(self.zone_grid)
        buttons = QHBoxLayout()
        self.start_all_button = QPushButton("Start all enabled zones")
        self.start_all_button.clicked.connect(self.start_zones)
        self.stop_all_button = QPushButton("Stop all zones")
        self.stop_all_button.clicked.connect(lambda: self.send_commands(["STOP_ALL"]))
        self.status_button = QPushButton("Get device status")
        self.status_button.clicked.connect(lambda: self.send_commands(["GET_STATUS"]))
        for button in (self.start_all_button, self.stop_all_button, self.status_button):
            buttons.addWidget(button)
        controls_layout.addLayout(buttons)
        self.command_status = QLabel("Connect to read the device's transducer count and limits.")
        self.command_status.setWordWrap(True)
        controls_layout.addWidget(self.command_status)
        self.pages = QTabWidget()
        self.pages.addTab(self.controls, "Manual control")
        self.respiration = QWidget()
        respiration_layout = QVBoxLayout(self.respiration)
        intro = QLabel("Smooth sweep: the strongest point glides A -> D while inhaling and "
                       "D -> A while exhaling, so neighbouring zones overlap. "
                       "Apply updates a running loop without restarting it.")
        intro.setWordWrap(True)
        respiration_layout.addWidget(intro)
        # Rhythm: each control is a slider plus an editable spin box, like the manual page.
        rhythm = QGridLayout()
        self.respiration_rhythm_sliders = []
        self.respiration_rate = self.add_respiration_control(
            rhythm, 0, "Breathing rate (/min)", 2.0, 20.0, 6.0, 1)
        self.respiration_inhale = self.add_respiration_control(
            rhythm, 1, "Inhale share of breath (%)", 20, 80, 40, 0)
        self.respiration_pause = self.add_respiration_control(
            rhythm, 2, "Pause after exhale (% of cycle)", 0, 50, 0, 0)
        self.respiration_width = self.add_respiration_control(
            rhythm, 3, "Overlap width (zones)", 0.5, 4.0, 1.5, 1)
        respiration_layout.addLayout(rhythm)
        self.respiration_timing = QLabel()
        respiration_layout.addWidget(self.respiration_timing)
        for control in (self.respiration_rate, self.respiration_inhale,
                        self.respiration_pause):
            control.valueChanged.connect(self.update_respiration_timing)
        # Per zone: peak frequency and amplitude when the sweep is centred on it.
        # Preset: 50 Hz, 20 % amplitude.
        grid = QGridLayout()
        self.respiration_fields = []
        self.respiration_sliders = []
        grid.addWidget(QLabel("Zone"), 0, 0)
        for index, label in enumerate(("Frequency (Hz)", "Peak amplitude (%)")):
            grid.addWidget(QLabel(label), 0, 1 + 2 * index, 1, 2)
        presets = ((frequency_min, frequency_max, min(max(50, frequency_min), frequency_max)),
                   (0, 100, 20))
        for row, name in enumerate("ABCD", 1):
            grid.addWidget(QLabel(name), row, 0)
            fields, sliders = [], []
            for index, (low, high, value) in enumerate(presets):
                slider = QSlider(Qt.Orientation.Horizontal)
                slider.setRange(low, high)
                field = QSpinBox()
                field.setRange(low, high)
                slider.valueChanged.connect(field.setValue)
                field.valueChanged.connect(slider.setValue)
                field.setValue(value)
                grid.addWidget(slider, row, 1 + 2 * index)
                grid.addWidget(field, row, 2 + 2 * index)
                fields.append(field)
                sliders.append(slider)
            self.respiration_fields.append(fields)
            self.respiration_sliders.append(sliders)
        respiration_layout.addLayout(grid)
        respiration_buttons = QHBoxLayout()
        start = QPushButton("Start / Apply parameters")
        start.clicked.connect(self.start_respiration)
        stop = QPushButton("Stop loop")
        stop.clicked.connect(lambda: self.send_commands(["STOP_ALL"]))
        respiration_buttons.addWidget(start)
        respiration_buttons.addWidget(stop)
        respiration_layout.addLayout(respiration_buttons)
        self.update_respiration_timing()
        self.pages.addTab(self.respiration, "Respiration loop")
        layout.addWidget(self.pages)
        self.sensing = SensingPanel(self, show_raw=show_raw)
        layout.addWidget(self.sensing)
        self.refresh_ports()
        self.update_controls()
        self.handshake_timer = QTimer(self)
        self.handshake_timer.setSingleShot(True)
        self.handshake_timer.setInterval(3000)
        self.handshake_timer.timeout.connect(self.handshake_timeout)

    def configure_zones(self, count, minimum, maximum):
        if count != len(self.zones):
            for panel in self.zones:
                panel.cancel_pending_settings()
                self.zone_grid.removeWidget(panel)
                panel.deleteLater()
            self.zones = []
            for index in range(count):
                panel = ZonePanel(index + 1, minimum, maximum)
                panel.commands.connect(self.send_commands)
                self.zones.append(panel)
                self.zone_grid.addWidget(panel, index // 2, index % 2)
        else:
            for panel in self.zones:
                # Range changes may clamp the current value; do not send commands
                # just because the device reported different limits.
                panel.frequency.blockSignals(True)
                panel.frequency_slider.blockSignals(True)
                panel.frequency.setRange(minimum, maximum)
                panel.frequency_slider.setRange(minimum, maximum)
                panel.frequency_slider.setValue(panel.frequency.value())
                panel.frequency.blockSignals(False)
                panel.frequency_slider.blockSignals(False)

    def handshake_timeout(self):
        if self.online and self.device_info is None and not self.simulation.isChecked():
            self.command_status.setText("No firmware INFO reply. Flash the linked firmware and check the serial port.")

    def device_message(self, line):
        if not self.online:
            return
        if line.startswith("INFO,"):
            try:
                info = parse_device_info(line)
            except ValueError:
                self.command_status.setText("Ignored malformed device capabilities.")
                return
            self.device_info = info
            maximum = min(self.frequency_max, info.max_frequency_hz)
            self.configure_zones(info.transducer_count, min(self.frequency_min, maximum), maximum)
            self.handshake_timer.stop()
            self.command_status.setText(f"Ready · {info.transducer_count} transducers · up to {maximum} Hz")
            self.update_controls()
        elif line.startswith("STATE,"):
            try:
                count, mask = parse_device_state(line)
                if self.device_info is None or count != len(self.zones):
                    raise ValueError("State does not match device capabilities")
            except ValueError:
                self.command_status.setText("Ignored malformed or unexpected device state.")
                return
            for index, zone in enumerate(self.zones):
                zone.set_running(bool(mask & (1 << index)), confirmed=True)
            summary = f"Device reports {mask.bit_count()} of {count} transducers running."
            self.command_status.setText(f"{self.command_error} · {summary}" if self.command_error else summary)
        elif line.startswith("ERR"):
            self.command_error = f"Device rejected command: {line}"
            self.command_status.setText(self.command_error)
        elif line != "OK":
            self.command_status.setText(line)

    def refresh_ports(self):
        previous = self.selected_port()
        self.ports.clear()
        try:
            for device, label in available_ports():
                self.ports.addItem(label, device)
        except OSError as exc:
            self.connection_status.setText(f"Port scan failed: {exc}")
        if previous:
            index = self.ports.findData(previous)
            if index >= 0:
                self.ports.setCurrentIndex(index)
            else:
                self.ports.setEditText(previous)

    def selected_port(self):
        if self.ports.currentText() == self.ports.itemText(self.ports.currentIndex()):
            return self.ports.currentData() or self.ports.currentText().strip()
        return self.ports.currentText().strip()

    def update_controls(self):
        busy = self.worker is not None or self.online
        for widget in (self.ports, self.refresh_button, self.simulation):
            widget.setEnabled(not busy)
        self.connect_button.setText("Disconnect" if busy else "Connect")
        self.controls.setEnabled(self.online and
                                 (self.simulation.isChecked() or self.device_info is not None))
        ready = self.online and not self.simulation.isChecked()
        self.respiration.setEnabled(ready and self.device_info is not None and len(self.zones) >= 4)
        if self.device_info:
            maximum = min(self.frequency_max, self.device_info.max_frequency_hz)
            for fields, sliders in zip(self.respiration_fields, self.respiration_sliders):
                fields[0].setMaximum(maximum)
                sliders[0].setMaximum(maximum)

    def add_respiration_control(self, layout, row, label, low, high, value, decimals):
        """Slider plus editable spin box; decimals > 0 uses a fractional spin box."""
        scale = 10 ** decimals
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(round(low * scale), round(high * scale))
        if decimals:
            spin = QDoubleSpinBox()
            spin.setDecimals(decimals)
            spin.setSingleStep(1 / scale)
            slider.valueChanged.connect(lambda v: spin.setValue(v / scale))
        else:
            spin = QSpinBox()
            slider.valueChanged.connect(spin.setValue)
        spin.setRange(low, high)
        spin.valueChanged.connect(lambda v: slider.setValue(round(v * scale)))
        spin.setValue(value)
        layout.addWidget(QLabel(label), row, 0)
        layout.addWidget(slider, row, 1)
        layout.addWidget(spin, row, 2)
        self.respiration_rhythm_sliders.append(slider)
        return spin

    def respiration_breath_timing(self):
        return breath_timing(self.respiration_rate.value(), self.respiration_inhale.value(),
                             self.respiration_pause.value())

    def update_respiration_timing(self):
        try:
            timing = self.respiration_breath_timing()
        except ValueError as exc:
            self.respiration_timing.setText(str(exc))
            return
        self.respiration_timing.setText(
            f"Inhale {timing.inhale_ms / 1000:.1f} s · Exhale {timing.exhale_ms / 1000:.1f} s"
            f" · Pause {timing.pause_ms / 1000:.1f} s · Cycle {timing.period_ms / 1000:.1f} s")

    def start_respiration(self):
        try:
            command = respiration_start(
                self.respiration_breath_timing(), self.respiration_width.value(),
                [(frequency.value(), amplitude.value())
                 for frequency, amplitude in self.respiration_fields])
        except ValueError as exc:
            self.command_status.setText(f"Respiration settings not sent: {exc}")
            return
        for zone in self.zones:
            zone.cancel_pending_settings()
        self.send_commands([command])

    def toggle_connection(self):
        if self.worker is not None or self.online:
            self.disconnect_device()
            return
        self.device_info = None
        self.sensing.reset()
        self.command_error = ""
        if self.simulation.isChecked():
            self.configure_zones(4, self.frequency_min, self.frequency_max)
            self.online = True
            self.connection_status.setText("SIMULATION · control preview; no hardware connected")
        else:
            port = self.selected_port()
            if not port:
                self.connection_status.setText("Select or enter a serial port, or enable simulation.")
                return
            self.connection_status.setText(f"Connecting to {port}…")
            self.worker = SerialWorker(port, parent=self)
            self.worker.sensor.connect(self.receive_sensor)
            self.worker.connected.connect(self.serial_connected)
            self.worker.problem.connect(self.connection_status.setText)
            self.worker.message.connect(self.device_message)
            self.worker.finished.connect(self.serial_finished)
            self.worker.start()
        self.update_controls()

    def serial_connected(self):
        if self.worker and not self.worker.stopping.is_set():
            self.online = True
            self.connection_status.setText(f"Control + sensing · {self.worker.port} · {self.worker.baudrate} baud")
            self.update_controls()
            # Reconnection never restarts actuators automatically.
            self.handshake_timer.start()
            self.send_commands(["STOP_ALL", "INFO", "GET_STATUS"])

    def disconnect_device(self):
        self.handshake_timer.stop()
        self.online = False
        self.sensing.reset()
        self.device_info = None
        for zone in self.zones:
            zone.cancel_pending_settings()
            zone.set_running(False)
        if self.worker:
            self.connection_status.setText("Disconnecting; requesting STOP_ALL…")
            self.worker.stop()
        else:
            self.connection_status.setText("Disconnected")
        self.update_controls()

    def serial_finished(self):
        if self.shutdown_complete:
            return
        worker = self.worker
        self.worker = None
        message = self.connection_status.text()
        self.disconnect_device()
        if message.startswith("Serial connection ended") or message.startswith("Command queue"):
            self.connection_status.setText(message)
        if worker:
            worker.wait()
            worker.deleteLater()
        if self.closing:
            QTimer.singleShot(0, self.close)

    def send_commands(self, commands):
        if not self.online:
            return
        simulated = self.simulation.isChecked()
        actions = {command.split(",")[0] for command in commands}
        if not simulated and self.device_info is None and actions & {"SET_ZONE", "START", "START_ALL"}:
            return
        self.command_error = ""
        wire_commands = list(commands)
        if not simulated and actions & {"SET_ZONE", "START", "STOP", "START_ALL", "STOP_ALL"}:
            if "GET_STATUS" not in actions:
                wire_commands.append("GET_STATUS")
        if not simulated and (not self.worker or not self.worker.send(wire_commands)):
            return
        self.command_status.setText(("SIMULATED: " if simulated else "Queued (unconfirmed): ")
                                   + " · ".join(commands))
        for command in commands:
            fields = command.split(",")
            if fields[0] == "STOP_ALL":
                for zone in self.zones:
                    zone.cancel_pending_settings()
                    zone.set_running(False)
            elif fields[0] == "START_ALL":
                for zone in self.zones:
                    zone.set_running(str(zone.zone) in fields[1:], simulated)
            elif fields[0] in ("START", "STOP"):
                self.zones[int(fields[1]) - 1].set_running(fields[0] == "START", simulated)

    def start_zones(self):
        enabled = [z for z in self.zones if z.enabled.isChecked()]
        if enabled:
            for zone in enabled:
                zone.cancel_pending_settings()
            self.send_commands([z.settings_command() for z in enabled]
                               + [start_all([z.zone for z in enabled])])

    def receive_sensor(self, row):
        if self.online and not self.simulation.isChecked():
            self.sensing.receive(row)

    def shutdown(self):
        """Finish conversion/serial threads and callbacks before Qt teardown."""
        if self.shutdown_complete:
            return
        self.shutdown_complete = True
        self.closing = True
        self.online = False
        self.handshake_timer.stop()
        self.sensing.shutdown()
        for panel in self.zones:
            panel.cancel_pending_settings()
        if self.worker:
            self.worker.stop()
            self.worker.wait()
            self.worker.deleteLater()
            self.worker = None

    def closeEvent(self, event):
        if self.shutdown_complete:
            event.accept()
            return
        self.closing = True
        self.disconnect_device()
        if self.worker:
            event.ignore()
            return
        self.shutdown()
        event.accept()
