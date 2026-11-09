"""Desktop orchestration; serial I/O is delegated to SerialWorker."""

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QComboBox, QPushButton, QCheckBox, QLabel, QFileDialog, QMessageBox,
    QScrollArea, QSizePolicy, QTabWidget, QSpinBox,
)
from .protocol import parse_device_info, parse_device_state, start_all
from .recording import Recorder
from .sensor_plot import SensorPanel
from .serial_comm import SerialWorker, available_ports
from .simulation import Simulator
from .transducer_control import ZonePanel
from .tone_panel import TonePanel


class MainWindow(QMainWindow):
    def __init__(self, frequency_min=20, frequency_max=250):
        super().__init__()
        self.setWindowTitle("Acoustic Chair · Laptop Interface")
        self.resize(1100, 780)
        self.worker = None
        self.online = False
        self.device_info = None
        self.pcm_capabilities = None
        self.command_error = ""
        self.frequency_min = frequency_min
        self.frequency_max = frequency_max
        self.closing = False
        self.shutdown_complete = False
        self.recorder = Recorder()
        self.exported_count = 0
        self.simulator = Simulator(self)
        self.simulator.sample.connect(self.receive)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        self.setCentralWidget(scroll)
        content = QWidget()
        content.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)
        scroll.setWidget(content)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        connection = QGroupBox("Connection and recording")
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
        self.record_button = QPushButton("Start recording")
        self.record_button.clicked.connect(self.toggle_recording)
        self.export_button = QPushButton("Export CSV…")
        self.export_button.clicked.connect(self.export_csv)
        self.record_status = QLabel("0 recorded samples")
        grid.addWidget(self.ports, 0, 0)
        grid.addWidget(self.refresh_button, 0, 1)
        grid.addWidget(self.simulation, 0, 2)
        grid.addWidget(self.connect_button, 0, 3)
        grid.addWidget(self.connection_status, 1, 0, 1, 4)
        grid.addWidget(self.record_button, 2, 0)
        grid.addWidget(self.export_button, 2, 1)
        grid.addWidget(self.record_status, 2, 2, 1, 2)
        layout.addWidget(connection)

        self.controls = QGroupBox("Transducer control · requested settings")
        controls_layout = QVBoxLayout(self.controls)
        controls_layout.setContentsMargins(6, 6, 6, 6)
        controls_layout.setSpacing(4)
        self.zone_grid = QGridLayout()
        self.zone_grid.setVerticalSpacing(4)
        self.zones = []
        self.configure_zones(3, frequency_min, frequency_max)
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
        grid = QGridLayout(self.respiration)
        grid.addWidget(QLabel("A -> B -> C -> B -> A; updates apply at next zone"), 0, 0, 1, 4)
        self.respiration_fields = []
        for col, label in enumerate(("Zone", "Frequency (Hz)", "Amplitude (%)", "Duration (ms)")):
            grid.addWidget(QLabel(label), 1, col)
        for row, name in enumerate("ABC", 2):
            grid.addWidget(QLabel(name), row, 0)
            fields = []
            for col, (low, high, value) in enumerate(((frequency_min, frequency_max, 50), (0, 100, 0), (101, 600000, 2000)), 1):
                field = QSpinBox()
                field.setRange(low, high)
                field.setValue(value)
                grid.addWidget(field, row, col)
                fields.append(field)
            self.respiration_fields.append(fields)
        start = QPushButton("Start / Apply parameters")
        start.clicked.connect(self.start_respiration)
        grid.addWidget(start, 6, 1, 1, 2)
        stop = QPushButton("Stop loop")
        stop.clicked.connect(lambda: self.send_commands(["STOP_ALL"]))
        grid.addWidget(stop, 6, 3)
        self.pages.addTab(self.respiration, "Respiration loop")
        layout.addWidget(self.pages)
        self.tone = TonePanel(self)
        self.tone.play_requested.connect(self.start_tone)
        self.tone.stop_requested.connect(self.stop_tone)
        self.tone.changed.connect(self.update_controls)
        layout.addWidget(self.tone)
        self.sensors = SensorPanel()
        self.sensors.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)
        self.sensors.setMinimumHeight(200)
        layout.addWidget(self.sensors, 1)
        self.refresh_ports()
        self.update_controls()
        self.record_timer = QTimer(self)
        self.record_timer.setInterval(500)
        self.record_timer.timeout.connect(self.update_record_status)
        self.record_timer.start()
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
        if line.startswith("PCM_INFO,"):
            try:
                fields = line.split(",")
                if len(fields) != 4:
                    raise ValueError("Invalid PCM capabilities")
                enabled, capacity, block = map(int, fields[1:])
                if enabled == 1 and 1 <= block <= 256 and block <= capacity <= 8192:
                    self.pcm_capabilities = (capacity, block)
                else:
                    self.pcm_capabilities = None
            except ValueError:
                self.pcm_capabilities = None
            self.update_controls()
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
        self.record_button.setEnabled(self.online or self.recorder.active)
        ready = self.online and not self.simulation.isChecked()
        self.tone.set_connection(self.device_info if ready else None,
                                        self.pcm_capabilities if ready else None)
        for panel in self.zones:
            panel.setEnabled(panel.zone != self.tone.active_channel)
        self.start_all_button.setEnabled(not self.tone.busy)
        self.respiration.setEnabled(ready and self.device_info is not None and len(self.zones) >= 3 and not self.tone.busy)
        if self.device_info:
            for fields in self.respiration_fields:
                fields[0].setMaximum(min(self.frequency_max, self.device_info.max_frequency_hz))

    def start_respiration(self):
        for zone in self.zones:
            zone.cancel_pending_settings()
        self.send_commands(["RESP_START," + ",".join(str(f.value()) for row in self.respiration_fields for f in row)])

    def start_tone(self, request):
        if not self.worker or not self.online or self.device_info is None:
            self.tone.set_stream_state("Connect before playing debug audio", False, request.channel)
            return
        self.zones[request.channel - 1].cancel_pending_settings()
        self.worker.play_audio(request)

    def stop_tone(self):
        if self.worker:
            self.worker.stop_audio()

    def tone_state(self, message, active, channel):
        self.tone.set_stream_state(message, active, channel)
        if not active and self.online and self.worker:
            self.worker.send(["GET_STATUS"])

    def toggle_connection(self):
        if self.worker is not None or self.online:
            self.disconnect_device()
            return
        self.sensors.reset()
        self.device_info = None
        self.command_error = ""
        if self.simulation.isChecked():
            self.configure_zones(3, self.frequency_min, self.frequency_max)
            self.online = True
            self.connection_status.setText("SIMULATION · synthetic sensor data; no hardware connected")
            self.simulator.start()
        else:
            port = self.selected_port()
            if not port:
                self.connection_status.setText("Select or enter a serial port, or enable simulation.")
                return
            self.connection_status.setText(f"Connecting to {port}…")
            self.worker = SerialWorker(port, parent=self)
            self.worker.sample.connect(self.receive)
            self.worker.connected.connect(self.serial_connected)
            self.worker.problem.connect(self.connection_status.setText)
            self.worker.message.connect(self.device_message)
            self.worker.audio_state.connect(self.tone_state)
            self.worker.finished.connect(self.serial_finished)
            self.worker.start()
        self.update_controls()

    def serial_connected(self):
        if self.worker and not self.worker.stopping.is_set():
            self.online = True
            self.connection_status.setText(f"Connected · {self.worker.port} · 115200 baud")
            self.update_controls()
            # Reconnection never restarts actuators automatically.
            self.handshake_timer.start()
            self.send_commands(["STOP_ALL", "INFO", "GET_STATUS", "PCM_INFO"])

    def disconnect_device(self):
        self.handshake_timer.stop()
        self.simulator.stop()
        self.online = False
        self.device_info = None
        self.pcm_capabilities = None
        self.recorder.active = False
        self.record_button.setText("Start recording")
        self.sensors.reset()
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

    def receive(self, sample):
        if not self.online:
            return
        self.sensors.receive(sample)
        try:
            self.recorder.append(sample, "simulation" if self.simulation.isChecked() else "serial")
        except OSError as exc:
            self.recorder.active = False
            self.record_button.setText("Start recording")
            self.connection_status.setText(f"Recording stopped: {exc}")

    def toggle_recording(self):
        self.recorder.active = not self.recorder.active
        self.record_button.setText("Stop recording" if self.recorder.active else "Start recording")
        self.update_record_status()

    def update_record_status(self):
        self.record_status.setText(f"{'Recording · ' if self.recorder.active else ''}"
                                   f"{self.recorder.count} samples (this session)")

    def export_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "Export recorded samples", "chair_sensors.csv",
                                             "CSV files (*.csv)")
        if not path:
            return False
        try:
            self.recorder.export(path)
        except OSError as exc:
            QMessageBox.warning(self, "Export failed", str(exc))
            return False
        self.exported_count = self.recorder.count
        return True

    def shutdown(self):
        """Finish conversion/serial threads and callbacks before Qt teardown."""
        if self.shutdown_complete:
            return
        self.shutdown_complete = True
        self.closing = True
        self.online = False
        self.record_timer.stop()
        self.handshake_timer.stop()
        self.simulator.stop()
        for panel in self.zones:
            panel.cancel_pending_settings()
        if self.worker:
            self.worker.stop()
            self.worker.wait()
            self.worker.deleteLater()
            self.worker = None
        self.sensors.shutdown()
        self.recorder.active = False
        self.recorder.close()

    def closeEvent(self, event):
        if self.shutdown_complete:
            event.accept()
            return
        if not self.closing and self.recorder.count > self.exported_count:
            result = QMessageBox.question(
                self, "Unexported recording", "Export recorded samples before closing?",
                QMessageBox.StandardButton.Save | QMessageBox.StandardButton.Discard
                | QMessageBox.StandardButton.Cancel, QMessageBox.StandardButton.Save)
            if result == QMessageBox.StandardButton.Cancel:
                event.ignore()
                return
            if result == QMessageBox.StandardButton.Save and not self.export_csv():
                event.ignore()
                return
        self.closing = True
        self.disconnect_device()
        if self.worker:
            event.ignore()
            return
        self.shutdown()
        event.accept()
