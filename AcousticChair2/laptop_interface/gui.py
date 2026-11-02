"""Desktop orchestration; serial I/O is delegated to SerialWorker."""

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QComboBox, QPushButton, QCheckBox, QLabel, QFileDialog, QMessageBox,
    QScrollArea, QSizePolicy,
)
from .protocol import start_all
from .recording import Recorder
from .sensor_plot import SensorPanel
from .serial_comm import SerialWorker, available_ports
from .simulation import Simulator
from .transducer_control import ZonePanel


class MainWindow(QMainWindow):
    def __init__(self, frequency_min=20, frequency_max=250):
        super().__init__()
        self.setWindowTitle("Acoustic Chair · Laptop Interface")
        self.resize(1100, 780)
        self.worker = None
        self.online = False
        self.closing = False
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
        zone_grid = QGridLayout()
        zone_grid.setVerticalSpacing(4)
        self.zones = []
        for index in range(4):
            panel = ZonePanel(index + 1, frequency_min, frequency_max)
            panel.commands.connect(self.send_commands)
            self.zones.append(panel)
            zone_grid.addWidget(panel, index // 2, index % 2)
        controls_layout.addLayout(zone_grid)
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
        self.command_status = QLabel("Hardware states require firmware acknowledgements.")
        self.command_status.setWordWrap(True)
        controls_layout.addWidget(self.command_status)
        layout.addWidget(self.controls)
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
        self.controls.setEnabled(self.online)
        self.record_button.setEnabled(self.online or self.recorder.active)

    def toggle_connection(self):
        if self.worker is not None or self.online:
            self.disconnect()
            return
        self.sensors.reset()
        if self.simulation.isChecked():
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
            self.worker.message.connect(self.command_status.setText)
            self.worker.finished.connect(self.serial_finished)
            self.worker.start()
        self.update_controls()

    def serial_connected(self):
        if self.worker and not self.worker.stopping.is_set():
            self.online = True
            self.connection_status.setText(f"Connected · {self.worker.port} · 115200 baud")
            self.update_controls()
            # Reconnection never restarts actuators automatically.
            self.send_commands(["STOP_ALL", "GET_STATUS"])

    def disconnect(self):
        self.simulator.stop()
        self.online = False
        self.recorder.active = False
        self.record_button.setText("Start recording")
        self.sensors.reset()
        for zone in self.zones:
            zone.debounce.stop()
            zone.set_running(False)
        if self.worker:
            self.connection_status.setText("Disconnecting; requesting STOP_ALL…")
            self.worker.stop()
        else:
            self.connection_status.setText("Disconnected")
        self.update_controls()

    def serial_finished(self):
        worker = self.worker
        self.worker = None
        message = self.connection_status.text()
        self.disconnect()
        if message.startswith("Serial connection ended") or message.startswith("Command queue"):
            self.connection_status.setText(message)
        if worker:
            worker.deleteLater()
        if self.closing:
            self.close()

    def send_commands(self, commands):
        if not self.online:
            return
        simulated = self.simulation.isChecked()
        if not simulated and (not self.worker or not self.worker.send(commands)):
            return
        self.command_status.setText(("SIMULATED: " if simulated else "Queued (unconfirmed): ")
                                   + " · ".join(commands))
        for command in commands:
            fields = command.split(",")
            if fields[0] == "STOP_ALL":
                for zone in self.zones:
                    zone.debounce.stop()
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
                zone.debounce.stop()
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

    def closeEvent(self, event):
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
        self.disconnect()
        if self.worker:
            event.ignore()
            return
        self.recorder.close()
        event.accept()
