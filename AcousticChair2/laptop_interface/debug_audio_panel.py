"""Explicit debug controls; WAV conversion runs outside the GUI/serial threads."""

from pathlib import Path
from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QFileDialog, QGridLayout, QGroupBox, QLabel,
    QPushButton, QSpinBox,
)
from .debug_audio import inspect_wav, prepare_pcm
from .pcm_stream import AudioRequest


class AudioLoader(QThread):
    prepared = Signal(object)
    failed = Signal(str)

    def __init__(self, path, info, percent, channel, loop, capacity, block, parent):
        super().__init__(parent)
        self.arguments = path, info, percent, channel, loop, capacity, block

    def run(self):
        path, info, percent, channel, loop, capacity, block = self.arguments
        try:
            samples = prepare_pcm(path, info.sample_rate_hz, percent, info.max_amplitude_code)
            if not self.isInterruptionRequested():
                self.prepared.emit(AudioRequest(samples, channel, info.sample_rate_hz, loop, capacity, block))
        except Exception as exc:
            self.failed.emit(f"Cannot prepare WAV: {exc}")


class DebugAudioPanel(QGroupBox):
    play_requested = Signal(object)
    stop_requested = Signal()
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__("Debug Audio Playback · bypass sine table / DDS", parent)
        self.path = None
        self.info = self.capabilities = None
        self.loader = None
        self.busy = False
        self.active_channel = None
        layout = QGridLayout(self)
        self.browse_button = QPushButton("Browse WAV…")
        self.file_label = QLabel("No WAV selected")
        self.file_label.setWordWrap(True)
        self.channel = QComboBox()
        self.amplitude = QSpinBox()
        self.amplitude.setRange(0, 100)
        self.amplitude.setValue(20)
        self.amplitude.setSuffix("%")
        self.amplitude.setToolTip("100% uses the same peak output as normal playback. Applied on Play.")
        self.loop = QCheckBox("Loop")
        self.play_button = QPushButton("Play")
        self.stop_button = QPushButton("Stop")
        self.status = QLabel("Connect to debug-capable firmware; PCM is disabled in simulation.")
        self.status.setWordWrap(True)
        layout.addWidget(self.browse_button, 0, 0)
        layout.addWidget(self.file_label, 0, 1, 1, 5)
        layout.addWidget(QLabel("Target"), 1, 0)
        layout.addWidget(self.channel, 1, 1)
        layout.addWidget(QLabel("Amplitude"), 1, 2)
        layout.addWidget(self.amplitude, 1, 3)
        layout.addWidget(self.loop, 1, 4)
        layout.addWidget(self.play_button, 2, 0)
        layout.addWidget(self.stop_button, 2, 1)
        layout.addWidget(self.status, 2, 2, 1, 4)
        self.browse_button.clicked.connect(self.browse)
        self.play_button.clicked.connect(self.play)
        self.stop_button.clicked.connect(self.stop)
        self.refresh()

    def set_connection(self, info, capabilities):
        self.info, self.capabilities = info, capabilities
        count = info.transducer_count if info is not None else 0
        if self.channel.count() != count:
            previous = self.channel.currentIndex()
            self.channel.clear()
            for index in range(count):
                self.channel.addItem(f"Transducer {index + 1}", index + 1)
            if count:
                self.channel.setCurrentIndex(min(max(previous, 0), count - 1))
        if info is None:
            if self.loader:
                self.loader.requestInterruption()
            self.busy = False
            self.active_channel = None
        self.refresh()

    def refresh(self):
        ready = self.info is not None and self.capabilities is not None
        self.play_button.setEnabled(ready and self.path is not None and not self.busy and self.loader is None)
        self.stop_button.setEnabled(self.busy)
        for widget in (self.browse_button, self.channel, self.amplitude, self.loop):
            widget.setEnabled(not self.busy)

    def browse(self):
        path, _ = QFileDialog.getOpenFileName(self, "Select debug audio", "", "PCM WAV files (*.wav)")
        if path:
            self.select_file(path)

    def select_file(self, path):
        try:
            metadata = inspect_wav(path)
        except Exception as exc:
            self.path = None
            self.file_label.setText("No valid WAV selected")
            self.status.setText(f"Cannot load WAV: {exc}")
            self.refresh()
            return
        self.path = metadata.path
        self.file_label.setText(f"{Path(path).name} · {metadata.duration:.3f} s · "
                               f"{metadata.rate} Hz · {metadata.channels} channel(s)")
        self.status.setText("Ready to prepare audio at the connected DAC sample rate.")
        self.refresh()

    def play(self):
        if not self.play_button.isEnabled():
            return
        self.busy = True
        self.active_channel = self.channel.currentData()
        capacity, block = self.capabilities
        self.loader = AudioLoader(self.path, self.info, self.amplitude.value(),
                                  self.active_channel, self.loop.isChecked(), capacity, block, self)
        self.loader.prepared.connect(self.prepared)
        self.loader.failed.connect(self.failed)
        self.loader.finished.connect(self.loader_finished)
        self.status.setText(f"Preparing mono PCM at {self.info.sample_rate_hz} Hz…")
        self.refresh()
        self.changed.emit()
        self.loader.start()

    def prepared(self, request):
        if self.busy and self.info is not None and not self.loader.isInterruptionRequested():
            self.play_requested.emit(request)

    def failed(self, message):
        self.set_stream_state(message, False, self.active_channel or 1)

    def loader_finished(self):
        loader = self.loader
        self.loader = None
        if loader:
            loader.wait()
            loader.deleteLater()
        self.refresh()

    def set_stream_state(self, message, active, channel):
        self.busy = active
        self.active_channel = channel if active else None
        self.status.setText(message)
        self.refresh()
        self.changed.emit()

    def stop(self):
        if self.loader:
            self.loader.requestInterruption()
            self.set_stream_state("Audio preparation cancelled", False, self.active_channel or 1)
        self.stop_requested.emit()

    def shutdown(self):
        if self.loader:
            self.loader.requestInterruption()
            self.loader.wait()
