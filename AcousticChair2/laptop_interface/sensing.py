"""Embed the standalone FSR processor and plots; SerialWorker owns the port."""

import time
import csv
import math
from collections import deque

from datetime import datetime

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QGroupBox, QVBoxLayout, QHBoxLayout, QPushButton, QLabel, QFileDialog
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure

from hw.src import fsr_mcu_view as fsr

from .live_plot import LivePlot, draw_sensing  # noqa: F401  (draw_sensing is re-exported)

# Target time between plot frames. The timer backs off automatically on a slow
# computer, but never below the previous refresh rate.
FRAME_INTERVAL_MS = 40

class FsrRecorder:
    def __init__(self, path):
        self.file = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["epoch", "seq", "board_t_ms", "time_s", "channel",
                              "raw_adc", "adc_ok", "fusion_confirmed",
                              "fused_pulse", "respiration_rate_per_min", "filtered_adc",
                              "movement", "mcu_peak", "mcu_peak_t_ms", "mcu_peak_value"])
        self.pending = deque()
        self.count = 0

    def append(self, row, record):
        valid = bool(row[4])
        peak = bool(row[8]) and valid
        self.pending.append((record.epoch, row[1], row[2],
                             (row[2] - record.origin) / 1000.0,
                             row[0], row[3], row[4],
                             row[5] / 1000.0 if valid else "",
                             row[7] if valid else "", row[8] if valid else "",
                             row[10] if peak else "", row[11] / 1000.0 if peak else ""))

    def advance(self, record, final=False):
        horizon = record.now - fsr.FUSION_DELAY_S
        while self.pending:
            row = self.pending[0]
            epoch, _, _, t = row[:4]
            confirmed = epoch == record.epoch and t <= horizon
            if not confirmed and epoch == record.epoch and not final:
                break
            self.pending.popleft()
            pulse, rate = "", ""
            if confirmed:
                pulse = int(any(e[0] == epoch and e[1] <= t < e[1] + .05
                                for e in record.events))
                prior = next((r[2] for r in reversed(record.rates)
                              if r[0] == epoch and r[1] <= t), None)
                if prior is not None and math.isfinite(prior):
                    rate = prior
            self.writer.writerow((*row[:7], int(confirmed), pulse, rate, *row[7:]))
            self.count += 1
        self.file.flush()

    def close(self, record):
        try:
            self.advance(record, final=True)
        finally:
            self.file.close()


class _NoWriter:
    def writerow(self, row):
        pass


class SensingPanel(QGroupBox):
    def __init__(self, parent=None, *, all_plots=False):
        super().__init__("Sensing · dual FSR waveforms and merged breaths", parent)
        layout = QVBoxLayout(self)
        self.recorder = None
        # The all-plots view (respiration test) stacks these buttons to the left
        # of the plots; the compact view keeps them in a row above the plots.
        controls = QVBoxLayout() if all_plots else QHBoxLayout()
        self.clear_button = QPushButton("Clear data")
        self.clear_button.clicked.connect(self.clear_data)
        controls.addWidget(self.clear_button)
        self.record_button = QPushButton("Start recording")
        self.record_button.clicked.connect(self.start_recording)
        controls.addWidget(self.record_button)
        self.end_record_button = QPushButton("End recording")
        self.end_record_button.setEnabled(False)
        self.end_record_button.clicked.connect(self.stop_recording)
        controls.addWidget(self.end_record_button)
        if all_plots:
            controls.addStretch(1)
        else:
            layout.addLayout(controls)
        self.record_status = QLabel("Not recording")
        self.record_status.setWordWrap(True)
        layout.addWidget(self.record_status)
        self.figure = Figure(figsize=(10, 10 if all_plots else 5),
                             layout=None if all_plots else "constrained")
        self.canvas = FigureCanvasQTAgg(self.figure)
        self.canvas.setMinimumHeight(1050 if all_plots else 540)
        ratios = [2, 2, 2, 2, 1, 1] if all_plots else [2, 2, 1]
        self.axes = self.figure.subplots(len(ratios), 1, sharex=True,
                                        gridspec_kw={"height_ratios": ratios})
        if all_plots:
            # Avoid recomputing six-axis constrained layout on every live redraw.
            self.figure.subplots_adjust(left=.09, right=.985, top=.92, bottom=.05, hspace=.65)
        plot_layout = QHBoxLayout()
        plot_layout.setContentsMargins(0, 0, 0, 0)
        plot_layout.setSpacing(0)
        if all_plots:
            controls.setContentsMargins(0, 0, 8, 0)
            plot_layout.addLayout(controls, 1)
        else:
            plot_layout.addStretch(1)
        plot_layout.addWidget(self.canvas, 8)
        plot_layout.addStretch(1)
        layout.addLayout(plot_layout)
        self.live_plot = LivePlot(self.figure, self.axes)
        # Rates, merged breaths and recording advance at the original cadence;
        # only the drawing runs faster.
        self.process_interval_s = .3 if all_plots else .15
        self.last_process = 0.0
        self.timer = QTimer(self)
        self.timer.setInterval(FRAME_INTERVAL_MS)
        self.timer.timeout.connect(self.tick)
        self.reset()
        self.timer.start()

    def reset(self):
        self.stop_recording()
        self.record = fsr.Recording(_NoWriter(), _NoWriter())
        self.last_received = None
        self.refresh_plots()

    def clear_data(self):
        was_recording = self.recorder is not None
        if was_recording and not self.stop_recording():
            return
        self.reset()
        if was_recording:
            self.record_status.setText(f"{self.record_status.text()} · Data cleared")
        else:
            self.record_status.setText("Data and plots cleared")

    def receive(self, row):
        self.record.ingest(row)
        self.last_received = time.monotonic()
        if self.recorder:
            self.recorder.append(row, self.record)

    def tick(self):
        """Timer callback: draw every frame, process at the original cadence."""
        started = time.monotonic()
        self.refresh_plots(process=started - self.last_process >= self.process_interval_s)
        # Leave the event loop time for serial data and input on slow computers.
        frame_ms = (time.monotonic() - started) * 1000
        slowest = int(self.process_interval_s * 1000)
        interval = min(slowest, max(FRAME_INTERVAL_MS, int(frame_ms * 1.5)))
        if abs(interval - self.timer.interval()) >= 10:
            self.timer.setInterval(interval)

    def refresh_plots(self, process=True):
        if process:
            self.last_process = time.monotonic()
            self.record.advance()
            if self.recorder:
                try:
                    self.recorder.advance(self.record)
                except OSError as exc:
                    self.stop_recording()
                    self.record_status.setText(f"Recording failed: {exc}")
        stale = self.last_received is None or time.monotonic() - self.last_received > 1
        self.live_plot.draw(self.record, stale=stale,
                            suptitle="NO SENSOR DATA" if stale else "Dual FSR: timestamp-based OR fusion")
        if not process:
            return
        # Only a live window is needed here; leave algorithm state untouched.
        lo = self.record.now - fsr.LIVE_WINDOW_S
        epoch = self.record.epoch
        for streams in (self.record.samples, self.record.peaks):
            for rows in streams:
                rows[:] = [r for r in rows if r[0] == epoch and r[1] >= lo]
        for rows in (self.record.events, self.record.rates, self.record.periodic_rates):
            rows[:] = [r for r in rows if r[0] == epoch and r[1] >= lo]

    def shutdown(self):
        self.timer.stop()
        self.stop_recording()

    def start_recording(self):
        if self.recorder is not None:
            return
        filename = f"fsr_{datetime.now():%Y%m%d_%H%M%S}.csv"
        path, _ = QFileDialog.getSaveFileName(self, "Save FSR recording", filename, "CSV files (*.csv)")
        if not path:
            return
        try:
            self.recorder = FsrRecorder(path)
        except OSError as exc:
            self.record_status.setText(f"Cannot start recording: {exc}")
            return
        self.record_button.setEnabled(False)
        self.end_record_button.setEnabled(True)
        self.record_status.setText(f"Recording: {path}")

    def stop_recording(self):
        if self.recorder is None:
            return True
        recorder, self.recorder = self.recorder, None
        try:
            self.record.advance()
            recorder.close(self.record)
            self.record_status.setText(f"Saved {recorder.count} FSR samples: {recorder.file.name}")
        except OSError as exc:
            self.record_status.setText(f"Recording failed: {exc}")
            return False
        finally:
            self.record_button.setEnabled(True)
            self.end_record_button.setEnabled(False)
        return True
