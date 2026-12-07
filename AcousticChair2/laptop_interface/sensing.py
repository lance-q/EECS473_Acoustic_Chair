"""Embed the standalone FSR processor and plots; SerialWorker owns the port."""

import time
import csv
import math
from collections import deque

from datetime import datetime

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import QGroupBox, QVBoxLayout, QHBoxLayout, QPushButton, QLabel, QFileDialog
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure

from hw.src import fsr_mcu_view as fsr

from .live_plot import COMBINED_TITLE, LivePlot
from .breath_rate import (COUNT_MIN_OBSERVATION_S, COUNT_WINDOW_S, HOLD_S as RATE_HOLD_S,
                          WINDOW_S as RATE_WINDOW_S, LiveRate, latest_count_rate)

RATE_STYLE = "font-size: 22pt; font-weight: bold;"
RATE_HELD_STYLE = RATE_STYLE + " color: gray;"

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
    """FSR panel: recording buttons on the left; the live breathing rates (FFT of the
    last 20 s, and counting merged breaths over 30 s) at the top right; a plot of both
    filtered signals with the MCU's peaks and, with show_raw, each raw signal below."""

    rate_ready = Signal(object)

    def __init__(self, parent=None, show_raw=False):
        super().__init__("Sensing · dual FSR waveforms and breathing rate", parent)
        layout = QVBoxLayout(self)
        self.recorder = None
        controls = QVBoxLayout()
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
        controls.addStretch(1)
        self.record_status = QLabel("Not recording")
        self.record_status.setWordWrap(True)
        self.live_rate = LiveRate()
        status_row = QHBoxLayout()
        status_row.addWidget(self.record_status, 1)
        rates = QVBoxLayout()
        rates.setSpacing(0)
        self.rate_label = QLabel()
        self.rate_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.rate_label.setToolTip(f"FFT of the last {RATE_WINDOW_S:.0f} s of both sensors, "
                                   "updated every second. Gray: no clear rhythm right now, "
                                   f"last value kept for up to {RATE_HOLD_S:.0f} s; then --")
        self.count_label = QLabel()
        self.count_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.count_label.setStyleSheet(RATE_STYLE)
        self.count_label.setToolTip(
            f"Merged breaths (either sensor) counted over the last {COUNT_WINDOW_S:.0f} s, "
            f"confirmed {fsr.FUSION_DELAY_S:.1f} s late; -- until "
            f"{COUNT_MIN_OBSERVATION_S:.0f} s of usable data")
        rates.addWidget(self.rate_label)
        rates.addWidget(self.count_label)
        status_row.addLayout(rates)
        layout.addLayout(status_row)
        # Fixed layout: avoid recomputing constrained layout on every live redraw.
        if show_raw:
            self.figure = Figure(figsize=(10, 8))
            self.canvas = FigureCanvasQTAgg(self.figure)
            self.canvas.setMinimumHeight(820)
            self.axes = list(self.figure.subplots(3, 1, sharex=True,
                                                  gridspec_kw={"height_ratios": [2, 1.3, 1.3]}))
            self.figure.subplots_adjust(left=.09, right=.985, top=.91, bottom=.07, hspace=.45)
        else:
            self.figure = Figure(figsize=(10, 4.5))
            self.canvas = FigureCanvasQTAgg(self.figure)
            self.canvas.setMinimumHeight(450)
            self.axes = [self.figure.subplots()]
            self.figure.subplots_adjust(left=.09, right=.985, top=.86, bottom=.12)
        plot_layout = QHBoxLayout()
        plot_layout.setContentsMargins(0, 0, 0, 0)
        plot_layout.setSpacing(0)
        controls.setContentsMargins(0, 0, 8, 0)
        plot_layout.addLayout(controls, 1)
        plot_layout.addWidget(self.canvas, 8)
        plot_layout.addStretch(1)
        layout.addLayout(plot_layout)
        self.live_plot = LivePlot(self.figure, self.axes)
        self.plot_title = COMBINED_TITLE
        # Rates, merged breaths and recording advance every 0.3 s; only the
        # drawing runs faster.
        self.process_interval_s = .3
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
        self.live_rate.reset()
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
                            suptitle="NO SENSOR DATA" if stale else self.plot_title)
        if not process:
            return
        # No sensor data: show -- at once. Otherwise the estimator may hold a value (gray).
        rate = None if stale else self.live_rate.update(self.record)
        self.rate_ready.emit(rate)
        bpm = None if rate is None else rate.bpm
        self.rate_label.setText(f"Rate (FFT, {RATE_WINDOW_S:.0f} s): " +
                                ("-- /min" if bpm is None else f"{bpm:.1f} /min"))
        style = RATE_HELD_STYLE if rate is not None and rate.held else RATE_STYLE
        if self.rate_label.styleSheet() != style:
            self.rate_label.setStyleSheet(style)
        # Counting method (breath_rate.CountRate, run inside Recording.advance()).
        count = latest_count_rate(self.record)
        self.count_label.setText(f"Rate (count, {COUNT_WINDOW_S:.0f} s): " + (
            f"{count:.1f} /min" if not stale and math.isfinite(count) else "-- /min"))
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
