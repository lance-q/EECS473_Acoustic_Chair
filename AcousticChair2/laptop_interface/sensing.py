"""Embed the standalone FSR processor and plots; SerialWorker owns the port."""

import time
import csv
import math
from collections import deque

import numpy as np
from datetime import datetime

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QGroupBox, QVBoxLayout, QPushButton, QLabel, QFileDialog
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure

from hw.src import fsr_mcu_view as fsr


def draw_sensing(axes, record, full=False, stale=False):
    """Draw the standalone viewer's first three plots."""
    epoch = record.epoch
    lo = 0 if full else max(0, record.now - fsr.LIVE_WINDOW_S)
    hi = max(1, record.now + 0.1)
    for ax in axes:
        ax.clear()
        ax.grid(alpha=.25)
        ax.set_xlim(lo, hi)
    for i in range(2):
        rows = [r for r in record.samples[i] if r[0] == epoch and r[1] >= lo]
        peaks = [r for r in record.peaks[i] if r[0] == epoch and r[1] >= lo]
        if rows:
            a = np.asarray(rows)
            axes[i].plot(a[:, 1], a[:, 2], lw=.9, label="Filtered ADC")
            moving = a[:, 3] == 1
            axes[i].plot(a[moving, 1], a[moving, 2], ".", color="orange", label="Movement")
        if peaks:
            p = np.asarray(peaks)
            axes[i].plot(p[:, 1], p[:, 2], "rx", label="Detected peak")
        axes[i].set(title=f"FSR{i+1} / {fsr.CHANNEL_PINS[i]} | {fsr.FILTER_LABEL}", ylabel="ADC counts")
        if rows:
            axes[i].legend(loc="upper left", fontsize=8)
    events = [e for e in record.events if e[0] == epoch and e[1] >= lo]
    xs, ys = [lo], [0]
    for _, t, source, _, _ in events:
        xs.extend([t, t, t + .05, t + .05])
        ys.extend([0, 1, 1, 0])
        axes[2].annotate(source, (t, 1), fontsize=7, xytext=(0, 3), textcoords="offset points")
    xs.append(hi)
    ys.append(0)
    axes[2].plot(xs, ys, color="tab:purple", lw=1)
    axes[2].axvspan(max(lo, record.now - fsr.FUSION_DELAY_S), hi, color="gray", alpha=.15)
    axes[2].set(ylim=(-.1, 1.4), yticks=[0, 1], ylabel="OR detection",
                title="Merged breaths: 1 / 2 / 1+2 | Gray: awaiting confirmation")
    axes[2].set_xlabel("Board time in current epoch (s)")

class FsrRecorder:
    def __init__(self, path):
        self.file = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["epoch", "seq", "board_t_ms", "time_s", "channel",
                              "raw_adc", "adc_ok", "fusion_confirmed",
                              "fused_pulse", "respiration_rate_per_min"])
        self.pending = deque()
        self.count = 0

    def append(self, row, record):
        self.pending.append((record.epoch, row[1], row[2],
                             (row[2] - record.origin) / 1000.0,
                             row[0], row[3], row[4]))

    def advance(self, record, final=False):
        horizon = record.now - fsr.FUSION_DELAY_S
        while self.pending:
            row = self.pending[0]
            epoch, _, _, t, _, _, _ = row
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
            self.writer.writerow((*row, int(confirmed), pulse, rate))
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
    def __init__(self, parent=None):
        super().__init__("Sensing · dual FSR waveforms and merged breaths", parent)
        layout = QVBoxLayout(self)
        self.recorder = None
        self.record_button = QPushButton("Start recording")
        self.record_button.clicked.connect(self.toggle_recording)
        layout.addWidget(self.record_button)
        self.record_status = QLabel("Not recording")
        self.record_status.setWordWrap(True)
        layout.addWidget(self.record_status)
        self.figure = Figure(figsize=(10, 5), layout="constrained")
        self.canvas = FigureCanvasQTAgg(self.figure)
        self.canvas.setMinimumHeight(540)
        self.axes = self.figure.subplots(3, 1, sharex=True, gridspec_kw={"height_ratios": [2, 2, 1]})
        layout.addWidget(self.canvas)
        self.timer = QTimer(self)
        self.timer.setInterval(150)
        self.timer.timeout.connect(self.refresh_plots)
        self.reset()
        self.timer.start()

    def reset(self):
        self.stop_recording()
        self.record = fsr.Recording(_NoWriter(), _NoWriter())
        self.last_received = None
        self.refresh_plots()

    def receive(self, row):
        self.record.ingest(row)
        self.last_received = time.monotonic()
        if self.recorder:
            self.recorder.append(row, self.record)

    def refresh_plots(self):
        self.record.advance()
        if self.recorder:
            try:
                self.recorder.advance(self.record)
            except OSError as exc:
                self.stop_recording()
                self.record_status.setText(f"Recording failed: {exc}")
        stale = self.last_received is None or time.monotonic() - self.last_received > 1
        draw_sensing(self.axes, self.record, stale=stale)
        self.figure.suptitle("NO SENSOR DATA" if stale else "Dual FSR: timestamp-based OR fusion")
        self.canvas.draw_idle()
        # Only a live window is needed here; leave algorithm state untouched.
        lo = self.record.now - fsr.LIVE_WINDOW_S
        epoch = self.record.epoch
        for streams in (self.record.samples, self.record.peaks):
            for rows in streams:
                rows[:] = [r for r in rows if r[0] == epoch and r[1] >= lo]
        for rows in (self.record.events, self.record.rates):
            rows[:] = [r for r in rows if r[0] == epoch and r[1] >= lo]

    def shutdown(self):
        self.timer.stop()
        self.stop_recording()

    def toggle_recording(self):
        if self.recorder:
            self.stop_recording()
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
        self.record_button.setText("Stop recording")
        self.record_status.setText(f"Recording: {path}")

    def stop_recording(self):
        if self.recorder is None:
            return
        recorder, self.recorder = self.recorder, None
        try:
            self.record.advance()
            recorder.close(self.record)
            self.record_status.setText(f"Saved {recorder.count} FSR samples")
        except OSError as exc:
            self.record_status.setText(f"Recording failed: {exc}")
        finally:
            self.record_button.setText("Start recording")
