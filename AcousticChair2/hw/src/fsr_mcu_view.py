from pathlib import Path
from datetime import datetime
from collections import deque
from bisect import bisect_left
import binascii
import csv
import json
import os
import queue
import struct
import threading
import time

import numpy as np
import matplotlib.pyplot as plt
import serial

if __package__:
    from .fsr_breath_estimator import (WINDOW_SECONDS as PERIODIC_WINDOW_S,
                                       UPDATE_SECONDS as PERIODIC_UPDATE_S,
                                       estimate_channel, fuse_channels)
else:
    from fsr_breath_estimator import (WINDOW_SECONDS as PERIODIC_WINDOW_S,
                                      UPDATE_SECONDS as PERIODIC_UPDATE_S,
                                      estimate_channel, fuse_channels)

PORT = "COM3"
BAUD = 115200
CHANNEL_PINS = ("PA0", "PA4")
SAMPLE_RATE_HZ = 120
MIN_SAMPLE_INTERVAL_MS = 5
MAX_SAMPLE_INTERVAL_MS = 12
PLOT_REFRESH_S = 0.2
FILTER_LABEL = "BW4 0.4 Hz"  # Display only; the MCU controls the filter.
MATCH_WINDOW_S = 1.2  # Maximum peak-time separation between different sensors.
DETECTOR_LOOKAHEAD_S = 0.65  # MCU needs about 0.5 s to confirm a local maximum.
FUSION_DELAY_S = MATCH_WINDOW_S + DETECTOR_LOOKAHEAD_S
RATE_WINDOW_S = 30.0
RATE_MIN_OBSERVATION_S = 15.0
LIVE_WINDOW_S = 30.0
FIELDS = "channel,seq,t_ms,raw_adc,ok,filtered_milli,postguard_milli,movement,peak,bpm_milli,peak_t_ms,peak_value_milli".split(",")
FRAME_MAGIC = b"\xa5\x5a"
FRAME_VERSION = 1
# Each channel carries tick, raw, flags, filtered, guarded, BPM, peak tick and peak value.
FRAME_STRUCT = struct.Struct("<2sBI" + "IHBiiiIi" * 2 + "H")


class FrameDecoder:
    """Resynchronize on the frame header and reject packets with an invalid CRC."""

    def __init__(self):
        self.pending = bytearray()
        self.rejected = 0

    def feed(self, chunk):
        self.pending.extend(chunk)
        rows = []
        while True:
            start = self.pending.find(FRAME_MAGIC)
            if start < 0:
                # Keep a possible first magic byte for the next read.
                self.pending[:] = self.pending[-1:] if self.pending.endswith(FRAME_MAGIC[:1]) else b""
                break
            if start:
                del self.pending[:start]
            if len(self.pending) < FRAME_STRUCT.size:
                break
            packet = bytes(self.pending[:FRAME_STRUCT.size])
            values = FRAME_STRUCT.unpack(packet)
            if values[1] != FRAME_VERSION or binascii.crc_hqx(packet[:-2], 0xffff) != values[-1]:
                self.rejected += 1
                del self.pending[0]
                continue
            del self.pending[:FRAME_STRUCT.size]
            seq = values[2]
            for channel in (1, 2):
                offset = 3 + (channel - 1) * 8
                tick, raw, flags, filt, guard, bpm, peak_tick, peak_value = values[offset:offset + 8]
                rows.append([channel, seq, tick, raw, flags & 1, filt, guard,
                             (flags >> 1) & 1, (flags >> 2) & 1, bpm, peak_tick, peak_value])
        return rows


class Fusion:
    """Finalize oldest peaks, pairing at most one event from each sensor."""

    def __init__(self):
        self.pending = []

    def add(self, channel, stamp):
        self.pending.append((stamp, channel))
        self.pending.sort()

    def advance(self, now):
        result = []
        while self.pending and self.pending[0][0] <= now - FUSION_DELAY_S:
            first = self.pending.pop(0)
            # Peak times originate as integer milliseconds; tolerate float rounding at the boundary.
            matches = [(abs(p[0] - first[0]), i) for i, p in enumerate(self.pending)
                       if p[1] != first[1] and abs(p[0] - first[0]) <= MATCH_WINDOW_S + 1e-9]
            second = self.pending.pop(min(matches)[1]) if matches else None
            # Keep the earliest peak as the common event time; no fabricated waveform.
            result.append((first[0], "1+2" if second else str(first[1]),
                           first[0] if first[1] == 1 else (second[0] if second else None),
                           first[0] if first[1] == 2 else (second[0] if second else None)))
        return result


class Recording:
    def __init__(self, event_writer, rate_writer, periodic_writer=None):
        self.event_writer, self.rate_writer = event_writer, rate_writer
        self.periodic_writer = periodic_writer
        self.samples = [[], []]
        self.peaks = [[], []]
        self.events, self.rates, self.periodic_rates = [], [], []
        self.epoch = -1
        self.origin = None
        self.previous = [None, None]
        self.latest = [None, None]
        self.recent_ticks = [deque(maxlen=2 * SAMPLE_RATE_HZ) for _ in range(2)]
        self.quality = deque()
        self.fusion = Fusion()
        self.rate_events = deque()
        self.rate_start = None
        self.now = 0.0
        self.last_rate_time = -1.0
        self.last_periodic_time = -1.0

    def ingest(self, row):
        ch, seq, tick, raw, ok, filt, guard, move, peak, bpm, peak_tick, peak_value = row
        i = ch - 1
        prev = self.previous[i]
        if self.origin is None or (prev and (seq < prev[0] or tick < prev[1])):
            self.epoch += 1
            self.origin = tick
            self.previous = [None, None]
            self.latest = [None, None]
            for ticks in self.recent_ticks:
                ticks.clear()
            self.quality.clear()
            self.fusion = Fusion()
            self.rate_events.clear()
            self.rate_start = None
            self.last_rate_time = -1.0
            self.last_periodic_time = -1.0
            prev = None
        if prev and seq == prev[0]:
            return
        t = (tick - self.origin) / 1000.0
        gap = prev is not None and (seq != prev[0] + 1 or not MIN_SAMPLE_INTERVAL_MS <= tick - prev[1] <= MAX_SAMPLE_INTERVAL_MS)
        prior_times = [s[0] for s in self.latest if s is not None]
        if prior_times and t - max(prior_times) > 0.15:
            self.quality.append((max(prior_times) + 0.15, False))
        if gap:
            self.samples[i].append((self.epoch, t, np.nan, np.nan, np.nan))
        self.samples[i].append((self.epoch, t, filt / 1000 if ok else np.nan,
                                float(move) if ok else np.nan, raw if ok else np.nan))
        usable = bool(ok and not move and not gap)
        if gap or not ok:
            self.recent_ticks[i].clear()
        if ok:
            self.recent_ticks[i].append(tick)
        self.latest[i] = (t, usable)
        self.previous[i] = (seq, tick)
        self.now = max(s[0] for s in self.latest if s is not None)
        if peak and usable:
            age = ((tick - peak_tick) % 2**32) / 1000.0
            if 0 <= age <= DETECTOR_LOOKAHEAD_S:
                pt = t - age
                self.peaks[i].append((self.epoch, pt, peak_value / 1000))
                self.fusion.add(ch, pt)
        # One healthy, recent sensor is sufficient for the OR observation interval.
        valid = any(s is not None and 0 <= self.now - s[0] <= 0.15 and s[1]
                    for s in self.latest)
        self.quality.append((self.now, valid))

    def _advance_periodic_rate(self):
        if self.now < PERIODIC_WINDOW_S or (self.last_periodic_time >= 0 and
                self.now - self.last_periodic_time < PERIODIC_UPDATE_S):
            return
        self.last_periodic_time = self.now
        estimates = []
        for i in range(2):
            rows = self.samples[i][bisect_left(self.samples[i],
                                               (self.epoch, self.now - PERIODIC_WINDOW_S)):]
            if not rows or self.latest[i] is None or self.now - self.latest[i][0] > 0.15:
                estimates.append(estimate_channel([], []))
            else:
                data = np.asarray(rows)
                estimates.append(estimate_channel(data[:, 1], data[:, 4], data[:, 3]))
        result = fuse_channels(*estimates)
        value = np.nan if result.bpm is None else result.bpm
        row = (self.epoch, self.now, value, result.quality, result.source,
               np.nan if estimates[0].bpm is None else estimates[0].bpm,
               estimates[0].quality, estimates[0].reason,
               np.nan if estimates[1].bpm is None else estimates[1].bpm,
               estimates[1].quality, estimates[1].reason)
        self.periodic_rates.append(row)
        if self.periodic_writer is not None:
            self.periodic_writer.writerow(row)

    def advance(self):
        self._advance_periodic_rate()
        for event in self.fusion.advance(self.now):
            self.events.append((self.epoch,) + event)
            self.event_writer.writerow((self.epoch,) + event)
            self.rate_events.append(event[0])
        horizon = self.now - FUSION_DELAY_S
        if horizon < 0 or horizon <= self.last_rate_time:
            return
        while self.quality and self.quality[0][0] <= horizon:
            qt, valid = self.quality.popleft()
            if not valid:
                self.rate_start = None
            elif self.rate_start is None:
                self.rate_start = qt
        cutoff = max(self.rate_start if self.rate_start is not None else horizon,
                     horizon - RATE_WINDOW_S)
        while self.rate_events and self.rate_events[0] <= cutoff:
            self.rate_events.popleft()
        elapsed = horizon - cutoff
        rate = (60 * sum(p <= horizon for p in self.rate_events) / elapsed
                if self.rate_start is not None and elapsed >= RATE_MIN_OBSERVATION_S else np.nan)
        self.rates.append((self.epoch, horizon, rate))
        self.rate_writer.writerow((self.epoch, horizon, rate))
        self.last_rate_time = horizon


def desktop_path():
    try:
        import winreg
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER,
                           r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders") as key:
            return Path(os.path.expandvars(winreg.QueryValueEx(key, "Desktop")[0]))
    except (ImportError, OSError):
        return Path.home() / "Desktop"


def draw_filtered_fusion(axes, record, full=False):
    """Draw both MCU-filtered channels and their merged peak events."""
    epoch = record.epoch
    lo = 0 if full else max(0, record.now - LIVE_WINDOW_S)
    hi = max(1, record.now + 0.1)
    for ax in axes:
        ax.clear()
        ax.grid(alpha=.25)
        ax.set_xlim(lo, hi)
    for i in range(2):
        rows = record.samples[i][bisect_left(record.samples[i], (epoch, lo)):]
        peaks = record.peaks[i][bisect_left(record.peaks[i], (epoch, lo)):]
        filtered_ax = axes[i]
        if rows:
            a = np.asarray(rows)
            filtered_ax.plot(a[:, 1], a[:, 2], lw=.9, label="Filtered ADC")
            moving = a[:, 3] == 1
            filtered_ax.plot(a[moving, 1], a[moving, 2], ".", color="orange", label="Movement")
        if peaks:
            p = np.asarray(peaks)
            filtered_ax.plot(p[:, 1], p[:, 2], "rx", label="Detected peak")
        filtered_ax.set(title=f"FSR{i+1} / {CHANNEL_PINS[i]} | {FILTER_LABEL}", ylabel="ADC counts")
        if rows:
            filtered_ax.legend(loc="upper left", fontsize=8)
    events = record.events[bisect_left(record.events, (epoch, lo)):]
    xs, ys = [lo], [0]
    for _, t, source, _, _ in events:
        xs.extend([t, t, t + .05, t + .05])
        ys.extend([0, 1, 1, 0])
        axes[2].annotate(source, (t, 1), fontsize=7, xytext=(0, 3), textcoords="offset points")
    xs.append(hi)
    ys.append(0)
    axes[2].plot(xs, ys, color="tab:purple", lw=1)
    axes[2].axvspan(max(lo, record.now - FUSION_DELAY_S), hi, color="gray", alpha=.15)
    axes[2].set(ylim=(-.1, 1.4), yticks=[0, 1], ylabel="OR detection",
                title="Merged breaths: 1 / 2 / 1+2 | Gray: awaiting confirmation")


def draw(axes, record, full=False, stale=False):
    draw_filtered_fusion((axes[1], axes[3], axes[4]), record, full=full)
    epoch = record.epoch
    lo = 0 if full else max(0, record.now - LIVE_WINDOW_S)
    hi = max(1, record.now + 0.1)
    for ax in (axes[0], axes[2], axes[5]):
        ax.clear()
        ax.grid(alpha=.25)
        ax.set_xlim(lo, hi)
    for i in range(2):
        rows = record.samples[i][bisect_left(record.samples[i], (epoch, lo)):]
        raw_ax = axes[2 * i]
        if rows:
            a = np.asarray(rows)
            raw_ax.plot(a[:, 1], a[:, 4], lw=.9, label="Raw ADC")
            raw_ax.legend(loc="upper left", fontsize=8)
        ticks = record.recent_ticks[i]
        measured = ((len(ticks) - 1) * 1000 / (ticks[-1] - ticks[0])
                    if len(ticks) > 1 and ticks[-1] > ticks[0] else None)
        rate_text = f"{measured:.1f} Hz" if measured is not None and not stale else "-- Hz"
        raw_ax.set(title=f"FSR{i+1} / {CHANNEL_PINS[i]} | Raw ADC | {rate_text}", ylabel="ADC counts")
    rates = record.rates[bisect_left(record.rates, (epoch, lo)):]
    periodic = record.periodic_rates[bisect_left(record.periodic_rates, (epoch, lo)):]
    value, source = "--", "waiting for 30 s"
    if rates:
        a = np.asarray(rates)
        axes[5].plot(a[:, 1], a[:, 2], color="gray", alpha=.6, lw=.8, label="Previous OR count")
    if periodic:
        x = [r[1] for r in periodic]
        y = [r[2] for r in periodic]
        axes[5].plot(x, y, color="tab:green", lw=1.3, label="Periodic estimate")
        source = periodic[-1][4]
        if np.isfinite(periodic[-1][2]) and not stale:
            value = f"{periodic[-1][2]:.1f}"
        elif stale:
            source = "no UART data"
    axes[5].set(title=f"Periodic breathing estimate: {value} /min | {source} | 30 s window (experimental)",
                xlabel="Board time in current epoch (s)", ylabel="Breaths/min")
    if rates or periodic:
        axes[5].legend(loc="upper left", fontsize=8)
    axes[5].set_ylim(bottom=0)


def main():
    folder = desktop_path() / "FSR_Recordings" / f"{datetime.now():%Y%m%d_%H%M%S_%f}_dual_OR"
    folder.mkdir(parents=True)
    (folder / "settings.json").write_text(json.dumps({k: v for k, v in globals().items()
        if k.isupper() and isinstance(v, (str, float, int))}, indent=2), encoding="utf-8")
    stop = threading.Event()
    updates = queue.Queue(maxsize=20000)
    status = {"rows": 0, "bad": 0, "error": None, "last": time.monotonic()}

    def receive():
        try:
            with serial.Serial(PORT, BAUD, timeout=.1) as port, (folder / "samples.csv").open("w", newline="") as out:
                writer = csv.writer(out)
                writer.writerow(FIELDS)
                port.reset_input_buffer()
                decoder = FrameDecoder()
                flushed = time.monotonic()
                while not stop.is_set():
                    chunk = port.read(max(1, min(port.in_waiting, 4096)))
                    for row in decoder.feed(chunk):
                        writer.writerow(row)
                        status["rows"] += 1
                        status["last"] = time.monotonic()
                        # Stop explicitly rather than silently lose live detections.
                        updates.put(row, timeout=1)
                    status["bad"] = decoder.rejected
                    if time.monotonic() - flushed > 1:
                        out.flush()
                        flushed = time.monotonic()
        except Exception as exc:
            status["error"] = repr(exc)
        finally:
            stop.set()

    def keyboard():
        try:
            input()
            stop.set()
        except (EOFError, OSError):
            pass

    fig, axes = plt.subplots(6, 1, figsize=(13, 13), sharex=True,
                             gridspec_kw={"height_ratios": [2, 2, 2, 2, 1, 1]})
    fig.canvas.mpl_connect("key_press_event", lambda e: stop.set() if e.key in ("enter", "return") else None)
    fig.canvas.mpl_connect("close_event", lambda e: stop.set())
    with (folder / "merged_events.csv").open("w", newline="") as eo, (folder / "rate.csv").open("w", newline="") as ro, (folder / "periodic_rate.csv").open("w", newline="") as po:
        ew, rw, pw = csv.writer(eo), csv.writer(ro), csv.writer(po)
        ew.writerow(["epoch", "event_s", "source", "fsr1_peak_s", "fsr2_peak_s"])
        rw.writerow(["epoch", "time_s", "breaths_per_min"])
        pw.writerow(["epoch", "time_s", "breaths_per_min", "quality", "source",
                     "fsr1_bpm", "fsr1_quality", "fsr1_status",
                     "fsr2_bpm", "fsr2_quality", "fsr2_status"])
        record = Recording(ew, rw, pw)
        draw(axes, record, stale=True)
        fig.suptitle("NO UART DATA")
        fig.tight_layout()
        worker = threading.Thread(target=receive, daemon=True)
        worker.start()
        threading.Thread(target=keyboard, daemon=True).start()
        print(f"Recording {PORT}, {BAUD} baud. Enter to stop. Output: {folder}")
        plt.show(block=False)
        try:
            while not stop.is_set():
                while True:
                    try:
                        record.ingest(updates.get_nowait())
                    except queue.Empty:
                        break
                record.advance()
                stale = time.monotonic() - status["last"] > 1
                draw(axes, record, stale=stale)
                fig.suptitle("NO UART DATA" if stale else "Dual FSR: timestamp-based OR fusion")
                plt.pause(PLOT_REFRESH_S)
                eo.flush()
                ro.flush()
                po.flush()
        except KeyboardInterrupt:
            stop.set()
        finally:
            stop.set()
            worker.join(timeout=2)
            while not updates.empty():
                record.ingest(updates.get_nowait())
            record.advance()
            # End-of-record events lack a complete matching window; save separately.
            with (folder / "pending_events.csv").open("w", newline="") as out:
                writer = csv.writer(out)
                writer.writerow(["epoch", "peak_s", "channel"])
                writer.writerows((record.epoch, t, ch) for t, ch in record.fusion.pending)
            draw(axes, record)
            fig.savefig(folder / "last_window.png", dpi=160)
            plt.close(fig)
    if record.epoch >= 0:
        final_fig, final_axes = plt.subplots(6, 1, figsize=(14, 13), sharex=True,
                                            gridspec_kw={"height_ratios": [2, 2, 2, 2, 1, 1]})
        draw(final_axes, record, full=True)
        final_fig.suptitle("Completed recording (latest board epoch)")
        final_fig.tight_layout()
        final_fig.savefig(folder / "full_recording.png", dpi=180)
        print(f"Saved {status['rows']} samples; rejected {status['bad']} frames. {folder}")
        if status["error"]:
            print(f"Capture error: {status['error']}")
        plt.show()
    elif status["error"]:
        print(f"Capture error: {status['error']}")


if __name__ == "__main__":
    main()
