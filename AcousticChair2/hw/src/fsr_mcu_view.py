from pathlib import Path
from datetime import datetime
from collections import deque
import csv
import json
import os
import queue
import threading
import time

import numpy as np
import matplotlib.pyplot as plt
import serial

PORT = "COM3"
BAUD = 115200
FILTER_LABEL = "BW4 0.4 Hz"  # Display only; the MCU controls the filter.
MATCH_WINDOW_S = 0.8  # Maximum peak-time separation between different sensors.
DETECTOR_LOOKAHEAD_S = 0.65  # MCU needs about 0.5 s to confirm a local maximum.
FUSION_DELAY_S = MATCH_WINDOW_S + DETECTOR_LOOKAHEAD_S
RATE_WINDOW_S = 30.0
RATE_MIN_OBSERVATION_S = 15.0
LIVE_WINDOW_S = 30.0
FIELDS = "channel,seq,t_ms,raw_adc,ok,filtered_milli,postguard_milli,movement,peak,bpm_milli,peak_t_ms,peak_value_milli".split(",")


class Fusion:
    """Finalize oldest peaks, pairing at most one event from each sensor."""

    def __init__(self):
        self.pending = []

    def add(self, channel, stamp):
        self.pending.append((stamp, channel))
        self.pending.sort()

    # Choose 1 or 2 or combine the signals. generate events
    def events(self, now):
        result = []
        while self.pending and self.pending[0][0] <= now - FUSION_DELAY_S:
            first = self.pending.pop(0)
            matches = [(abs(p[0] - first[0]), i) for i, p in enumerate(self.pending)
                       if p[1] != first[1] and abs(p[0] - first[0]) <= MATCH_WINDOW_S]
            second = self.pending.pop(min(matches)[1]) if matches else None
            # Keep the earliest peak as the common event time; no fabricated waveform.
            result.append((first[0], "1+2" if second else str(first[1]),
                           first[0] if first[1] == 1 else (second[0] if second else None),
                           first[0] if first[1] == 2 else (second[0] if second else None)))
        return result


class Process:
    def __init__(self, event_writer, rate_writer):
        self.event_writer, self.rate_writer = event_writer, rate_writer
        self.samples = [[], []]
        self.peaks = [[], []]
        self.events, self.rates = [], []
        self.epoch = -1
        self.origin = None
        self.previous = [None, None]
        self.latest = [None, None]
        self.quality = deque()
        self.fusion = Fusion()
        self.rate_events = deque()
        self.rate_start = None
        self.now = 0.0
        self.last_rate_time = -1.0

    #  Parsing the message received
    def parsing(self, row):
        ch, seq, tick, raw, ok, filt, guard, move, peak, bpm, peak_tick, peak_value = row
        i = ch - 1
        prev = self.previous[i]
        if self.origin is None or (prev and (seq < prev[0] or tick < prev[1])):
            self.epoch += 1
            self.origin = tick
            self.previous = [None, None]
            self.latest = [None, None]
            self.quality.clear()
            self.fusion = Fusion()
            self.rate_events.clear()
            self.rate_start = None
            self.last_rate_time = -1.0
            prev = None
        if prev and seq == prev[0]:
            return
        t = (tick - self.origin) / 1000.0
        gap = prev is not None and (seq != prev[0] + 1 or not 45 <= tick - prev[1] <= 55)
        prior_times = [s[0] for s in self.latest if s is not None]
        if prior_times and t - max(prior_times) > 0.15:
            self.quality.append((max(prior_times) + 0.15, False))
        if gap:
            self.samples[i].append((self.epoch, t, np.nan, np.nan))
        self.samples[i].append((self.epoch, t, filt / 1000 if ok else np.nan,
                                float(move) if ok else np.nan))
        usable = bool(ok and not move and not gap)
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

    # Calculate the respiration rate
    def cal_respiration(self):
        for event in self.fusion.events(self.now):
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


def draw(axes, record, full=False, stale=False):
    epoch = record.epoch
    lo = 0 if full else max(0, record.now - LIVE_WINDOW_S)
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
        axes[i].set(title=f"FSR{i+1} / PA{i} | {FILTER_LABEL}", ylabel="ADC counts")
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
    axes[2].axvspan(max(lo, record.now - FUSION_DELAY_S), hi, color="gray", alpha=.15)
    axes[2].set(ylim=(-.1, 1.4), yticks=[0, 1], ylabel="OR detection",
                title="Merged breaths: 1 / 2 / 1+2 | Gray: awaiting confirmation")
    rates = [r for r in record.rates if r[0] == epoch and r[1] >= lo]
    value = "--"
    if rates:
        a = np.asarray(rates)
        axes[3].plot(a[:, 1], a[:, 2], color="tab:green")
        if np.isfinite(a[-1, 2]) and not stale:
            value = f"{a[-1, 2]:.1f}"
    axes[3].set(title=f"OR respiration rate: {value} /min | Rolling 30 s; minimum 15 s",
                xlabel="Board time in current epoch (s)", ylabel="Breaths/min")
    axes[3].set_ylim(bottom=0)


def main():
    folder = desktop_path() / "FSR_Processs" / f"{datetime.now():%Y%m%d_%H%M%S_%f}_dual_OR"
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
                pending = b""
                synchronized = False
                flushed = time.monotonic()
                while not stop.is_set():
                    pending += port.read(max(1, min(port.in_waiting, 4096)))
                    while b"\n" in pending:
                        packet, pending = pending.split(b"\n", 1)
                        if not synchronized:
                            synchronized = True
                            continue
                        try:
                            row = list(map(int, packet.decode("ascii").strip().split(",")))
                            if len(row) != 12 or row[0] not in (1, 2) or any(row[i] not in (0, 1) for i in (4, 7, 8)):
                                raise ValueError
                        except (ValueError, UnicodeDecodeError):
                            status["bad"] += 1
                            continue
                        writer.writerow(row)
                        status["rows"] += 1
                        status["last"] = time.monotonic()
                        # Stop explicitly rather than silently lose live detections.
                        updates.put(row, timeout=1)
                    if len(pending) > 4096:
                        pending = b""
                        synchronized = False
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

    fig, axes = plt.subplots(4, 1, figsize=(13, 11), sharex=True,
                             gridspec_kw={"height_ratios": [2, 2, 1, 1]})
    fig.canvas.mpl_connect("key_press_event", lambda e: stop.set() if e.key in ("enter", "return") else None)
    fig.canvas.mpl_connect("close_event", lambda e: stop.set())
    with (folder / "merged_events.csv").open("w", newline="") as eo, (folder / "rate.csv").open("w", newline="") as ro:
        ew, rw = csv.writer(eo), csv.writer(ro)
        ew.writerow(["epoch", "event_s", "source", "fsr1_peak_s", "fsr2_peak_s"])
        rw.writerow(["epoch", "time_s", "breaths_per_min"])
        record = Process(ew, rw)
        worker = threading.Thread(target=receive, daemon=True)
        worker.start()
        threading.Thread(target=keyboard, daemon=True).start()
        print(f"Recording {PORT}, {BAUD} baud. Enter to stop. Output: {folder}")
        plt.show(block=False)
        try:
            while not stop.is_set():
                while True:
                    try:
                        record.parsing(updates.get_nowait())
                    except queue.Empty:
                        break
                record.cal_respiration()
                stale = time.monotonic() - status["last"] > 1
                draw(axes, record, stale=stale)
                fig.suptitle("NO UART DATA" if stale else "Dual FSR: timestamp-based OR fusion")
                fig.tight_layout()
                plt.pause(.15)
                eo.flush()
                ro.flush()
        except KeyboardInterrupt:
            stop.set()
        finally:
            stop.set()
            worker.join(timeout=2)
            while not updates.empty():
                record.parsing(updates.get_nowait())
            record.cal_respiration()
            # End-of-record events lack a complete matching window; save separately.
            with (folder / "pending_events.csv").open("w", newline="") as out:
                writer = csv.writer(out)
                writer.writerow(["epoch", "peak_s", "channel"])
                writer.writerows((record.epoch, t, ch) for t, ch in record.fusion.pending)
            draw(axes, record)
            fig.savefig(folder / "last_window.png", dpi=160)
            plt.close(fig)
    if record.epoch >= 0:
        final_fig, final_axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                                            gridspec_kw={"height_ratios": [2, 2, 1, 1]})
        draw(final_axes, record, full=True)
        final_fig.suptitle("Completed recording (latest board epoch)")
        final_fig.tight_layout()
        final_fig.savefig(folder / "full_recording.png", dpi=180)
        print(f"Saved {status['rows']} samples; rejected {status['bad']} lines. {folder}")
        if status["error"]:
            print(f"Capture error: {status['error']}")
        plt.show()
    elif status["error"]:
        print(f"Capture error: {status['error']}")


if __name__ == "__main__":
    main()
