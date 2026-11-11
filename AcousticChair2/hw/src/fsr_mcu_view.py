from pathlib import Path
from datetime import datetime
from collections import deque
import csv
import os
import queue
import threading
import time
import winreg
import serial
import numpy as np
import matplotlib.pyplot as plt

PORT = "COM7"
BAUD = 115200
WINDOW_S = 30
RATE_WINDOW_S = 30.0
RATE_MIN_OBSERVATION_S = 15.0
FIELDS = "seq,t_ms,raw_adc,ok,filtered_milli,postguard_milli,movement,peak,bpm_milli,peak_t_ms,peak_value_milli".split(",")


class RollingBreathRate:
    """Count confirmed breaths over continuous, usable board time."""

    def __init__(self):
        self.start = None
        self.events = deque()

    def update(self, now, *, detected, usable, gap):
        if gap or not usable:
            self.start = None
            self.events.clear()
        if not usable:
            return None
        if self.start is None:
            self.start = now
        if detected:
            self.events.append(now)
        cutoff = max(self.start, now - RATE_WINDOW_S)
        while self.events and self.events[0] <= cutoff:
            self.events.popleft()
        elapsed = now - cutoff
        if elapsed < RATE_MIN_OBSERVATION_S:
            return None
        return 60.0 * len(self.events) / elapsed


def main():
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER,
                       r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders") as key:
        desktop = Path(os.path.expandvars(winreg.QueryValueEx(key, "Desktop")[0]))
    folder = desktop / "FSR_Recordings" / f"{datetime.now():%Y%m%d_%H%M%S}_MCU"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "samples.csv"
    stop = threading.Event()
    updates = queue.Queue(maxsize=10000)
    status = {"count": 0, "bad": 0, "error": None, "last": time.monotonic()}

    def receive():
        try:
            with serial.Serial(PORT, BAUD, timeout=.1) as port, path.open("w", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(FIELDS)
                pending = b""
                port.reset_input_buffer()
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
                            if len(row) != 11 or row[3] not in (0, 1) or row[6] not in (0, 1) or row[7] not in (0, 1):
                                raise ValueError
                        except (ValueError, UnicodeDecodeError):
                            status["bad"] += 1
                            continue
                        writer.writerow(row)
                        status["count"] += 1
                        status["last"] = time.monotonic()
                        try:
                            updates.put_nowait(row)
                        except queue.Full:
                            pass
                    if len(pending) > 4096:
                        pending = b""
                        synchronized = False
                    if time.monotonic() - flushed > 1:
                        output.flush()
                        flushed = time.monotonic()
        except Exception as exc:
            status["error"] = str(exc)
        finally:
            stop.set()

    def keyboard():
        try:
            input()
            stop.set()
        except (EOFError, OSError):
            pass

    fig, ax = plt.subplots(figsize=(13, 6))
    flags = ax.twinx()
    waveform, = ax.plot([], [], color="tab:blue", label="MCU filtered ADC")
    points, = ax.plot([], [], "ro", label="Detected peak")
    breath, = flags.step([], [], where="post", color="tab:red", label="Breath detected (0/1)")
    motion, = flags.step([], [], where="post", color="tab:green", label="Movement (offset +2)")
    flags.set(ylim=(-.2, 3.4), yticks=[0, 1, 2, 3], yticklabels=["Breath 0", "Breath 1", "Move 0", "Move 1"])
    ax.set(xlabel="Stitched board time (s)", ylabel="Filtered ADC counts")
    ax.grid(alpha=.25)
    ax.legend(handles=[waveform, points, breath, motion], loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.canvas.mpl_connect("key_press_event", lambda event: stop.set() if event.key in ("enter", "return") else None)
    fig.canvas.mpl_connect("close_event", lambda event: stop.set())
    worker = threading.Thread(target=receive, daemon=True)
    worker.start()
    threading.Thread(target=keyboard, daemon=True).start()
    print(f"Recording {PORT}. Press Enter to stop. Saving to {path}")
    rows = deque()
    peaks = deque()
    previous = None
    rate_estimator = RollingBreathRate()
    rate_bpm = None
    display_time = 0.0
    plt.show(block=False)
    try:
        while not stop.is_set():
            for _ in range(10000):
                try:
                    row = updates.get_nowait()
                except queue.Empty:
                    break
                broken = False
                if previous is not None:
                    dt = row[1] - previous[1]
                    display_time += dt/1000 if dt > 0 and row[0] > previous[0] else .05
                    broken = row[0] != previous[0]+1 or not 45 <= dt <= 55 or not previous[3]
                if broken:
                    rows.append([display_time, np.nan, np.nan, np.nan])
                rows.append([display_time, row[4]/1000 if row[3] else np.nan,
                             row[7] if row[3] else np.nan, row[6]+2 if row[3] else np.nan])
                if row[7] and row[3]:
                    delay = ((row[1]-row[9]) % 2**32)/1000
                    peaks.append([display_time-delay, row[10]/1000])
                rate_bpm = rate_estimator.update(
                    display_time, detected=bool(row[7]),
                    usable=bool(row[3]) and not row[6], gap=broken,
                )
                previous = row
            while rows and rows[0][0] < display_time-WINDOW_S:
                rows.popleft()
            while peaks and peaks[0][0] < display_time-WINDOW_S:
                peaks.popleft()
            if rows:
                data = np.asarray(rows)
                waveform.set_data(data[:, 0], data[:, 1])
                breath.set_data(data[:, 0], data[:, 2])
                motion.set_data(data[:, 0], data[:, 3])
                if peaks:
                    peak_data = np.asarray(peaks)
                    points.set_data(peak_data[:, 0], peak_data[:, 1])
                else:
                    points.set_data([], [])
                ax.relim()
                ax.autoscale_view(scalex=False)
                ax.set_xlim(max(0, display_time-WINDOW_S), max(1, display_time+.1))
            idle = time.monotonic()-status["last"]
            rate = "--" if rate_bpm is None or idle > 1.0 else f"{rate_bpm:.1f}"
            ax.set_title(f"MCU Butterworth 4th order, 0.3 Hz | Respiration (30 s window): {rate} breaths/min | N={status['count']} | rejected={status['bad']}" +
                         (f" | No data {idle:.0f}s" if idle > 5 else ""))
            fig.canvas.draw_idle()
            plt.pause(.05)
    except KeyboardInterrupt:
        stop.set()
    finally:
        stop.set()
        worker.join()
        fig.savefig(folder / "last_window.png", dpi=160)
        plt.close(fig)
    print(f"Saved {status['count']} rows to {path}")
    if status["error"]:
        print(status["error"])


if __name__ == "__main__":
    main()
