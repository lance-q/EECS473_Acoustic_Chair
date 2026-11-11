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
                writer.writerow(["channel"] + FIELDS)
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
                            if len(row) != 12 or row[0] not in (1, 2) or row[4] not in (0, 1) or row[7] not in (0, 1) or row[8] not in (0, 1):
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

    fig, axes = plt.subplots(2, 1, figsize=(13, 9))
    views = []
    for channel, ax in enumerate(axes):
        flags = ax.twinx()
        waveform, = ax.plot([], [], color="tab:blue", label="Filtered ADC")
        markers, = ax.plot([], [], "ro", label="Detected peak")
        breath, = flags.step([], [], where="post", color="tab:red", label="Breath 0/1")
        motion, = flags.step([], [], where="post", color="tab:green", label="Movement +2")
        flags.set(ylim=(-.2, 3.4), yticks=[0, 1, 2, 3],
                  yticklabels=["Breath 0", "Breath 1", "Move 0", "Move 1"])
        ax.set(xlabel="Board time within each recording epoch (s)", ylabel="ADC counts")
        ax.legend(handles=[waveform, markers, breath, motion], fontsize=8, loc="upper left")
        ax.grid(alpha=.25)
        views.append(dict(ax=ax, waveform=waveform, markers=markers, breath=breath,
                          motion=motion, rows=deque(), peaks=deque(), previous=None,
                          origin=None, elapsed=0.0, rate=RollingBreathRate(), bpm=None,
                          received=time.monotonic(), count=0))
    fig.tight_layout()
    fig.canvas.mpl_connect("key_press_event", lambda event: stop.set() if event.key in ("enter", "return") else None)
    fig.canvas.mpl_connect("close_event", lambda event: stop.set())
    worker = threading.Thread(target=receive, daemon=True)
    worker.start()
    threading.Thread(target=keyboard, daemon=True).start()
    print(f"Recording PA0 and PA1 from {PORT}. Enter to stop. CSV: {path}")
    plt.show(block=False)
    try:
        while not stop.is_set():
            for _ in range(10000):
                try:
                    packet = updates.get_nowait()
                except queue.Empty:
                    break
                view = views[packet[0]-1]
                row = packet[1:]
                previous = view["previous"]
                reset = previous is not None and (row[0] <= previous[0] or row[1] <= previous[1])
                gap = previous is not None and (row[0] != previous[0]+1 or not 45 <= row[1]-previous[1] <= 55 or not previous[3])
                if view["origin"] is None or reset:
                    view["origin"] = row[1]
                    view["rows"].clear()
                    view["peaks"].clear()
                t = (row[1]-view["origin"])/1000
                if gap:
                    view["rows"].append([t, np.nan, np.nan, np.nan])
                view["rows"].append([t, row[4]/1000 if row[3] else np.nan,
                                     row[7] if row[3] else np.nan, row[6]+2 if row[3] else np.nan])
                if row[7] and row[3]:
                    view["peaks"].append([t-((row[1]-row[9]) % 2**32)/1000,row[10]/1000])
                view["bpm"] = view["rate"].update(t, detected=bool(row[7]),
                    usable=bool(row[3]) and not row[6], gap=gap)
                view["previous"], view["elapsed"] = row, t
                view["received"] = time.monotonic()
                view["count"] += 1
            for channel, view in enumerate(views):
                t = view["elapsed"]
                for name in ("rows", "peaks"):
                    while view[name] and view[name][0][0] < t-WINDOW_S:
                        view[name].popleft()
                if view["rows"]:
                    data = np.asarray(view["rows"])
                    for name, column in (("waveform",1),("breath",2),("motion",3)):
                        view[name].set_data(data[:,0],data[:,column])
                    peaks = np.asarray(view["peaks"])
                    view["markers"].set_data(peaks[:,0] if peaks.size else [],peaks[:,1] if peaks.size else [])
                    view["ax"].relim()
                    view["ax"].autoscale_view(scalex=False)
                    view["ax"].set_xlim(max(0,t-WINDOW_S),max(1,t+.1))
                idle = time.monotonic()-view["received"]
                rate = "--" if view["bpm"] is None or idle>1 else f"{view['bpm']:.1f}"
                view["ax"].set_title(f"FSR {channel+1} / PA{channel} | 0.3 Hz BW4 | RR (30 s): {rate} /min | N={view['count']}" +
                                      (" | NO DATA" if idle>5 else ""))
            fig.canvas.draw_idle()
            plt.pause(.05)
    except KeyboardInterrupt:
        stop.set()
    finally:
        stop.set()
        worker.join()
        fig.savefig(folder / "last_window.png", dpi=160)
        plt.close(fig)
    print(f"Saved {status['count']} rows. Rejected {status['bad']} lines. Output: {folder}")
    if status["error"]:
        print(status["error"])


if __name__ == "__main__":
    main()
