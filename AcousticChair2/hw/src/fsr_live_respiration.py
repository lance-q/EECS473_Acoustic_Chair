from pathlib import Path
from datetime import datetime
import csv
import time
import json
import shutil
import winreg

import serial
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal

# User settings
PORT = "COM7"
BAUD = 115200
DURATION_S = "until_Enter"
EXPECTED_INTERVAL_MS = 50
INTERVAL_TOLERANCE_MS = 5
# Digital-only cutoff; the analog RC stage adds its own attenuation.
FILTER_CUTOFF_HZ = 0.3
FILTER_ORDER = 4
# Longer continuous recordings improve true frequency separation.
# Zero-padding interpolates the spectrum without adding measured information.
ZERO_PAD_FACTOR = 8
PEAK_COUNT = 5
PEAK_MIN_REL_PROMINENCE = 0.02
# Set a CSV path to analyze an existing recording without opening the port.
INPUT_CSV = None
EXPERIMENT_TITLE = "FSR_BW4_0p3Hz_live_respiration"
# Resolve the Windows Desktop, including redirected OneDrive desktops.
with winreg.OpenKey(winreg.HKEY_CURRENT_USER,
                    r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders") as key:
    import os
    DESKTOP = Path(os.path.expandvars(winreg.QueryValueEx(key, "Desktop")[0]))
SAFE_TITLE = "".join(c if c.isalnum() or c in "-_" else "_" for c in EXPERIMENT_TITLE)[:40] or "FSR"
SESSION_TIME = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
OUTPUT_DIR = DESKTOP / "FSR_Recordings" / f"{SESSION_TIME}_{SAFE_TITLE}"


def export_recording(path, data):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    stamps = data["t_ms"].astype(np.int64)
    seqs = data["seq"].astype(np.int64)
    dt = np.diff(stamps)
    ds = np.diff(seqs)
    consecutive = dt[(dt > 0) & (ds == 1)]
    # Estimate acquisition cadence from consecutive samples, excluding gaps.
    fs = 1000.0 / np.median(consecutive) if len(consecutive) else None
    fs_text = f"{fs:.3f}" if fs is not None else "unknown"
    epoch_breaks = np.flatnonzero((dt <= 0) | (ds <= 0)) + 1
    epochs = np.split(stamps, epoch_breaks)
    span = sum(float(e[-1] - e[0]) / 1000 for e in epochs)
    base = OUTPUT_DIR / (
        f"{SESSION_TIME}_{SAFE_TITLE}_N{len(data)}_span{span:.3f}s"
        f"_fs{fs_text}Hz_target{DURATION_S}s_{PORT}_baud{BAUD}"
    )
    destination = Path(str(base) + ".csv")
    # Preserve the source CSV when analyzing an existing recording.
    if path.resolve() != destination.resolve():
        if INPUT_CSV:
            shutil.copy2(path, destination)
        else:
            path.rename(destination)
    metadata = {
        "export_time": datetime.now().isoformat(),
        "experiment_title": EXPERIMENT_TITLE,
        "source_csv": str(path),
        "samples": len(data),
        "known_board_span_s": span,
        "cadence_fs_hz_median": fs,
        "target_duration_s": DURATION_S,
        "port_setting": PORT,
        "baud_setting": BAUD,
        "expected_interval_ms": EXPECTED_INTERVAL_MS,
        "interval_tolerance_ms": INTERVAL_TOLERANCE_MS,
        "epochs": len(epochs),
        "note": "Known span includes gaps within epochs; reset downtime is unknown. Port and target are script settings, not verified source metadata.",
    }
    Path(str(base) + "_parameters.json").write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    title = (f"{SESSION_TIME} | {EXPERIMENT_TITLE} | N={len(data)} | "
             f"known span={span:.3f} s | cadence fs={fs_text} Hz\n"
             f"target={DURATION_S} s | {PORT} | baud={BAUD} | "
             f"interval={EXPECTED_INTERVAL_MS} +/- {INTERVAL_TOLERANCE_MS} ms")
    print(f"Desktop output: {OUTPUT_DIR}")
    return base, title


def label_peaks(ax, frequency, values, native_df, xmax=None):
    # Detect local peaks within the visible frequency range.
    upper = frequency[-1] if xmax is None else min(xmax, frequency[-1])
    visible = np.flatnonzero((frequency > 0) & (frequency <= upper))
    if len(visible) < 3 or np.max(values[visible]) <= 0:
        return []
    spacing = frequency[1] - frequency[0]
    distance = max(1, int(np.ceil(2 * native_df / spacing)))
    positions, _ = signal.find_peaks(
        values[visible], distance=distance,
        prominence=PEAK_MIN_REL_PROMINENCE * np.max(values[visible]),
    )
    indices = visible[positions]
    indices = indices[np.argsort(values[indices])[::-1][:PEAK_COUNT]]
    for rank, p in enumerate(indices):
        ax.plot(frequency[p], values[p], "ro", markersize=4)
        ax.annotate(
            f"{frequency[p]:.4f} Hz", xy=(frequency[p], values[p]),
            xytext=(8, 12 + 18 * (rank % 3)), textcoords="offset points",
            fontsize=8, arrowprops={"arrowstyle": "-", "color": "red"},
            bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "none"},
        )
    return indices.tolist()


def butterworth_filter(raw, stamp, valid, breaks):
    """Apply a causal Butterworth filter independently to each valid segment."""
    result = np.full(len(raw), np.nan, dtype=float)
    details = []
    segments = np.split(np.arange(len(raw)), np.flatnonzero(breaks) + 1)
    for indices in segments:
        if not np.all(valid[indices]):
            continue
        if len(indices) < 2:
            result[indices] = raw[indices]
            continue
        t = (stamp[indices] - stamp[indices[0]]) / 1000.0
        fs = (len(indices) - 1) / t[-1]
        if not 0 < FILTER_CUTOFF_HZ < fs / 2:
            raise ValueError("FILTER_CUTOFF_HZ must be between 0 and the segment Nyquist frequency.")
        sos = signal.butter(FILTER_ORDER, FILTER_CUTOFF_HZ, btype="lowpass", fs=fs, output="sos")
        # Filter on a uniform grid, without interpolating across gaps.
        uniform_t = np.linspace(0, t[-1], len(indices))
        samples = np.interp(uniform_t, t, raw[indices])
        # Start at the first measured level to avoid a zero-to-baseline transient.
        zi = signal.sosfilt_zi(sos) * samples[0]
        output, _ = signal.sosfilt(sos, samples, zi=zi)
        result[indices] = np.interp(t, uniform_t, output)
        details.append({"first_row_index": int(indices[0]), "samples": len(indices),
                        "fs_hz": float(fs), "sos": sos.tolist()})
    return result, details


def compute_spectrum(values, fs, nfft):
    """Return a one-sided amplitude spectrum and PSD with matching frequency bins."""
    window = signal.windows.hann(len(values), sym=False)
    frequency = np.fft.rfftfreq(nfft, 1 / fs)
    amplitude = np.abs(np.fft.rfft(values * window, n=nfft)) / window.sum()
    amplitude[1:-1 if nfft % 2 == 0 else None] *= 2
    _, psd = signal.periodogram(values, fs=fs, window=window, detrend=False, nfft=nfft)
    return frequency, amplitude, psd


def analyze(path):
    data = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if len(data) < 2:
        print("Not enough data. Check the port, firmware, and board execution.")
        return
    base, recording_title = export_recording(path, data)
    seq = data["seq"].astype(np.int64)
    stamp = data["t_ms"].astype(np.int64)
    raw = data["raw_adc"].astype(float)
    valid = (data["ok"] == 1) & np.isfinite(raw) & (raw >= 0) & (raw <= 4095)
    ds, dt = np.diff(seq), np.diff(stamp)
    # A reset starts a new time axis; its unknown downtime is not invented.
    reset_edges = (dt <= 0) | (ds <= 0)
    epochs = np.split(np.arange(len(data)), np.flatnonzero(reset_edges) + 1)
    gap_edges = (ds != 1) | (np.abs(dt - EXPECTED_INTERVAL_MS) > INTERVAL_TOLERANCE_MS)
    breaks = gap_edges | ~valid[:-1] | ~valid[1:]
    runs = np.split(np.arange(len(data)), np.flatnonzero(breaks) + 1)
    runs = [r for r in runs if len(r) >= 8 and np.all(valid[r])]
    filtered, filter_details = butterworth_filter(raw, stamp, valid, breaks)
    np.savetxt(
        Path(str(base) + "_butterworth.csv"),
        np.column_stack((seq, stamp, raw, data["ok"], filtered)),
        delimiter=",", fmt=["%d", "%d", "%.0f", "%d", "%.8f"],
        header="seq,t_ms,raw_adc,ok,butterworth_adc", comments="",
    )
    parameters_path = Path(str(base) + "_parameters.json")
    parameters = json.loads(parameters_path.read_text(encoding="utf-8"))
    parameters["time_domain_filter"] = {
        "type": "Causal Butterworth lowpass (SOS)", "order": FILTER_ORDER,
        "digital_cutoff_hz": FILTER_CUTOFF_HZ,
        "sampling": "Measured sample rate per valid continuous segment; uniform interpolation within segments",
        "initialization": "sosfilt_zi multiplied by the first sample; reset at each segment",
        "segments": filter_details,
        "note": "One forward sosfilt pass, not filtfilt. Digital-only -3 dB cutoff; analog RC attenuation is additional. Startup and phase delay are included. Single-sample segments are passed through.",
    }
    parameters_path.write_text(json.dumps(parameters, indent=2, ensure_ascii=False), encoding="utf-8")

    fig, axes = plt.subplots(2 * len(epochs), 1, figsize=(12, 6 * len(epochs)), squeeze=False)
    for epoch_no, indices in enumerate(epochs):
        ax = axes[2 * epoch_no, 0]
        filtered_ax = axes[2 * epoch_no + 1, 0]
        filtered_ax.sharex(ax)
        # Scale the filtered waveform independently from the raw ADC plot.
        origin = stamp[indices[0]]
        # Plot each uninterrupted run independently to leave gaps visible.
        local_breaks = np.flatnonzero(breaks[indices[:-1]]) + 1
        for part in np.split(indices, local_breaks):
            y = np.where(valid[part], raw[part], np.nan)
            ax.plot((stamp[part] - origin) / 1000, y, ".-", color="tab:blue", markersize=2, linewidth=0.8)
            filtered_ax.plot((stamp[part] - origin) / 1000, filtered[part],
                             color="tab:orange", linewidth=1.2)
        for j in indices[:-1]:
            if gap_edges[j]:
                ax.axvspan((stamp[j] - origin) / 1000, (stamp[j+1] - origin) / 1000,
                           color="orange", alpha=0.18)
                filtered_ax.axvspan((stamp[j] - origin) / 1000, (stamp[j+1] - origin) / 1000,
                                   color="orange", alpha=0.18)
        ax.set(title=f"Raw ADC, epoch {epoch_no + 1} (orange = timing/sequence gap)",
               xlabel="Board time from epoch start (s)", ylabel="ADC counts")
        ax.grid(alpha=0.3)
        filtered_ax.set(
            title=f"Causal Butterworth order {FILTER_ORDER}, digital cutoff={FILTER_CUTOFF_HZ:g} Hz | epoch {epoch_no + 1}",
            xlabel="Board time from epoch start (s)", ylabel="Filtered ADC counts",
        )
        filtered_ax.grid(alpha=0.3)
        # Fit each epoch to its finite filtered values with 8 percent padding.
        finite_filtered = filtered[indices]
        finite_filtered = finite_filtered[np.isfinite(finite_filtered)]
        if finite_filtered.size:
            lower = float(np.min(finite_filtered))
            upper = float(np.max(finite_filtered))
            padding = max(0.08 * (upper - lower), 0.5)
            filtered_ax.set_ylim(lower - padding, upper + padding)
    fig.suptitle(recording_title, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(Path(str(base) + "_time.png"), dpi=160)
    print(f"Timing/sequence gaps: {np.count_nonzero(gap_edges)}; invalid ADC rows: {np.count_nonzero(~valid)}")
    if len(epochs) > 1:
        print("Reset/nonmonotonic timestamps detected: epochs shown separately; downtime unknown.")
    if not runs:
        print("No continuous valid segment available for FFT.")
        plt.show(block=False)
        return
    idx = max(runs, key=lambda r: stamp[r[-1]] - stamp[r[0]])
    t = (stamp[idx] - stamp[idx[0]]) / 1000
    fs = (len(idx) - 1) / t[-1]
    uniform_t = np.linspace(0, t[-1], len(idx))
    # Interpolate only small jitter within this uninterrupted segment.
    x = np.interp(uniform_t, t, raw[idx])
    x = signal.detrend(x, type="linear")
    # Use the displayed Butterworth waveform, with the same interpolation and detrending.
    butterworth_x = signal.detrend(np.interp(uniform_t, t, filtered[idx]), type="linear")
    series = {"raw": x, "butterworth": butterworth_x}
    native_df = fs / len(x)
    print(f"FFT segment: seq {seq[idx[0]]}..{seq[idx[-1]]}, N={len(idx)}, span={t[-1]:.3f} s")
    print(f"fs={fs:.4f} Hz; Nyquist={fs/2:.3f} Hz; native bin spacing={native_df:.5f} Hz")
    if t[-1] < 60:
        print("Short recording: collect 60-120 s continuously for better frequency separation.")
    if np.any((raw[idx] == 0) | (raw[idx] == 4095)):
        print("ADC rail values detected: inspect clipping/contact.")
    peak_rows = []
    for method, factor in (("native", 1), ("padded", max(1, int(ZERO_PAD_FACTOR)))):
        nfft = len(x) * factor
        spectra = {name: compute_spectrum(values, fs, nfft) for name, values in series.items()}
        freq = spectra["raw"][0]
        fig_fft, axes_fft = plt.subplots(3, 2, figsize=(16, 12), sharey="row")
        for col, name in enumerate(("raw", "butterworth")):
            f, amplitude, psd = spectra[name]
            color = "tab:blue" if name == "raw" else "tab:orange"
            description = "Raw ADC" if name == "raw" else f"Butterworth order {FILTER_ORDER} ({FILTER_CUTOFF_HZ:g} Hz)"
            axes_fft[0, col].plot(f, amplitude, color=color)
            axes_fft[0, col].set(xlim=(0, fs/2), ylabel="Amplitude (ADC counts)",
                                 title=f"{description}: full-band FFT")
            axes_fft[1, col].plot(f, amplitude, color=color)
            axes_fft[1, col].axvspan(0.1, 0.6, color="green", alpha=0.1)
            axes_fft[1, col].set(xlim=(0, min(2, fs/2)), ylabel="Amplitude (ADC counts)",
                                 title=f"{description}: low-frequency FFT")
            axes_fft[2, col].semilogy(f, np.maximum(psd, np.finfo(float).tiny), color=color)
            axes_fft[2, col].set(xlim=(0, fs/2), ylabel="PSD (counts²/Hz)",
                                 title=f"{description}: full-band PSD")
            for row, values, xmax in ((0, amplitude, None), (1, amplitude, min(2, fs/2)), (2, psd, None)):
                peaks = label_peaks(axes_fft[row, col], f, values, native_df, xmax=xmax)
                for rank, pos in enumerate(peaks, 1):
                    peak_rows.append([method, name, ("full_fft", "low_fft", "full_psd")[row],
                                      rank, f[pos], amplitude[pos], psd[pos]])
                axes_fft[row, col].set_xlabel("Frequency (Hz)")
                axes_fft[row, col].grid(alpha=0.3)
                axes_fft[row, col].margins(y=0.2)
        for row in range(3):
            axes_fft[row, 1].sharex(axes_fft[row, 0])
        fig_fft.suptitle(
            recording_title + "\n" +
            f"RAW vs Butterworth | same segment: N={len(x)}, span={t[-1]:.3f} s, fs={fs:.4f} Hz | linear detrend + Hann\n" +
            f"{method.upper()} FFT: nfft={nfft}, grid={fs/nfft:.5f} Hz, native spacing={native_df:.5f} Hz\n" +
            "Same Y scale per row; peaks are spectral candidates, not physiological classifications.\n" +
            "Zero-padding interpolates only; longer continuous recordings improve true separation. Butterworth startup is included.",
            fontsize=9,
        )
        fig_fft.tight_layout(rect=(0, 0, 1, 0.85))
        fig_fft.savefig(Path(str(base) + f"_{method}_raw_butterworth.png"), dpi=160)
        np.savetxt(
            Path(str(base) + f"_{method}_raw_butterworth.csv"),
            np.column_stack((freq, spectra["raw"][1], spectra["butterworth"][1],
                             spectra["raw"][2], spectra["butterworth"][2])),
            delimiter=",", comments="",
            header="frequency_hz,raw_amplitude_adc,butterworth_amplitude_adc,raw_psd_adc2_per_hz,butterworth_psd_adc2_per_hz",
        )
    with Path(str(base) + "_peaks.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["method", "signal", "view", "rank", "frequency_hz", "amplitude_adc", "psd_adc2_per_hz"])
        writer.writerows(peak_rows)
    parameters = json.loads(parameters_path.read_text(encoding="utf-8"))
    parameters["fft"] = {
        "signals": ["raw_adc", "butterworth_adc"], "samples": len(idx),
        "seq_start": int(seq[idx[0]]), "seq_end": int(seq[idx[-1]]),
        "span_s": float(t[-1]), "fs_hz": float(fs),
        "native_bin_spacing_hz": float(native_df),
        "nfft_padded": len(x) * max(1, int(ZERO_PAD_FACTOR)),
        "window": "Hann", "detrend": "linear", "butterworth_startup_included": True,
        "peak_count_per_view": PEAK_COUNT,
        "minimum_relative_prominence": PEAK_MIN_REL_PROMINENCE,
        "note": "Same continuous segment, time grid, normalization, and window for both signals. Zero-padding does not improve true separation.",
    }
    parameters_path.write_text(json.dumps(parameters, indent=2, ensure_ascii=False), encoding="utf-8")
    plt.show(block=False)




# Live processing uses the existing causal fourth-order Butterworth design.
# The original offline analysis above retains its measured-rate interpolation.
from collections import deque
import threading
import queue
import sys

VELOCITY_WINDOW = 10
MOVEMENT_THRESHOLD_ADC = 130.0
PEAK_WINDOW = 21
# Require a visible rise and fall around the center maximum, in filtered ADC counts.
# This is a local height criterion, not the amplitude of a complete breath cycle.
# Increase to 3.0 or 5.0 for stricter detection; decrease to 1.0 for weak signals.
MIN_LOCAL_PEAK_HEIGHT_ADC = 1.5
MIN_PEAK_INTERVAL_S = 0.8
MAX_PEAK_INTERVAL_S = 15.0
RATE_NEW_WEIGHT = 0.3
LIVE_WINDOW_S = 30.0
PLOT_REFRESH_S = 0.2

LIVE_FIELDS = [
    "seq", "t_ms", "raw_adc", "ok", "plot_time_s", "segment",
    "break_before", "filtered_adc", "postguard_adc", "movement",
    "peak", "peak_time_s", "peak_value_adc", "instant_bpm", "bpm",
]


class RespirationDetector:
    """Port the friend's guard and strict center-maximum detector."""

    def __init__(self):
        self.history = deque(maxlen=VELOCITY_WINDOW)
        self.window = deque(maxlen=PEAK_WINDOW)
        self.safe = None
        self.last_peak = None
        self.bpm = np.nan
        self.instant = np.nan

    def update(self, value, t):
        if self.safe is None:
            self.safe = value
            self.history.extend([value] * VELOCITY_WINDOW)
        moving = abs(value - self.history[0]) > MOVEMENT_THRESHOLD_ADC
        guarded = self.safe if moving else value
        if not moving:
            self.safe = value
        self.history.append(value)
        event = 0
        peak_time = peak_value = np.nan
        # Never estimate an interval across a known movement artifact.
        if moving:
            self.window.clear()
            self.last_peak = None
            self.bpm = self.instant = np.nan
        else:
            self.window.append((t, guarded))
            confirmation_delay = (PEAK_WINDOW // 2) * EXPECTED_INTERVAL_MS / 1000.0
            if self.last_peak is not None and t - self.last_peak >= MAX_PEAK_INTERVAL_S + confirmation_delay:
                self.last_peak = None
                self.bpm = self.instant = np.nan
            if len(self.window) == PEAK_WINDOW:
                middle = PEAK_WINDOW // 2
                pt, pv = self.window[middle]
                unique_max = all(pv > v for i, (_, v) in enumerate(self.window) if i != middle)
                # Reject tiny maxima even when they are the largest sample in the window.
                left_floor = min(v for _, v in list(self.window)[:middle])
                right_floor = min(v for _, v in list(self.window)[middle + 1:])
                local_height = min(pv - left_floor, pv - right_floor)
                strong_enough = local_height >= MIN_LOCAL_PEAK_HEIGHT_ADC
                interval = None if self.last_peak is None else pt - self.last_peak
                if unique_max and strong_enough and (interval is None or interval > MIN_PEAK_INTERVAL_S):
                    event, peak_time, peak_value = 1, pt, pv
                    if interval is not None and interval < MAX_PEAK_INTERVAL_S:
                        self.instant = 60.0 / interval
                        self.bpm = self.instant if not np.isfinite(self.bpm) else (
                            (1 - RATE_NEW_WEIGHT) * self.bpm + RATE_NEW_WEIGHT * self.instant)
                    self.last_peak = pt
        return guarded, int(moving), event, peak_time, peak_value, self.instant, self.bpm


class LiveProcessor:
    """Maintain causal SOS state at the configured 50 ms sampling cadence."""

    def __init__(self):
        self.sos = signal.butter(FILTER_ORDER, FILTER_CUTOFF_HZ, btype="lowpass",
                                 fs=1000.0 / EXPECTED_INTERVAL_MS, output="sos")
        self.zi = None
        self.detector = RespirationDetector()
        self.previous = None
        self.plot_time = 0.0
        self.segment = -1

    def update(self, seq, stamp, raw, ok):
        valid = ok == 1 and 0 <= raw <= 4095
        broken = self.previous is None
        if self.previous is not None:
            ps, pt, pv = self.previous
            dt = stamp - pt
            broken = seq - ps != 1 or abs(dt - EXPECTED_INTERVAL_MS) > INTERVAL_TOLERANCE_MS or not pv
            # Preserve known gaps; reset downtime cannot be reconstructed.
            self.plot_time += dt / 1000.0 if dt > 0 and seq > ps else EXPECTED_INTERVAL_MS / 1000.0
        broken = broken or not valid
        if broken:
            self.zi = None
            self.detector = RespirationDetector()
            self.segment += 1
        self.previous = (seq, stamp, valid)
        if valid:
            if self.zi is None:
                self.zi = signal.sosfilt_zi(self.sos) * raw
            y, self.zi = signal.sosfilt(self.sos, [float(raw)], zi=self.zi)
            filtered = float(y[0])
            guarded, moving, event, pt, pv, instant, bpm = self.detector.update(filtered, self.plot_time)
        else:
            filtered = guarded = pt = pv = instant = bpm = np.nan
            moving = event = 0
        return [seq, stamp, raw, ok, self.plot_time, self.segment, int(broken),
                filtered, guarded, moving, event, pt, pv, instant, bpm]


def parse_packet(packet):
    values = list(map(int, packet.decode("ascii").strip().split(",")))
    if len(values) != 4:
        raise ValueError("Expected seq,t_ms,raw_adc,ok")
    seq, stamp, raw, ok = values
    if not (0 <= seq < 2**32 and 0 <= stamp < 2**32 and 0 <= raw <= 4095 and ok in (0, 1)):
        raise ValueError("Invalid field range")
    return values


def capture_worker(stop, updates, raw_path, live_path, status):
    processor = LiveProcessor()
    try:
        with serial.Serial(PORT, BAUD, timeout=0.1) as ser, raw_path.open(
                "w", newline="", encoding="utf-8") as raw_file, live_path.open(
                "w", newline="", encoding="utf-8") as live_file:
            raw_writer, live_writer = csv.writer(raw_file), csv.writer(live_file)
            raw_writer.writerow(["seq", "t_ms", "raw_adc", "ok"])
            live_writer.writerow(LIVE_FIELDS)
            ser.reset_input_buffer()
            pending, synchronized = b"", False
            last_flush = time.monotonic()
            while not stop.is_set():
                pending += ser.read(max(1, min(ser.in_waiting, 4096)))
                while b"\n" in pending:
                    packet, pending = pending.split(b"\n", 1)
                    if not synchronized:
                        synchronized = True
                        continue
                    try:
                        values = parse_packet(packet)
                    except (ValueError, UnicodeDecodeError):
                        status["rejected_lines"] += 1
                        continue
                    row = processor.update(*values)
                    raw_writer.writerow(values)
                    live_writer.writerow(row)
                    status["samples"] += 1
                    status["last_received"] = time.monotonic()
                    # Display updates can be dropped; both CSV files retain every row.
                    try:
                        updates.put_nowait(row)
                    except queue.Full:
                        status["display_drops"] += 1
                if len(pending) > 4096:
                    pending, synchronized = b"", False
                    status["rejected_lines"] += 1
                if time.monotonic() - last_flush >= 1:
                    raw_file.flush()
                    live_file.flush()
                    last_flush = time.monotonic()
    except Exception as exc:
        status["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        stop.set()


def make_live_figure():
    fig, axes = plt.subplots(5, 1, figsize=(12, 10), sharex=True)
    labels = ["Raw ADC", "Butterworth ADC", "PostGuard ADC", "Detection flags", "Rate (breaths/min)"]
    lines = []
    for ax, label, color in zip(axes, labels, ["tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple"]):
        line, = ax.plot([], [], color=color, linewidth=1)
        lines.append(line)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
    lines[3].set_drawstyle("steps-post")
    lines[3].set_label("Peak confirmation = 1")
    movement, = axes[3].plot([], [], color="gray", drawstyle="steps-post", alpha=0.6, label="Movement = 1")
    markers, = axes[2].plot([], [], "ro", markersize=4, label="Confirmed local maximum")
    axes[2].legend(loc="upper right")
    axes[3].legend(loc="upper right")
    axes[3].set_ylim(-0.1, 1.3)
    axes[-1].set_xlabel("Stitched board time (s); downtime at resets is unknown")
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    return fig, axes, lines, movement, markers


def plot_arrays(rows):
    a = np.asarray(rows, dtype=float)
    # Insert NaNs before breaks, leaving the first real sample intact.
    expanded = []
    for i, row in enumerate(a):
        if i and (row[6] or row[0] != a[i-1, 0] + 1):
            expanded.append(np.full(len(LIVE_FIELDS), np.nan))
        copy = row.copy()
        if not row[3]:
            copy[2] = np.nan
        expanded.append(copy)
    return a, np.asarray(expanded)


def update_figure(view, rows, live=True, status_text=""):
    fig, axes, lines, movement, markers = view
    a, p = plot_arrays(rows)
    for line, col in zip(lines, [2, 7, 8, 10, 14]):
        line.set_data(p[:, 4], p[:, col])
    movement.set_data(p[:, 4], p[:, 9])
    peaks = a[a[:, 10] == 1]
    markers.set_data(peaks[:, 11], peaks[:, 12])
    for ax in [axes[0], axes[1], axes[2], axes[4]]:
        ax.relim()
        ax.autoscale_view(scalex=False, scaley=True)
        ax.margins(y=0.1)
    right = max(a[-1, 4], 1.0)
    axes[-1].set_xlim(max(0, right - LIVE_WINDOW_S) if live else 0, right + 0.1)
    bpm = a[-1, 14]
    rate = f"{bpm:.2f}" if np.isfinite(bpm) else "--"
    fig.suptitle(
        f"{'LIVE' if live else 'Recorded live processing'} | BW{FILTER_ORDER}, {FILTER_CUTOFF_HZ:g} Hz | "
        f"Rate candidate: {rate} breaths/min\n"
        f"Peak={int(a[-1, 10])} | Movement={int(a[-1, 9])} | {status_text}\n" +
        ("Enter in terminal or plot to stop | " if live else "Saved recording | ") +
        "Peak confirmation delay: 10 samples (~0.5 s) + filter delay",
        fontsize=10)
    fig.canvas.draw_idle()


def wait_for_enter(stop):
    try:
        input()
    except (EOFError, OSError):
        return
    stop.set()


def save_live_summary(live_path, status):
    data = np.atleast_1d(np.genfromtxt(live_path, delimiter=",", names=True))
    if not len(data):
        return
    rows = np.column_stack([data[name] for name in LIVE_FIELDS])
    view = make_live_figure()
    update_figure(view, rows, live=False, status_text=f"N={len(rows)} | {SESSION_TIME}")
    base = live_path.with_suffix("")
    view[0].savefig(str(base) + "_time.png", dpi=160)
    np.savetxt(str(base) + "_events.csv", rows[rows[:, 10] == 1], delimiter=",",
               header=",".join(LIVE_FIELDS), comments="")
    metadata = {
        "status": status, "filter_order": FILTER_ORDER, "cutoff_hz": FILTER_CUTOFF_HZ,
        "live_fs_hz": 1000 / EXPECTED_INTERVAL_MS, "velocity_samples": VELOCITY_WINDOW,
        "movement_threshold_counts": MOVEMENT_THRESHOLD_ADC, "peak_window_samples": PEAK_WINDOW,
        "minimum_peak_interval_s": MIN_PEAK_INTERVAL_S, "maximum_peak_interval_s": MAX_PEAK_INTERVAL_S,
        "minimum_local_peak_height_adc": MIN_LOCAL_PEAK_HEIGHT_ADC,
        "local_peak_height_definition": "min(center - left minimum, center - right minimum) within the 21-sample PostGuard window",
        "rate_new_weight": RATE_NEW_WEIGHT,
        "peak_flag_time": "Confirmation sample; peak_time_s records the earlier center maximum",
        "reset_policy": "Filter and detector reset at timing/sequence gaps or invalid ADC; movement clears detector history and rate",
        "live_vs_offline": "Live uses nominal 20 Hz causal SOS; original offline FFT uses measured rate and uniform interpolation per segment. Results may differ with timing jitter.",
        "limitation": "Movement is a filtered-slope threshold, not verified motion. Peaks and rate are candidates. Last 10 samples cannot yet be confirmed. No-rate is NaN, not zero.",
    }
    Path(str(base) + "_settings.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")


def main():
    if INPUT_CSV:
        # Replay the causal detector and retain the original offline FFT analysis.
        OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        live_path = OUTPUT_DIR / f"{SESSION_TIME}_{SAFE_TITLE}_replay.csv"
        processor = LiveProcessor()
        with Path(INPUT_CSV).open(newline="", encoding="utf-8-sig") as src, live_path.open("w", newline="", encoding="utf-8") as dst:
            writer = csv.writer(dst)
            writer.writerow(LIVE_FIELDS)
            for row in csv.DictReader(src):
                writer.writerow(processor.update(*(int(float(row[k])) for k in ["seq", "t_ms", "raw_adc", "ok"])))
        save_live_summary(live_path, {"mode": "offline replay"})
        analyze(Path(INPUT_CSV))
        plt.show(block=True)
        return
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    raw_path = OUTPUT_DIR / f"{SESSION_TIME}_{SAFE_TITLE}_raw.csv"
    live_path = OUTPUT_DIR / f"{SESSION_TIME}_{SAFE_TITLE}_live.csv"
    stop = threading.Event()
    updates = queue.Queue(maxsize=10000)
    status = {"samples": 0, "rejected_lines": 0, "display_drops": 0,
              "last_received": time.monotonic(), "error": None}
    view = make_live_figure()
    view[0].suptitle(f"Waiting for {PORT} at {BAUD} baud. Press Enter to stop.")
    view[0].canvas.mpl_connect("key_press_event", lambda event: stop.set() if event.key in ("enter", "return") else None)
    view[0].canvas.mpl_connect("close_event", lambda event: stop.set())
    worker = threading.Thread(target=capture_worker, args=(stop, updates, raw_path, live_path, status), daemon=True)
    worker.start()
    threading.Thread(target=wait_for_enter, args=(stop,), daemon=True).start()
    print(f"Recording {PORT}, {BAUD} baud until Enter.\nRaw: {raw_path}\nLive: {live_path}")
    plt.show(block=False)
    recent = deque()
    last_draw = 0.0
    try:
        while not stop.is_set():
            for _ in range(10000):
                try:
                    recent.append(updates.get_nowait())
                except queue.Empty:
                    break
            if recent:
                while len(recent) > 1 and recent[0][4] < recent[-1][4] - LIVE_WINDOW_S:
                    recent.popleft()
            now = time.monotonic()
            if now - last_draw >= PLOT_REFRESH_S:
                idle = now - status["last_received"]
                note = f"N={status['samples']} | rejected={status['rejected_lines']}"
                if idle > 5:
                    note += f" | NO DATA for {idle:.0f} s: check port/firmware"
                if recent:
                    # Do not display a stale rate as a current measurement during a stall.
                    visible = list(recent)
                    if idle > 5:
                        visible[-1] = visible[-1].copy()
                        visible[-1][14] = np.nan
                    update_figure(view, visible, status_text=note)
                else:
                    view[0].suptitle(f"Waiting for {PORT} | {note}\nEnter to stop")
                    view[0].canvas.draw_idle()
                last_draw = now
            plt.pause(0.02)
    except KeyboardInterrupt:
        stop.set()
    finally:
        stop.set()
        worker.join()
        plt.close(view[0])
    print(f"Stopped. Saved {status['samples']} rows. Output: {OUTPUT_DIR}")
    if status["error"]:
        print(f"Capture error: {status['error']}")
    if status["samples"]:
        save_live_summary(live_path, status)
    if status["samples"] >= 2:
        # Keep the original offline filter, full-band FFT, padding, and exports.
        analyze(raw_path)
    plt.show(block=True)


if __name__ == "__main__":
    main()
