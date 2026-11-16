"""Analyze raw FSR CSV recordings with an FFT, Welch PSD, and STFT.

Run ``python -m laptop_interface.fsr_spectrum --help`` from AcousticChair2.
The input can be a GUI recording, a standalone samples.csv, or a directory
containing samples.csv. Analysis never modifies the input recording.
"""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
from scipy import signal


@dataclass
class Sample:
    time_s: float
    raw_adc: float
    valid: bool
    seq: object = None


def recording_path(path):
    """Find the raw recording when a standalone recording folder is supplied."""
    path = Path(path).expanduser()
    if path.is_file():
        return path
    if not path.is_dir():
        raise ValueError("Input file or directory does not exist: {}".format(path))
    samples = path / "samples.csv"
    if samples.is_file():
        return samples
    candidates = []
    for candidate in path.glob("*.csv"):
        with candidate.open(newline="", encoding="utf-8-sig") as stream:
            fields = next(csv.reader(stream), [])
        fields = {name.strip().lower() for name in fields}
        if "raw_adc" in fields and fields.intersection({"time_s", "board_t_ms", "t_ms"}):
            candidates.append(candidate)
    if len(candidates) != 1:
        raise ValueError("Expected one raw FSR CSV in {}; found {}. Specify the CSV file.".format(
            path, len(candidates)))
    return candidates[0]


def read_recording(path):
    """Return {(channel, epoch): samples}, preserving acquisition order.

    GUI CSVs already have epoch numbers. For older recordings without them, a
    backwards timestamp or sequence number starts a separate epoch per channel.
    """
    groups = {}
    previous = {}
    implicit_epoch = {}
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames:
            raise ValueError("CSV has no header")
        fields = {name.strip().lower(): name for name in reader.fieldnames if name}
        if "raw_adc" not in fields:
            raise ValueError("CSV must contain a raw_adc column")
        time_field = next((key for key in ("time_s", "board_t_ms", "t_ms") if key in fields), None)
        if time_field is None:
            raise ValueError("CSV must contain time_s, board_t_ms, or t_ms")
        ok_field = next((key for key in ("adc_ok", "ok") if key in fields), None)

        for line, source in enumerate(reader, start=2):
            row = {key: source.get(original, "") for key, original in fields.items()}
            channel = str(row.get("channel") or "1").strip()
            try:
                stamp = float(row[time_field])
                if not math.isfinite(stamp):
                    raise ValueError
            except (TypeError, ValueError):
                raise ValueError("Invalid {} at CSV line {}".format(time_field, line))
            if time_field != "time_s":
                stamp /= 1000.0
            try:
                raw = float(row["raw_adc"])
            except (TypeError, ValueError):
                raw = float("nan")
            try:
                valid = math.isfinite(raw) and (ok_field is None or float(row[ok_field]) == 1.0)
            except (TypeError, ValueError):
                valid = False
            try:
                sequence = float(row.get("seq", ""))
                seq = int(sequence) if math.isfinite(sequence) and sequence.is_integer() else None
            except (TypeError, ValueError, OverflowError):
                seq = None
            if "seq" in fields and seq is None:
                raise ValueError("Invalid sequence number at CSV line {}".format(line))

            if "epoch" in fields:
                epoch = str(row.get("epoch") or "").strip()
                if not epoch:
                    raise ValueError("Missing epoch at CSV line {}".format(line))
            else:
                epoch = implicit_epoch.setdefault(channel, 0)
                prev = previous.get(channel)
                if prev and (stamp < prev[0] or
                             (seq is not None and prev[1] is not None and seq < prev[1])):
                    epoch += 1
                    implicit_epoch[channel] = epoch
                epoch = str(epoch)
            groups.setdefault((channel, epoch), []).append(Sample(stamp, raw, valid, seq))
            previous[channel] = (stamp, seq)
    if not groups:
        raise ValueError("CSV contains no samples")
    return groups


def valid_segments(samples):
    """Split at invalid readings, missing sequence numbers, or large time gaps."""
    times = np.asarray([sample.time_s for sample in samples], dtype=float)
    intervals = np.diff(times)
    consecutive = np.asarray([
        a.seq is None or b.seq is None or b.seq == a.seq + 1
        for a, b in zip(samples, samples[1:])
    ], dtype=bool)
    usable_intervals = intervals[(intervals > 0) & consecutive]
    if len(usable_intervals) == 0:
        usable_intervals = intervals[intervals > 0]
    if len(usable_intervals) == 0:
        return [], None
    typical_dt = float(np.median(usable_intervals))
    # Millisecond timestamps are quantized: allow 8/9 ms at ~120 Hz.
    gap_limit = max(1.75 * typical_dt, typical_dt + 0.00101)
    result, current = [], []
    for i, sample in enumerate(samples):
        if not sample.valid:
            if current:
                result.append(np.asarray(current, dtype=int))
                current = []
            continue
        if current:
            prev = samples[current[-1]]
            dt = sample.time_s - prev.time_s
            seq_gap = prev.seq is not None and sample.seq is not None and sample.seq != prev.seq + 1
            if dt <= 0 or dt > gap_limit or seq_gap:
                result.append(np.asarray(current, dtype=int))
                current = []
        current.append(i)
    if current:
        result.append(np.asarray(current, dtype=int))
    return result, typical_dt


def analyze_segment(times, raw, window_seconds=20.0, overlap=0.75):
    """Resample one continuous segment and compute properly scaled spectra."""
    times = np.asarray(times, dtype=float)
    raw = np.asarray(raw, dtype=float)
    if len(times) < 16 or np.any(np.diff(times) <= 0):
        raise ValueError("A continuous segment needs at least 16 increasing timestamps")
    fs = (len(times) - 1) / (times[-1] - times[0])
    uniform_t = np.linspace(times[0], times[-1], len(times))
    uniform_raw = np.interp(uniform_t, times, raw)
    centered = uniform_raw - np.mean(uniform_raw)

    window = signal.get_window("hann", len(centered), fftbins=True)
    frequencies = np.fft.rfftfreq(len(centered), d=1.0 / fs)
    amplitude = np.abs(np.fft.rfft(centered * window)) / window.sum()
    amplitude[1:] *= 2
    if len(centered) % 2 == 0:
        amplitude[-1] /= 2  # Nyquist has no negative-frequency partner.

    nperseg = min(len(centered), max(8, int(round(window_seconds * fs))))
    noverlap = min(nperseg - 1, int(nperseg * overlap))
    welch_f, psd = signal.welch(uniform_raw, fs=fs, window="hann", nperseg=nperseg,
                                noverlap=noverlap, detrend="constant", scaling="density")
    stft_f, stft_t, zxx = signal.stft(
        uniform_raw, fs=fs, window="hann", nperseg=nperseg, noverlap=noverlap,
        detrend="constant", boundary=None, padded=False, return_onesided=True)
    stft_amplitude = np.abs(zxx)
    stft_amplitude[1:, :] *= 2
    if nperseg % 2 == 0:
        stft_amplitude[-1, :] /= 2
    return {
        "fs": fs, "uniform_t": uniform_t, "uniform_raw": uniform_raw,
        "fft_f": frequencies, "fft_amplitude": amplitude,
        "welch_f": welch_f, "psd": psd,
        "stft_f": stft_f, "stft_t": times[0] + stft_t,
        "stft_amplitude": stft_amplitude,
        "window_samples": nperseg, "overlap_samples": noverlap,
        "max_timing_offset_s": float(np.max(np.abs(times - uniform_t))),
    }


def _edges(centers, single_width):
    centers = np.asarray(centers)
    if len(centers) == 1:
        return np.asarray([centers[0] - single_width / 2, centers[0] + single_width / 2])
    mids = (centers[:-1] + centers[1:]) / 2
    return np.concatenate(([centers[0] - (mids[0] - centers[0])], mids,
                           [centers[-1] + (centers[-1] - mids[-1])]))


def plot_analysis(samples, segments, chosen, analysis, channel, epoch, max_frequency):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 1, figsize=(13, 14), constrained_layout=True)
    fig.suptitle("FSR channel {} | epoch {} | raw ADC analysis".format(channel, epoch))
    for segment in segments:
        axes[0].plot([samples[i].time_s for i in segment],
                     [samples[i].raw_adc for i in segment], color="steelblue", lw=0.8)
    start, end = samples[chosen[0]].time_s, samples[chosen[-1]].time_s
    axes[0].axvspan(start, end, color="orange", alpha=0.18, label="Spectrum segment")
    axes[0].set(title="Raw signal (invalid readings and gaps omitted)",
                xlabel="Time in epoch (s)", ylabel="ADC counts")
    axes[0].legend(loc="best")

    axes[1].plot(analysis["fft_f"], analysis["fft_amplitude"], lw=0.8)
    axes[1].set(title="FFT: Hann window, mean removed", xlabel="Frequency (Hz)",
                ylabel="Peak amplitude (ADC counts)", xlim=(0, max_frequency))
    axes[2].plot(analysis["welch_f"], analysis["psd"], lw=0.9, color="seagreen")
    axes[2].set(title="Welch power spectral density", xlabel="Frequency (Hz)",
                ylabel="PSD (ADC counts²/Hz)", xlim=(0, max_frequency))
    if np.any(analysis["psd"] > 0):
        axes[2].set_yscale("log")

    magnitude = analysis["stft_amplitude"]
    db = 20 * np.log10(np.maximum(magnitude, 1e-12))
    visible = analysis["stft_f"] <= max_frequency
    top_db = float(np.max(db[visible]))
    time_edges = _edges(analysis["stft_t"], analysis["window_samples"] / analysis["fs"])
    frequency_edges = _edges(analysis["stft_f"], analysis["fs"] / analysis["window_samples"])
    frequency_edges[0] = 0
    frequency_edges[-1] = analysis["fs"] / 2
    mesh = axes[3].pcolormesh(time_edges, frequency_edges, db, shading="flat",
                              cmap="magma", vmin=top_db - 80, vmax=top_db)
    axes[3].set(title="STFT: {:.2f} s Hann window (complete windows only)".format(
        analysis["window_samples"] / analysis["fs"]),
        xlabel="Window center time in epoch (s)", ylabel="Frequency (Hz)",
        xlim=(start, end), ylim=(0, max_frequency))
    fig.colorbar(mesh, ax=axes[3], label="Magnitude (dB re 1 ADC count peak)")
    for ax in axes[:3]:
        ax.grid(alpha=0.25)
    return fig


def save_table(path, columns, data):
    with path.open("w", newline="", encoding="utf-8") as stream:
        np.savetxt(stream, np.column_stack(data), delimiter=",", header=columns, comments="")


def _safe_name(value):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value)).strip(".") or "unknown"


def _available_base(directory, stem):
    base = directory / stem
    number = 2
    suffixes = ("_analysis.png", "_fft.csv", "_welch.csv", "_stft.npz", "_summary.json")
    while any(Path(str(base) + suffix).exists() for suffix in suffixes):
        base = directory / (stem + "_{}".format(number))
        number += 1
    return base


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="FSR CSV file or recording directory containing samples.csv")
    parser.add_argument("--channel", action="append", help="Analyze this channel; repeat to select more than one")
    parser.add_argument("--epoch", help="Analyze one recording epoch (default: all epochs)")
    parser.add_argument("--window-seconds", type=float, default=20.0, help="STFT/Welch window length in seconds (default: 20)")
    parser.add_argument("--overlap", type=float, default=0.75, help="STFT/Welch overlap fraction, from 0 to <1 (default: 0.75)")
    parser.add_argument("--max-frequency", type=float, help="Maximum plotted frequency in Hz (default: Nyquist)")
    parser.add_argument("--out-dir", type=Path, help="Output directory (default: a new folder next to the CSV)")
    parser.add_argument("--no-show", action="store_true", help="Save files without opening plot windows")
    args = parser.parse_args(argv)
    if not math.isfinite(args.window_seconds) or args.window_seconds <= 0:
        parser.error("--window-seconds must be a positive finite number")
    if not math.isfinite(args.overlap) or not 0 <= args.overlap < 1:
        parser.error("--overlap must be at least 0 and less than 1")
    if args.max_frequency is not None and (not math.isfinite(args.max_frequency) or args.max_frequency <= 0):
        parser.error("--max-frequency must be a positive finite number")
    if args.no_show:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    try:
        path = recording_path(args.input)
        groups = read_recording(path)
        selected = [(key, samples) for key, samples in groups.items()
                    if (not args.channel or key[0] in args.channel)
                    and (args.epoch is None or key[1] == args.epoch)]
        if not selected:
            raise ValueError("No samples match the requested channel and epoch")

        # Use one origin per epoch, keeping any channel-to-channel time offset.
        origins = {}
        for (_, epoch), samples in groups.items():
            origins[epoch] = min(origins.get(epoch, samples[0].time_s), samples[0].time_s)
        for (_, epoch), samples in groups.items():
            for sample in samples:
                sample.time_s -= origins[epoch]

        output = args.out_dir or path.parent / (path.stem + "_fsr_analysis_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        output.mkdir(parents=True, exist_ok=True)
        completed = 0
        for (channel, epoch), samples in selected:
            segments, typical_dt = valid_segments(samples)
            if not segments or max(map(len, segments)) < 16:
                print("Skipping channel {}, epoch {}: no valid continuous segment has 16 samples.".format(channel, epoch))
                continue
            chosen = max(segments, key=len)
            times = np.array([samples[i].time_s for i in chosen])
            raw = np.array([samples[i].raw_adc for i in chosen])
            result = analyze_segment(times, raw, args.window_seconds, args.overlap)
            nyquist = result["fs"] / 2
            shown_max = min(args.max_frequency or nyquist, nyquist)
            frequencies, amplitude = result["fft_f"], result["fft_amplitude"]
            eligible = np.flatnonzero((frequencies > 0) & (frequencies <= shown_max))
            peak_index = eligible[np.argmax(amplitude[eligible])] if len(eligible) else None
            # A constant signal has no meaningful non-DC peak.
            if np.ptp(result["uniform_raw"]) <= 1e-10:
                peak_index = None
            peak = None if peak_index is None else {
                "frequency_hz": float(frequencies[peak_index]),
                "amplitude_adc_peak": float(amplitude[peak_index]),
            }
            base = _available_base(output, "{}_ch{}_epoch{}".format(
                _safe_name(path.stem), _safe_name(channel), _safe_name(epoch)))
            figure = plot_analysis(samples, segments, chosen, result, channel, epoch, shown_max)
            figure.savefig(str(base) + "_analysis.png", dpi=160)
            save_table(Path(str(base) + "_fft.csv"), "frequency_hz,amplitude_adc_peak",
                       (frequencies, amplitude))
            save_table(Path(str(base) + "_welch.csv"), "frequency_hz,psd_adc2_per_hz",
                       (result["welch_f"], result["psd"]))
            np.savez_compressed(str(base) + "_stft.npz", frequency_hz=result["stft_f"],
                                time_s=result["stft_t"], amplitude_adc_peak=result["stft_amplitude"])
            summary = {
                "source_csv": str(path.resolve()), "channel": channel, "epoch": epoch,
                "samples_in_epoch": len(samples), "valid_samples_in_epoch": sum(s.valid for s in samples),
                "valid_segments": len(segments), "analyzed_samples": len(chosen),
                "segment_start_s": float(times[0]), "segment_end_s": float(times[-1]),
                "sample_rate_hz": float(result["fs"]), "nyquist_hz": float(nyquist),
                "typical_timestamp_interval_s": typical_dt,
                "max_offset_from_uniform_grid_s": result["max_timing_offset_s"],
                "fft_bin_spacing_hz": float(result["fs"] / len(chosen)),
                "stft_window_seconds": float(result["window_samples"] / result["fs"]),
                "stft_time_windows": len(result["stft_t"]),
                "stft_frequency_spacing_hz": float(result["fs"] / result["window_samples"]),
                "stft_overlap_fraction": result["overlap_samples"] / result["window_samples"],
                "display_max_frequency_hz": float(shown_max), "largest_fft_bin_in_display": peak,
                "note": "Spectra use the longest valid continuous segment, linearly resampled to a uniform grid. FFT removes the segment mean; Welch and STFT remove each window mean.",
            }
            Path(str(base) + "_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
            print("Channel {}, epoch {}: {} / {} samples used, {:.3f} Hz sample rate, {:.4f} Hz FFT bins.".format(
                channel, epoch, len(chosen), len(samples), result["fs"], summary["fft_bin_spacing_hz"]))
            if len(segments) > 1:
                print("  {} continuous segments; spectrum uses the longest ({:.2f}–{:.2f} s).".format(len(segments), times[0], times[-1]))
            print("  STFT: {} time window(s), {:.2f} s each, {:.4f} Hz bins.".format(
                len(result["stft_t"]), summary["stft_window_seconds"], summary["stft_frequency_spacing_hz"]))
            if len(result["stft_t"]) < 3:
                print("  Few STFT windows: record longer or use --window-seconds for finer time detail.")
            if result["max_timing_offset_s"] * result["fs"] > 0.25:
                print("  Warning: timestamps deviate from a uniform grid by up to {:.2f} sample intervals.".format(
                    result["max_timing_offset_s"] * result["fs"]))
            if peak:
                print("  Largest displayed FFT bin: {:.4f} Hz, {:.3f} ADC peak.".format(peak["frequency_hz"], peak["amplitude_adc_peak"]))
            print("  Saved: {}_analysis.png (plus FFT/Welch CSV, STFT NPZ, and summary JSON)".format(base))
            if args.no_show:
                plt.close(figure)
            completed += 1
        if not completed:
            raise ValueError("No channel/epoch has enough continuous valid samples for analysis")
        if not args.no_show:
            plt.show()
        return 0
    except (OSError, ValueError, csv.Error) as exc:
        print("Error: {}".format(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
