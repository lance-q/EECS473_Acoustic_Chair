"""Plot an FSR recording CSV saved by the interface's "Start recording" button.

Usage (from the AcousticChair2 folder):

    python -m laptop_interface.plot_recording "C:\\path\\to\\fsr_20261116_172636.csv"

Options:
    --start S / --end S   only plot this part of the recording (seconds)
    --no-show             save the picture without opening a window
    --out FILE            where to save the picture (default: next to the CSV)

Each sensor gets a raw panel and a filtered panel (with the MCU's detected peaks
and movement flags), followed by the merged breaths and the respiration rate.
"""

import argparse
import csv
from pathlib import Path

import numpy as np


def _number(text):
    return float(text) if text not in ("", None) else np.nan


def read_recording(path):
    """Return {channel: dict of arrays}; time restarts are joined end to end."""
    channels = {}
    with open(path, newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            channels.setdefault(row["channel"], []).append(row)
    if not channels:
        raise ValueError("The CSV has no samples")
    data, restarts = {}, []
    for channel, rows in sorted(channels.items()):
        epoch = np.array([int(r["epoch"]) for r in rows])
        time = np.array([_number(r["time_s"]) for r in rows])
        # A device restart begins a new epoch whose clock starts over; shift each
        # epoch so the whole recording reads as one continuous time axis.
        offset, shift = np.zeros(len(rows)), 0.0
        for e in np.unique(epoch)[1:]:
            first = np.argmax(epoch == e)
            shift += time[first - 1] - time[first] + 1 / 120
            offset[epoch == e] = shift
            restarts.append(time[first] + shift)
        time = time + offset
        board = np.array([_number(r["board_t_ms"]) for r in rows])
        peak = np.array([r["mcu_peak"] == "1" for r in rows])
        # The MCU confirms a peak about 0.5 s late and reports when it really was.
        peak_time = time[peak] - (board[peak] - np.array(
            [_number(r["mcu_peak_t_ms"]) for r in rows])[peak]) / 1000
        ok = np.array([r["adc_ok"] == "1" for r in rows])
        data[channel] = {
            "time": time,
            "raw": np.where(ok, [_number(r["raw_adc"]) for r in rows], np.nan),
            "filtered": np.array([_number(r["filtered_adc"]) for r in rows]),
            "movement": np.array([r["movement"] == "1" for r in rows]),
            "peak_time": peak_time,
            "peak_value": np.array([_number(r["mcu_peak_value"]) for r in rows])[peak],
            "pulse": np.array([r["fused_pulse"] == "1" for r in rows]),
            "rate": np.array([_number(r["respiration_rate_per_min"]) for r in rows]),
        }
    return data, sorted(set(restarts))


def plot_recording(path, start=None, end=None):
    import matplotlib.pyplot as plt

    data, restarts = read_recording(path)
    names = list(data)
    lo = min(d["time"][0] for d in data.values()) if start is None else start
    hi = max(d["time"][-1] for d in data.values()) if end is None else end
    ratios = [2, 2] * len(names) + [1, 1.4]
    figure, axes = plt.subplots(len(ratios), 1, sharex=True, layout="constrained",
                                figsize=(13, 2.1 * sum(ratios) / 1.6),
                                gridspec_kw={"height_ratios": ratios})
    colors = ("tab:blue", "tab:red")
    for i, name in enumerate(names):
        d, color = data[name], colors[i % 2]
        shown = (d["time"] >= lo) & (d["time"] <= hi)
        t = d["time"][shown]
        raw_ax, filtered_ax = axes[2 * i], axes[2 * i + 1]
        raw_ax.plot(t, d["raw"][shown], lw=.6, color=color)
        raw_ax.set(title=f"FSR{name} | raw ADC", ylabel="ADC counts")
        filtered_ax.plot(t, d["filtered"][shown], lw=1.2, color=color, label="Filtered (0.4 Hz)")
        moving = shown & d["movement"]
        if moving.any():
            filtered_ax.plot(d["time"][moving], d["filtered"][moving], ".", color="orange",
                             ms=4, label="Movement")
        peaks = (d["peak_time"] >= lo) & (d["peak_time"] <= hi)
        if peaks.any():
            filtered_ax.plot(d["peak_time"][peaks], d["peak_value"][peaks], "v", color="black",
                             ms=7, label=f"MCU peak ({peaks.sum()})")
        filtered_ax.set(title=f"FSR{name} | filtered, with MCU peaks", ylabel="ADC counts")
        filtered_ax.legend(loc="upper left", fontsize=8, ncols=3)

    # Merged breaths and rate are the same on every channel's rows; use the first.
    d = data[names[0]]
    shown = (d["time"] >= lo) & (d["time"] <= hi)
    t = d["time"][shown]
    pulse = d["pulse"][shown].astype(float)
    breaths = int(np.sum(np.diff(np.concatenate(([0.0], pulse))) > 0))
    axes[-2].fill_between(t, 0, pulse, step="mid", color="tab:purple")
    axes[-2].set(title=f"Merged breaths from both sensors ({breaths})", ylim=(0, 1.2), yticks=[])
    axes[-1].plot(t, d["rate"][shown], color="tab:green", lw=1.3)
    axes[-1].set(title="Respiration rate", ylabel="Breaths/min", xlabel="Board time (s)")
    axes[-1].set_ylim(bottom=0)
    for ax in axes:
        ax.grid(alpha=.25)
        ax.set_xlim(lo, hi)
        for restart in restarts:
            ax.axvline(restart, color="gray", ls="--", lw=.8)
    note = " | dashed line: device restart" if restarts else ""
    figure.suptitle(f"{Path(path).name} | {hi - lo:.1f} s{note}")
    return figure


def main(argv=None):
    parser = argparse.ArgumentParser(description="Plot an FSR recording CSV.")
    parser.add_argument("csv", type=Path)
    parser.add_argument("--start", type=float, help="first second to plot")
    parser.add_argument("--end", type=float, help="last second to plot")
    parser.add_argument("--out", type=Path, help="picture file to save")
    parser.add_argument("--no-show", action="store_true", help="save without opening a window")
    args = parser.parse_args(argv)
    if args.no_show:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure = plot_recording(args.csv, args.start, args.end)
    out = args.out or args.csv.with_suffix(".png")
    figure.savefig(out, dpi=130)
    print(f"Saved {out}")
    if not args.no_show:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
