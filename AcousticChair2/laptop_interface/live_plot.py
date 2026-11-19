"""FSR plots of the desktop interface, redrawn quickly.

Both filtered signals with the MCU's detected peaks, optionally followed by a
panel for each raw signal (one axis: filtered only; three axes: with raw). The first frame, and any frame where the set of plot elements changes,
is drawn completely by draw_combined(). Frames in between only move the existing
lines, axes and titles and redraw those on top of a cached background, which is
several times faster than clearing and rebuilding every axis.
"""

from bisect import bisect_left

import numpy as np

from hw.src import fsr_mcu_view as fsr


COLORS = ("tab:blue", "tab:orange")
COMBINED_TITLE = "Dual FSR: filtered signals and MCU peaks"


def _window(record):
    lo = max(0, record.now - fsr.LIVE_WINDOW_S)
    return record.epoch, lo, max(1, record.now + 0.1)


def raw_title(record, i, stale):
    """Raw panel title with the measured sample rate, as in the standalone viewer."""
    ticks = record.recent_ticks[i]
    measured = ((len(ticks) - 1) * 1000 / (ticks[-1] - ticks[0])
                if len(ticks) > 1 and ticks[-1] > ticks[0] else None)
    rate_text = f"{measured:.1f} Hz" if measured is not None and not stale else "-- Hz"
    return f"FSR{i+1} / {fsr.CHANNEL_PINS[i]} | Raw ADC | {rate_text}"


def draw_combined(axes, record, stale=False):
    """Both filtered signals with MCU peaks; with three axes, then each raw signal.

    Merged breaths and respiration rate are still computed (and recorded) but not shown.
    """
    epoch, lo, hi = _window(record)
    for ax in axes:
        ax.clear()
        ax.grid(alpha=.25)
        ax.set_xlim(lo, hi)
    filtered_ax = axes[0]
    show_raw = len(axes) >= 3
    movement_label, peak_label, any_rows = "Movement", "Detected peak", False
    for i in range(2):
        rows = record.samples[i][bisect_left(record.samples[i], (epoch, lo)):]
        peaks = record.peaks[i][bisect_left(record.peaks[i], (epoch, lo)):]
        raw_ax = axes[1 + i] if show_raw else None
        if rows:
            any_rows = True
            a = np.asarray(rows)
            filtered_ax.plot(a[:, 1], a[:, 2], lw=.9, color=COLORS[i],
                             label=f"FSR{i+1} filtered", gid=f"filtered{i}")
            moving = a[:, 3] == 1
            filtered_ax.plot(a[moving, 1], a[moving, 2], ".", color="orange",
                             label=movement_label, gid=f"movement{i}")
            movement_label = "_nolegend_"
            if show_raw:
                raw_ax.plot(a[:, 1], a[:, 4], lw=.9, color=COLORS[i], label="Raw ADC", gid=f"raw{i}")
                raw_ax.legend(loc="upper left", fontsize=8)
        if peaks:
            p = np.asarray(peaks)
            filtered_ax.plot(p[:, 1], p[:, 2], "rx", label=peak_label, gid=f"peak{i}")
            peak_label = "_nolegend_"
        if show_raw:
            raw_ax.set(title=raw_title(record, i, stale), ylabel="ADC counts")
    filtered_ax.set(title=f"FSR1 / {fsr.CHANNEL_PINS[0]} and FSR2 / {fsr.CHANNEL_PINS[1]}"
                          f" | {fsr.FILTER_LABEL}", ylabel="ADC counts")
    if any_rows:
        # Legend order: signals, then peaks, then movement.
        order = {"filtered0": 0, "filtered1": 1, "peak0": 2, "peak1": 2, "movement0": 3, "movement1": 3}
        handles = sorted((line for line in filtered_ax.lines if not line.get_label().startswith("_")),
                         key=lambda line: order[line.get_gid()])
        filtered_ax.legend(handles=handles, loc="upper left", fontsize=8, ncols=2)
    axes[-1].set_xlabel("Board time in current epoch (s)")


class LivePlot:
    """Fast redraw of draw_combined()."""

    def __init__(self, figure, axes):
        self.figure, self.axes = figure, list(axes)
        self.signature = None
        self.background = None
        self.suptitle = None
        self.figure.canvas.mpl_connect("draw_event", self._on_draw)

    def _signature(self, record, stale, suptitle):
        epoch, lo, _ = _window(record)
        parts = [stale, suptitle, self.figure.canvas.get_width_height()]
        for i in range(2):
            parts.append(len(record.samples[i]) > bisect_left(record.samples[i], (epoch, lo)))
            parts.append(len(record.peaks[i]) > bisect_left(record.peaks[i], (epoch, lo)))
        return tuple(parts)

    def _rebuild(self, record, stale, suptitle):
        draw_combined(self.axes, record, stale=stale)
        if suptitle is not None:
            self.figure.suptitle(suptitle)
        for ax in self.axes:
            for artist in (ax.xaxis, ax.yaxis, ax.title, *ax.lines, *ax.texts, *ax.patches):
                artist.set_animated(True)
            if ax.get_legend() is not None:
                ax.get_legend().set_animated(True)

    def _update(self, record, stale):
        """Move the kept artists to the current data; mirrors draw_combined()."""
        epoch, lo, hi = _window(record)
        lines = {line.get_gid(): line for ax in self.axes for line in ax.lines}
        show_raw = len(self.axes) >= 3
        for ax in self.axes:
            ax.set_xlim(lo, hi)
        for i in range(2):
            rows = record.samples[i][bisect_left(record.samples[i], (epoch, lo)):]
            peaks = record.peaks[i][bisect_left(record.peaks[i], (epoch, lo)):]
            if rows:
                a = np.asarray(rows)
                lines[f"filtered{i}"].set_data(a[:, 1], a[:, 2])
                moving = a[:, 3] == 1
                lines[f"movement{i}"].set_data(a[moving, 1], a[moving, 2])
                if show_raw:
                    lines[f"raw{i}"].set_data(a[:, 1], a[:, 4])
            if peaks:
                p = np.asarray(peaks)
                lines[f"peak{i}"].set_data(p[:, 1], p[:, 2])
            if show_raw:
                self.axes[1 + i].set_title(raw_title(record, i, stale))
        for ax in self.axes:
            self._rescale(ax)

    @staticmethod
    def _rescale(ax):
        # An axis without lines keeps its default limits, as in a fresh draw.
        if ax.lines:
            ax.relim()
            ax.autoscale_view(scalex=False)

    # ----- drawing -----------------------------------------------------
    def _on_draw(self, event):
        """After any full canvas draw, cache it and add the moving artists."""
        canvas = self.figure.canvas
        self.background = canvas.copy_from_bbox(self.figure.bbox)
        self._draw_animated()

    def _draw_animated(self):
        for ax in self.axes:
            legend = ax.get_legend()
            for artist in (*ax.patches, ax.xaxis, ax.yaxis, *ax.lines, *ax.texts, ax.title,
                           *(() if legend is None else (legend,))):
                if artist.get_animated():
                    ax.draw_artist(artist)

    def draw(self, record, stale=False, suptitle=None):
        canvas = self.figure.canvas
        signature = self._signature(record, stale, suptitle)
        if signature != self.signature or self.background is None:
            self._rebuild(record, stale, suptitle)
            self.signature = signature
            self.background = None
            canvas.draw()          # caches the background through _on_draw
        else:
            self._update(record, stale)
            canvas.restore_region(self.background)
            self._draw_animated()
        canvas.blit(self.figure.bbox)
