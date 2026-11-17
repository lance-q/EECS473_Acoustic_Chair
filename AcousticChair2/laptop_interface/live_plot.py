"""Fast redraw of the FSR plots.

The first frame, and any frame where the set of plot elements changes, is drawn
by the standalone viewer's own drawing code, so the plots look exactly the same.
Frames in between only move the existing lines, axes and titles and redraw those
on top of a cached background, which is several times faster than clearing and
rebuilding every axis.
"""

from bisect import bisect_left

import numpy as np

from hw.src import fsr_mcu_view as fsr


def draw_sensing(axes, record, full=False, stale=False):
    """Reuse either the standalone viewer's complete or compact plots."""
    if len(axes) == 6:
        fsr.draw(axes, record, full=full, stale=stale)
    else:
        fsr.draw_filtered_fusion(axes, record, full=full)
        axes[2].set_xlabel("Board time in current epoch (s)")


class LivePlot:
    def __init__(self, figure, axes):
        self.figure, self.axes = figure, list(axes)
        self.all_plots = len(self.axes) == 6
        if self.all_plots:
            self.filtered_axes = (self.axes[1], self.axes[3])
            self.raw_axes = (self.axes[0], self.axes[2])
            self.fusion_ax, self.rate_ax = self.axes[4], self.axes[5]
        else:
            self.filtered_axes = (self.axes[0], self.axes[1])
            self.raw_axes, self.fusion_ax, self.rate_ax = (), self.axes[2], None
        self.signature = None
        self.background = None
        self.suptitle = None
        self.figure.canvas.mpl_connect("draw_event", self._on_draw)

    # ----- structure ---------------------------------------------------
    def _signature(self, record, stale, suptitle):
        epoch = record.epoch
        lo = max(0, record.now - fsr.LIVE_WINDOW_S)
        parts = [stale, suptitle, self.figure.canvas.get_width_height()]
        for i in range(2):
            parts.append(len(record.samples[i]) > bisect_left(record.samples[i], (epoch, lo)))
            parts.append(len(record.peaks[i]) > bisect_left(record.peaks[i], (epoch, lo)))
        if self.all_plots:
            parts.append(len(record.rates) > bisect_left(record.rates, (epoch, lo)))
            parts.append(len(record.periodic_rates) > bisect_left(record.periodic_rates, (epoch, lo)))
        return tuple(parts)

    def _rebuild(self, record, stale, suptitle):
        """Draw with the reference code, then keep its artists for fast frames."""
        draw_sensing(self.axes, record, stale=stale)
        if suptitle is not None:
            self.figure.suptitle(suptitle)
        for ax in self.axes:
            for artist in (ax.xaxis, ax.yaxis, ax.title, *ax.lines, *ax.texts, *ax.patches):
                artist.set_animated(True)
            if ax.get_legend() is not None:
                ax.get_legend().set_animated(True)
        self.span = self.fusion_ax.patches[0]

    @staticmethod
    def _line(ax, label):
        return next((line for line in ax.lines if line.get_label() == label), None)

    # ----- per-frame data ----------------------------------------------
    def _update(self, record, stale):
        """Move the kept artists to the current data; mirrors fsr.draw()."""
        epoch = record.epoch
        lo = max(0, record.now - fsr.LIVE_WINDOW_S)
        hi = max(1, record.now + 0.1)
        for ax in self.axes:
            ax.set_xlim(lo, hi)
        for i in range(2):
            rows = record.samples[i][bisect_left(record.samples[i], (epoch, lo)):]
            peaks = record.peaks[i][bisect_left(record.peaks[i], (epoch, lo)):]
            ax = self.filtered_axes[i]
            a = np.asarray(rows) if rows else None
            if a is not None:
                self._line(ax, "Filtered ADC").set_data(a[:, 1], a[:, 2])
                moving = a[:, 3] == 1
                self._line(ax, "Movement").set_data(a[moving, 1], a[moving, 2])
            if peaks:
                p = np.asarray(peaks)
                self._line(ax, "Detected peak").set_data(p[:, 1], p[:, 2])
            self._rescale(ax)
            if self.raw_axes:
                raw_ax = self.raw_axes[i]
                if a is not None:
                    self._line(raw_ax, "Raw ADC").set_data(a[:, 1], a[:, 4])
                ticks = record.recent_ticks[i]
                measured = ((len(ticks) - 1) * 1000 / (ticks[-1] - ticks[0])
                            if len(ticks) > 1 and ticks[-1] > ticks[0] else None)
                rate_text = f"{measured:.1f} Hz" if measured is not None and not stale else "-- Hz"
                raw_ax.set_title(f"FSR{i+1} / {fsr.CHANNEL_PINS[i]} | Raw ADC | {rate_text}")
                self._rescale(raw_ax)
        self._update_fusion(record, epoch, lo, hi)
        if self.rate_ax is not None:
            self._update_rate(record, epoch, lo, stale)

    @staticmethod
    def _rescale(ax):
        # An axis without lines keeps its default limits, as in a fresh draw.
        if ax.lines:
            ax.relim()
            ax.autoscale_view(scalex=False)

    def _update_fusion(self, record, epoch, lo, hi):
        ax = self.fusion_ax
        for text in list(ax.texts):
            text.remove()
        events = record.events[bisect_left(record.events, (epoch, lo)):]
        xs, ys = [lo], [0]
        for _, t, source, _, _ in events:
            xs.extend([t, t, t + .05, t + .05])
            ys.extend([0, 1, 1, 0])
            ax.annotate(source, (t, 1), fontsize=7, xytext=(0, 3),
                        textcoords="offset points", animated=True)
        xs.append(hi)
        ys.append(0)
        ax.lines[0].set_data(xs, ys)
        self.span.remove()
        self.span = ax.axvspan(max(lo, record.now - fsr.FUSION_DELAY_S), hi,
                               color="gray", alpha=.15, animated=True)

    def _update_rate(self, record, epoch, lo, stale):
        ax = self.rate_ax
        rates = record.rates[bisect_left(record.rates, (epoch, lo)):]
        periodic = record.periodic_rates[bisect_left(record.periodic_rates, (epoch, lo)):]
        value, source = "--", "waiting for 30 s"
        if rates:
            a = np.asarray(rates)
            self._line(ax, "Previous OR count").set_data(a[:, 1], a[:, 2])
        if periodic:
            self._line(ax, "Periodic estimate").set_data([r[1] for r in periodic],
                                                         [r[2] for r in periodic])
            source = periodic[-1][4]
            if np.isfinite(periodic[-1][2]) and not stale:
                value = f"{periodic[-1][2]:.1f}"
            elif stale:
                source = "no UART data"
        ax.set_title(f"Periodic breathing estimate: {value} /min | {source} | 30 s window (experimental)")
        ax.set_autoscaley_on(True)
        self._rescale(ax)
        ax.set_ylim(bottom=0)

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
