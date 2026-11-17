"""Check that fast plot frames show the same thing as a complete redraw."""
import unittest

import matplotlib
matplotlib.use("Agg")
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
import numpy as np

from hw.src import fsr_mcu_view as fsr
from laptop_interface.live_plot import LivePlot, draw_sensing


class Writer:
    def writerow(self, row):
        pass


def make_axes(count):
    figure = Figure(figsize=(8, 8 if count == 6 else 4))
    FigureCanvasAgg(figure)
    return figure, figure.subplots(count, 1, sharex=True)


class LivePlotTests(unittest.TestCase):
    def check(self, count):
        figure, axes = make_axes(count)
        _, reference = make_axes(count)
        live = LivePlot(figure, axes)
        record = fsr.Recording(Writer(), Writer())
        fast_frames = 0
        for seq in range(12 * 120):
            for ch in (1, 2):
                tick = seq * 1000 // 120 + ch - 1
                value = 2000 + int(100 * np.sin(seq / 80)) + (seq * 37 + ch) % 23
                peak = int(seq > 400 and seq % 480 == 240)
                record.ingest((ch, seq, tick, value, 1, value * 1000, value * 1000,
                               int(600 < seq < 640), peak, -1, max(0, tick - 500), value * 1000))
            if seq % 36 == 0:
                record.advance()
            if seq % 60:
                continue
            stale = 900 < seq < 1000
            before = live.signature
            live.draw(record, stale=stale, suptitle="title")
            fast_frames += before == live.signature
            draw_sensing(reference, record, stale=stale)
            for actual, expected in zip(axes, reference):
                self.assertEqual(actual.get_title(), expected.get_title())
                self.assertEqual(actual.get_xlim(), expected.get_xlim())
                np.testing.assert_allclose(actual.get_ylim(), expected.get_ylim())
                self.assertEqual(len(actual.lines), len(expected.lines))
                for a, b in zip(actual.lines, expected.lines):
                    np.testing.assert_equal(np.asarray(a.get_xdata(), float),
                                            np.asarray(b.get_xdata(), float))
                    np.testing.assert_equal(np.asarray(a.get_ydata(), float),
                                            np.asarray(b.get_ydata(), float))
                self.assertEqual([t.get_text() for t in actual.texts],
                                 [t.get_text() for t in expected.texts])
        self.assertGreater(fast_frames, 10)

    def test_all_plots(self):
        self.check(6)

    def test_compact_plots(self):
        self.check(3)

    def test_empty_record_has_no_lines(self):
        figure, axes = make_axes(3)
        live = LivePlot(figure, axes)
        live.draw(fsr.Recording(Writer(), Writer()), stale=True)
        self.assertEqual(len(axes[0].lines), 0)
        self.assertEqual(len(axes[2].texts), 0)


if __name__ == "__main__":
    unittest.main()
