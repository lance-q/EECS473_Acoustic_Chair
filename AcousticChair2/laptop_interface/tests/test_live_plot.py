"""Check that fast plot frames show the same thing as a complete redraw."""
import unittest

import matplotlib
matplotlib.use("Agg")
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
import numpy as np

from hw.src import fsr_mcu_view as fsr
from laptop_interface.live_plot import LivePlot, draw_combined


class Writer:
    def writerow(self, row):
        pass


def make_axes(count):
    figure = Figure(figsize=(8, 8 if count == 3 else 4))
    FigureCanvasAgg(figure)
    return figure, list(np.atleast_1d(figure.subplots(count, 1, sharex=True)))


class LivePlotTests(unittest.TestCase):
    def test_fast_frames_match_full_redraw(self):
        for count in (3, 1):          # respiration test (with raw) and main window
            with self.subTest(axes=count):
                self.check_fast_frames(count)

    def check_fast_frames(self, count):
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
            draw_combined(reference, record, stale=stale)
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

    def test_empty_record_has_no_lines(self):
        figure, axes = make_axes(3)
        live = LivePlot(figure, axes)
        live.draw(fsr.Recording(Writer(), Writer()), stale=True)
        self.assertEqual(len(axes[0].lines), 0)
        self.assertEqual(len(axes[2].texts), 0)

    def test_main_window_layout_has_no_raw_lines(self):
        figure, axes = make_axes(1)
        record = fsr.Recording(Writer(), Writer())
        for seq in range(240):
            record.ingest((1, seq, seq * 8, 2000, 1, 2000000, 2000000, 0, 0, -1, 0, 0))
        record.advance()
        LivePlot(figure, axes).draw(record)
        self.assertEqual({line.get_gid() for line in axes[0].lines}, {"filtered0", "movement0"})


if __name__ == "__main__":
    unittest.main()
