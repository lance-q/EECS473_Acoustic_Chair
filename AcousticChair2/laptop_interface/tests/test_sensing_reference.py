"""Check that the desktop FSR display matches the standalone viewer."""
import unittest

import matplotlib
matplotlib.use("Agg")
from matplotlib.figure import Figure
import numpy as np

from hw.src import fsr_mcu_view as fsr
from laptop_interface.protocol import LineDecoder, parse_fsr
from laptop_interface.sensing import draw_sensing


class Writer:
    def writerow(self, row):
        pass


class SensingReferenceTests(unittest.TestCase):
    def test_fragmented_telemetry_interleaved_with_control(self):
        decoder = LineDecoder()
        self.assertEqual(decoder.feed(b"1,0,100,2000,1,2000"), [])
        lines = decoder.feed(b"000,2000000,0,0,-1,0,0\r\nOK\nSTATE,3,0\n")
        self.assertEqual(parse_fsr(lines[0]), (1, 0, 100, 2000, 1, 2000000,
                                             2000000, 0, 0, -1, 0, 0))
        self.assertEqual(lines[1:], ["OK", "STATE,3,0"])
        for line in ("1,2", "3,0,0,0,1,0,0,0,0,-1,0,0",
                     "1,0,0,0,1,0,0,2,0,-1,0,0"):
            with self.assertRaises(ValueError):
                parse_fsr(line)

    def test_original_process_pairs_peaks_and_counts_rate(self):
        record = fsr.Recording(Writer(), Writer())
        for seq in range(5161):
            for ch in (1, 2):
                tick = seq * 1000 // 120 + ch - 1
                first_peak = 660 if ch == 1 else 684
                peak = int(seq >= first_peak and (seq - first_peak) % 600 == 0)
                record.ingest((ch, seq, tick, 2000, 1, 2000000, 2000000,
                               0, peak, -1, max(0, tick - 500), 2000000))
            record.advance()
        self.assertTrue(record.events)
        self.assertTrue(all(e[2] == "1+2" for e in record.events))
        self.assertAlmostEqual(record.rates[-1][2], 12.0)

    def test_embedded_plots_match_standalone(self):
        record = fsr.Recording(Writer(), Writer())
        record.epoch, record.now = 0, 40
        record.events = [(0, 20, "1+2", 20, 20.2), (0, 25, "1", 25, None)]
        record.samples = [[(0, 20, 2000, 0, 2100), (0, 21, 2010, 1, 2110)],
                          [(0, 20, 1900, 0, 1950)]]
        record.peaks = [[(0, 20, 2000)], []]
        record.rates = [(0, 20, np.nan), (0, 30, 12), (0, 38, 13)]
        standalone = Figure().subplots(6, 1)
        embedded = Figure().subplots(3, 1)
        fsr.draw(standalone, record)
        draw_sensing(embedded, record)
        for actual, expected in zip(embedded, (standalone[1], standalone[3], standalone[4])):
            self.assertEqual(actual.get_title(), expected.get_title())
            self.assertEqual(actual.get_xlim(), expected.get_xlim())
            for a, b in zip(actual.lines, expected.lines):
                np.testing.assert_equal(a.get_xdata(), b.get_xdata())
                np.testing.assert_equal(a.get_ydata(), b.get_ydata())
        self.assertEqual([t.get_text() for t in embedded[2].texts], ["1+2", "1"])
        draw_sensing(embedded, record, stale=True)
        self.assertEqual(len(embedded), 3)
        self.assertEqual(embedded[2].get_ylabel(), "OR detection")


if __name__ == "__main__":
    unittest.main()
