"""Check the serial decoding and breath processing shared with the standalone viewer."""
import unittest

from hw.src import fsr_mcu_view as fsr
from laptop_interface.protocol import LineDecoder, parse_fsr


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


if __name__ == "__main__":
    unittest.main()
