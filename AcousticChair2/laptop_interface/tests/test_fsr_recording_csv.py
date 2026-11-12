import csv
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from laptop_interface.sensing import FsrRecorder


class FsrCsvTests(unittest.TestCase):
    def test_both_channels_align_with_delayed_pulse_and_rate(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "fsr.csv"
            recorder = FsrRecorder(path)
            record = SimpleNamespace(epoch=0, origin=1000, now=5.0, events=[], rates=[])
            for ch, tick, raw in ((1, 6000, 1234), (2, 6001, 2345)):
                recorder.append((ch, 100, tick, raw, 1, 0, 0, 0, 0, -1, 0, 0), record)
            recorder.advance(record)
            self.assertEqual(recorder.count, 0)
            record.now = 7
            record.events = [(0, 5.0, "1+2", 5.0, 5.01)]
            record.rates = [(0, 4.9, 12), (0, 5.5, 14)]
            recorder.close(record)
            with path.open(newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r["raw_adc"] for r in rows], ["1234", "2345"])
            self.assertEqual([r["channel"] for r in rows], ["1", "2"])
            self.assertTrue(all(r["fused_pulse"] == "1" for r in rows))
            self.assertTrue(all(r["respiration_rate_per_min"] == "12" for r in rows))

    def test_stop_preserves_unconfirmed_tail_and_invalid_adc(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "fsr.csv"
            recorder = FsrRecorder(path)
            record = SimpleNamespace(epoch=0, origin=0, now=10, events=[], rates=[])
            recorder.append((1, 1, 9900, 0, 0, 0, 0, 0, 0, -1, 0, 0), record)
            recorder.close(record)
            with path.open(newline="") as file:
                row = next(csv.DictReader(file))
            self.assertEqual(row["adc_ok"], "0")
            self.assertEqual(row["fusion_confirmed"], "0")
            self.assertEqual(row["fused_pulse"], "")
            self.assertEqual(row["respiration_rate_per_min"], "")


if __name__ == "__main__":
    unittest.main()
