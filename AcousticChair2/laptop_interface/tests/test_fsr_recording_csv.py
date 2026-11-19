import csv
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from hw.src import fsr_mcu_view as fsr
from laptop_interface.sensing import FsrRecorder


class FsrCsvTests(unittest.TestCase):
    def test_both_channels_align_with_delayed_pulse_and_rate(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "fsr.csv"
            recorder = FsrRecorder(path)
            record = SimpleNamespace(epoch=0, origin=1000, now=5.0, events=[], rates=[])
            recorder.append((1, 100, 6000, 1234, 1, 1250500, 1200000,
                             0, 1, -1, 5500, 1250000), record)
            recorder.append((2, 100, 6001, 2345, 1, 2100500, 2100000,
                             0, 0, -1, 0, 0), record)
            recorder.advance(record)
            self.assertEqual(recorder.count, 0)
            record.now = 5.0 + fsr.FUSION_DELAY_S + .1
            record.events = [(0, 5.0, "1+2", 5.0, 5.01)]
            record.rates = [(0, 4.9, 12), (0, 5.5, 14)]
            recorder.close(record)
            with path.open(newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r["raw_adc"] for r in rows], ["1234", "2345"])
            self.assertEqual([r["channel"] for r in rows], ["1", "2"])
            self.assertTrue(all(r["fused_pulse"] == "1" for r in rows))
            self.assertTrue(all(r["respiration_rate_per_min"] == "12" for r in rows))
            self.assertEqual([r["filtered_adc"] for r in rows], ["1250.5", "2100.5"])
            self.assertEqual((rows[0]["mcu_peak"], rows[0]["mcu_peak_t_ms"],
                              rows[0]["mcu_peak_value"]), ("1", "5500", "1250.0"))
            self.assertEqual((rows[1]["mcu_peak"], rows[1]["mcu_peak_t_ms"]), ("0", ""))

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
            self.assertEqual((row["filtered_adc"], row["movement"], row["mcu_peak"]),
                             ("", "", ""))


if __name__ == "__main__":
    unittest.main()
