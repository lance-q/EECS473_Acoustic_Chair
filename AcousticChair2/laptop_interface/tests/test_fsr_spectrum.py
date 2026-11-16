import csv
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from laptop_interface import fsr_spectrum as fsr


class FsrSpectrumTests(unittest.TestCase):
    def test_known_tone_with_millisecond_timestamps(self):
        # Millisecond timestamps alternate 8/9 ms even though the rate is 120 Hz.
        actual_t = np.arange(4801) / 120.0
        timestamps = np.round(actual_t * 1000) / 1000
        raw = 2100 + 80 * np.sin(2 * np.pi * actual_t)
        result = fsr.analyze_segment(timestamps, raw, window_seconds=10)
        peak = np.argmax(result["fft_amplitude"][1:]) + 1
        self.assertAlmostEqual(result["fs"], 120, places=4)
        self.assertAlmostEqual(result["fft_f"][peak], 1, delta=0.03)
        self.assertAlmostEqual(result["fft_amplitude"][peak], 80, delta=1)
        self.assertLess(result["fft_amplitude"][0], 0.1)
        stft_peak = np.argmax(result["stft_amplitude"][:, 0])
        self.assertAlmostEqual(result["stft_f"][stft_peak], 1, delta=0.11)
        self.assertAlmostEqual(result["stft_amplitude"][stft_peak, 0], 80, delta=1)

    def test_nyquist_amplitude_is_not_doubled(self):
        t = np.arange(2000) / 100.0
        raw = 2000 + 12 * (-1.0) ** np.arange(len(t))
        result = fsr.analyze_segment(t, raw, window_seconds=10)
        self.assertAlmostEqual(result["fft_f"][-1], 50, places=5)
        self.assertAlmostEqual(result["fft_amplitude"][-1], 12, delta=0.01)
        self.assertAlmostEqual(result["stft_amplitude"][-1, 0], 12, delta=0.01)

    def test_invalid_readings_gaps_and_resets_split_segments(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "samples.csv"
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(["channel", "seq", "t_ms", "raw_adc", "ok"])
                for seq in (0, 1, 2, 3, 4, 6, 7, 8):
                    writer.writerow([1, seq, seq * 50, 2000 + seq, 0 if seq == 2 else 1])
                    writer.writerow([2, seq, seq * 50 + 4, 2200 + seq, 1])
                writer.writerow([1, 0, 0, 2000, 1])
                writer.writerow([2, 0, 4, 2200, 1])
            groups = fsr.read_recording(path)
            self.assertEqual(set(groups), {("1", "0"), ("2", "0"), ("1", "1"), ("2", "1")})
            segments, _ = fsr.valid_segments(groups[("1", "0")])
            self.assertEqual([len(s) for s in segments], [2, 2, 3])
            segments, _ = fsr.valid_segments(groups[("2", "0")])
            self.assertEqual([len(s) for s in segments], [5, 3])

    def test_single_channel_standalone_file_in_directory(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "samples.csv"
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(["seq", "t_ms", "raw_adc", "ok"])
                writer.writerows([[i, 50 * i, 2000, 1] for i in range(20)])
            self.assertEqual(fsr.recording_path(folder), path)
            groups = fsr.read_recording(path)
            self.assertEqual(list(groups), [("1", "0")])
            self.assertEqual(len(fsr.valid_segments(groups[("1", "0")])[0][0]), 20)

    def test_gui_csv_end_to_end_and_single_window_stft(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            path = folder / "recording.csv"
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(["epoch", "seq", "board_t_ms", "time_s", "channel", "raw_adc", "adc_ok"])
                for i in range(400):
                    for channel, hz in ((1, 0.5), (2, 1.0)):
                        t = i / 20
                        writer.writerow([0, i, int(t * 1000), t, channel,
                                         2000 + 50 * np.sin(2 * np.pi * hz * t), 1])
            out = folder / "result"
            # A window longer than the segment exercises the one-column STFT plot.
            self.assertEqual(fsr.main([str(path), "--out-dir", str(out), "--window-seconds", "30", "--no-show"]), 0)
            self.assertEqual(len(list(out.glob("*_analysis.png"))), 2)
            self.assertEqual(len(list(out.glob("*_fft.csv"))), 2)
            for channel, hz in ((1, 0.5), (2, 1.0)):
                base = out / "recording_ch{}_epoch0".format(channel)
                summary = json.loads(Path(str(base) + "_summary.json").read_text())
                self.assertAlmostEqual(summary["sample_rate_hz"], 20, places=4)
                self.assertAlmostEqual(summary["largest_fft_bin_in_display"]["frequency_hz"], hz, delta=0.06)
                with np.load(str(base) + "_stft.npz") as stft:
                    self.assertEqual(stft["amplitude_adc_peak"].shape[1], 1)


if __name__ == "__main__":
    unittest.main()
