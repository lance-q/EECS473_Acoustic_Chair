import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from fsr_breath_estimator import ChannelEstimate, estimate_channel, fuse_channels


class BreathEstimatorTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(30 * 120 + 1) / 120.0
        self.rng = np.random.default_rng(67)

    def waveform(self, bpm, amplitude=50, phase=0):
        return (2000 + amplitude * np.sin(2 * np.pi * bpm * self.t / 60 + phase)
                + 1.2 * self.t + self.rng.normal(0, 5, len(self.t)))

    def test_estimates_periodic_waveforms_across_band(self):
        for expected in (6.5, 9, 12, 15, 20, 30, 38):
            with self.subTest(bpm=expected):
                result = estimate_channel(self.t, self.waveform(expected))
                self.assertIsNotNone(result.bpm)
                self.assertAlmostEqual(result.bpm, expected, delta=1.0)

    def test_fuses_phase_shifted_sensors_by_frequency(self):
        first = estimate_channel(self.t, self.waveform(12, amplitude=30))
        second = estimate_channel(self.t, self.waveform(12, amplitude=70, phase=1.4))
        result = fuse_channels(first, second)
        self.assertEqual(result.source, "FSR1+FSR2")
        self.assertAlmostEqual(result.bpm, 12, delta=1.0)

    def test_uses_only_reliable_channel(self):
        weak = estimate_channel(self.t, np.full(self.t.size, 2000.0))
        good = estimate_channel(self.t, self.waveform(12))
        result = fuse_channels(weak, good)
        self.assertEqual(result.source, "FSR2")
        self.assertAlmostEqual(result.bpm, 12, delta=1.0)

    def test_rejects_nonperiodic_signals(self):
        signals = [
            np.full(self.t.size, 2000.0),
            2000 + 5 * self.t,
            2000 + 80 * (self.t > 15),
            2000 + self.rng.normal(0, 20, self.t.size),
        ]
        for raw in signals:
            with self.subTest():
                self.assertIsNone(estimate_channel(self.t, raw).bpm)

    def test_rejects_saturation_movement_and_missing_data(self):
        raw = self.waveform(12)
        self.assertEqual(estimate_channel(self.t, np.zeros_like(raw)).reason, "ADC saturated")
        self.assertEqual(estimate_channel(self.t[:2000], raw[:2000]).reason,
                         "waiting for a full window")
        movement = np.zeros_like(raw)
        movement[500:800] = 1
        self.assertEqual(estimate_channel(self.t, raw, movement).reason, "excess movement")
        missing = raw.copy()
        missing[200:400] = np.nan
        self.assertEqual(estimate_channel(self.t, missing).reason, "too many invalid samples")

    def test_rejects_disagreement_between_comparable_channels(self):
        first = estimate_channel(self.t, self.waveform(12))
        second = estimate_channel(self.t, self.waveform(20))
        result = fuse_channels(first, second)
        self.assertIsNone(result.bpm)
        self.assertEqual(result.source, "disagreement")

    def test_chooses_a_clearly_stronger_disagreeing_channel(self):
        first = ChannelEstimate(12, 0.8, 0.9, 0.9, "ok")
        second = ChannelEstimate(20, 0.3, 0.6, 0.5, "ok")
        result = fuse_channels(first, second)
        self.assertEqual((result.bpm, result.source), (12, "FSR1"))


if __name__ == "__main__":
    unittest.main()
