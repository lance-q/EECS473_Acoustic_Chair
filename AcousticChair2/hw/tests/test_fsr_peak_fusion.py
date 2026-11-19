"""Check dual-sensor event pairing across the configured time window."""

import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from fsr_mcu_view import FUSION_DELAY_S, Fusion


class FusionTests(unittest.TestCase):
    def test_peaks_from_recording_are_combined_after_confirmation(self):
        fusion = Fusion()
        fusion.add(1, 74.400)
        fusion.add(2, 75.325)
        self.assertEqual(fusion.advance(74.4 + FUSION_DELAY_S - .01), [])
        self.assertEqual(fusion.advance(74.4 + FUSION_DELAY_S + .01),
                         [(74.4, "1+2", 74.4, 75.325)])

    def test_exact_1_2_second_boundary_is_inclusive(self):
        fusion = Fusion()
        fusion.add(1, 74.6)
        fusion.add(2, 75.8)
        self.assertEqual(fusion.advance(74.6 + FUSION_DELAY_S + .01), [(74.6, "1+2", 74.6, 75.8)])

    def test_peaks_outside_the_window_remain_separate(self):
        fusion = Fusion()
        fusion.add(1, 10.0)
        fusion.add(2, 11.201)
        self.assertEqual(fusion.advance(20),
                         [(10.0, "1", 10.0, None), (11.201, "2", None, 11.201)])

    def test_two_peaks_from_same_sensor_are_not_merged(self):
        fusion = Fusion()
        fusion.add(1, 10.0)
        fusion.add(1, 11.0)
        self.assertEqual(fusion.advance(20),
                         [(10.0, "1", 10.0, None), (11.0, "1", 11.0, None)])


if __name__ == "__main__":
    unittest.main()
