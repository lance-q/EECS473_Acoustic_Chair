"""Respiration sweep: GUI timing/command helpers and a mirror of the firmware math.

The model below mirrors Respiration_SpotPosition and Respiration_Apply in
hw/src/transducer_array.c; keep them in step when changing either.
"""

import math
import unittest

from laptop_interface.protocol import (
    BreathTiming, RESPIRATION_ZONES, breath_timing, respiration_start,
)


def spot_position(t_ms, timing):
    """0 = zone A ... 3 = zone D, with cosine easing (slow at A and D)."""
    half_span = (RESPIRATION_ZONES - 1) / 2
    if t_ms < timing.inhale_ms:
        return half_span * (1 - math.cos(math.pi * t_ms / timing.inhale_ms))
    t_ms -= timing.inhale_ms
    if t_ms < timing.exhale_ms:
        return half_span * (1 + math.cos(math.pi * t_ms / timing.exhale_ms))
    return 0.0


def weights(spot, width):
    """Raised-cosine window of each zone's distance from the spot."""
    return [0.5 * (1 + math.cos(math.pi * abs(spot - i) / width)) if abs(spot - i) < width else 0.0
            for i in range(RESPIRATION_ZONES)]


class BreathTimingTests(unittest.TestCase):
    def test_default_six_per_minute(self):
        self.assertEqual(breath_timing(6.0, 40, 0), BreathTiming(4000, 6000, 0))

    def test_pause_is_share_of_cycle_and_inhale_share_of_the_rest(self):
        timing = breath_timing(6.0, 40, 20)
        self.assertEqual(timing, BreathTiming(3200, 4800, 2000))
        self.assertEqual(timing.period_ms, 10000)

    def test_fastest_gui_setting_is_still_accepted(self):
        timing = breath_timing(20.0, 20, 50)          # GUI extremes
        self.assertGreaterEqual(min(timing.inhale_ms, timing.exhale_ms), 200)

    def test_rejects_phases_shorter_than_firmware_minimum(self):
        with self.assertRaises(ValueError):
            breath_timing(60.0, 10, 50)
        with self.assertRaises(ValueError):
            breath_timing(0, 40, 0)


class RespirationCommandTests(unittest.TestCase):
    def test_command_layout(self):
        command = respiration_start(BreathTiming(4000, 6000, 0), 1.5,
                                    [(50, 20), (60, 30), (70, 40), (80, 50)])
        self.assertEqual(command, "RESP_START,4000,6000,0,150,50,20,60,30,70,40,80,50")
        self.assertEqual(len(command.split(",")), 5 + 2 * RESPIRATION_ZONES)

    def test_rejects_bad_settings(self):
        timing = BreathTiming(4000, 6000, 0)
        for width, zones in ((0.4, [(50, 20)] * 4), (4.1, [(50, 20)] * 4),
                             (1.5, [(50, 20)] * 3), (1.5, [(50, 101)] * 4), (1.5, [(0, 20)] * 4)):
            with self.assertRaises(ValueError):
                respiration_start(timing, width, zones)


class SweepModelTests(unittest.TestCase):
    timing = BreathTiming(4000, 6000, 1000)

    def test_spot_reaches_d_after_inhale_and_rests_on_a_during_pause(self):
        self.assertAlmostEqual(spot_position(0, self.timing), 0.0)
        self.assertAlmostEqual(spot_position(4000, self.timing), 3.0)
        self.assertAlmostEqual(spot_position(9999, self.timing), 0.0, places=5)
        self.assertEqual(spot_position(10500, self.timing), 0.0)

    def test_spot_moves_slowest_at_the_ends(self):
        step = lambda t: abs(spot_position(t + 20, self.timing) - spot_position(t, self.timing))
        self.assertLess(step(0), step(1990) / 10)
        self.assertLess(step(3980), step(1990) / 10)

    def test_spot_is_continuous_across_every_boundary(self):
        positions = [spot_position(t, self.timing) for t in range(0, self.timing.period_ms, 20)]
        positions.append(spot_position(0, self.timing))   # next breath
        self.assertLess(max(abs(b - a) for a, b in zip(positions, positions[1:])), 0.03)

    def test_centred_zone_is_full_and_neighbours_overlap(self):
        for got, expected in zip(weights(1.0, 1.5), [0.25, 1.0, 0.25, 0.0]):
            self.assertAlmostEqual(got, expected)
        a, b, c, d = weights(1.5, 1.5)
        self.assertAlmostEqual(b, 0.75)
        self.assertAlmostEqual(c, 0.75)
        self.assertEqual((a, d), (0.0, 0.0))

    def test_width_1_5_keeps_total_power_constant(self):
        powers = [sum(w * w for w in weights(spot / 100, 1.5)) for spot in range(100, 201)]
        self.assertAlmostEqual(min(powers), 1.125, places=6)
        self.assertAlmostEqual(max(powers), 1.125, places=6)

    def test_narrow_width_approaches_one_zone_at_a_time(self):
        self.assertEqual(weights(1.0, 0.5), [0.0, 1.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
