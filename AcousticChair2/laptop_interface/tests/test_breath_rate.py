"""Breathing rate (FFT and counting) on synthetic data."""
import math
import unittest
from types import SimpleNamespace

import numpy as np

from laptop_interface import breath_rate as br


def rows(bpm, amplitude, seconds=25.0, base=2000.0, noise=8.0, seed=0, moving=None):
    rng = np.random.default_rng(seed)
    t = np.arange(0, seconds, 1 / br.INPUT_HZ)
    raw = base + amplitude * np.sin(2 * np.pi * bpm / 60 * t) + 0.5 * t + rng.normal(0, noise, len(t))
    move = np.zeros(len(t)) if moving is None else moving(t)
    return [(0, a, np.nan, m, b) for a, b, m in zip(t, raw, move)], float(t[-1])


class EstimateTests(unittest.TestCase):
    def test_rate_from_both_sensors(self):
        for bpm in (8, 15, 24, 36):
            first, now = rows(bpm, 25, seed=1)
            second, _ = rows(bpm, 10, seed=2)
            result = br.estimate([first, second], now)
            self.assertIsNotNone(result.bpm, bpm)
            self.assertAlmostEqual(result.bpm, bpm, delta=1.0)
            self.assertEqual(result.sensors, "FSR1+FSR2")

    def test_one_breathing_sensor_is_enough(self):
        first, now = rows(18, 0, seed=3)
        second, _ = rows(18, 20, seed=4)
        self.assertAlmostEqual(br.estimate([first, second], now).bpm, 18, delta=1.0)

    def test_no_rhythm_gives_no_rate(self):
        first, now = rows(15, 0, seed=5)
        second, _ = rows(15, 0, seed=6)
        self.assertIsNone(br.estimate([first, second], now).bpm)

    def test_empty_seat_and_movement_give_no_rate(self):
        empty, now = rows(15, 25, base=0.0)
        self.assertEqual(br.estimate([empty, empty], now).sensors, "")
        moving, now = rows(15, 25, moving=lambda t: (t > 10) & (t < 15))
        self.assertIsNone(br.estimate([moving, moving], now).bpm)

    def test_too_little_data(self):
        short, now = rows(15, 25, seconds=10)
        self.assertIsNone(br.estimate([short, short], now).bpm)


class LiveRateTests(unittest.TestCase):
    def test_updates_once_per_second_and_resets(self):
        first, now = rows(15, 25, seconds=40, seed=7)
        second, _ = rows(15, 25, seconds=40, seed=8)
        live = br.LiveRate()
        record = SimpleNamespace(epoch=0, samples=[first, second], now=now)
        result = live.update(record)
        self.assertAlmostEqual(result.bpm, 15, delta=1.0)
        record.samples = [[], []]          # within UPDATE_S: the previous value is kept
        record.now = now + 0.5
        self.assertIs(live.update(record), result)
        record.now = now + 1.5             # no rhythm now: last value held (shown gray)
        held = live.update(record)
        self.assertEqual(held.bpm, result.bpm)
        self.assertTrue(held.held)
        self.assertFalse(result.held)
        record.now = now + br.HOLD_S + 0.5   # held too long: no rate
        self.assertIsNone(live.update(record).bpm)
        live.reset()
        self.assertIsNone(live.current.bpm)



class CountRateTests(unittest.TestCase):
    def feed(self, counter, seconds, breath_every, usable=lambda t: True, delay=0.0):
        rows = []
        for k in range(int(seconds * 10) + 1):
            t = k / 10
            counter.add_usable(t, usable(t))
            if k and k % int(breath_every * 10) == 0:
                counter.add_breath(t)
            result = counter.update(t)
            if result is not None:
                rows.append(result)
        return rows

    def test_counts_breaths_per_minute(self):
        rows = self.feed(br.CountRate(0.0), 60, breath_every=2)   # 30 /min
        self.assertAlmostEqual(rows[-1][1], 30.0)

    def test_no_rate_before_enough_usable_data(self):
        rows = self.feed(br.CountRate(0.0), 14, breath_every=4)
        self.assertTrue(all(math.isnan(r) for _, r in rows))

    def test_unusable_data_restarts_the_count(self):
        rows = self.feed(br.CountRate(0.0), 40, breath_every=4,
                         usable=lambda t: not 20 <= t < 21)
        late = [r for t, r in rows if 21 <= t < 21 + br.COUNT_MIN_OBSERVATION_S - .1]
        self.assertTrue(late and all(math.isnan(r) for r in late))
        self.assertFalse(math.isnan(rows[-1][1]))

    def test_delay_holds_back_the_reported_time(self):
        rows = self.feed(br.CountRate(3.0), 30, breath_every=4)
        self.assertAlmostEqual(rows[-1][0], 27.0)

    def test_latest_count_rate_ignores_older_epochs(self):
        record = SimpleNamespace(epoch=1, rates=[(0, 10.0, 12.0)])
        self.assertTrue(math.isnan(br.latest_count_rate(record)))
        record.rates.append((1, 5.0, 18.0))
        self.assertEqual(br.latest_count_rate(record), 18.0)

if __name__ == "__main__":
    unittest.main()
