"""UART respiration pipeline copied from hw/src/fsr_live_respiration.py.

Used by SerialWorker; standalone: python -m laptop_interface.fsr_processing --port COM4
Close laptop_interface before using standalone mode (one owner per serial port).
"""

from collections import deque
from dataclasses import dataclass
import numpy as np
from scipy import signal
from .protocol import SensorSample

EXPECTED_INTERVAL_MS = 50

INTERVAL_TOLERANCE_MS = 5

FILTER_CUTOFF_HZ = 0.3

FILTER_ORDER = 4

VELOCITY_WINDOW = 10

MOVEMENT_THRESHOLD_ADC = 130.0

PEAK_WINDOW = 21

MIN_LOCAL_PEAK_HEIGHT_ADC = 1.5

MIN_PEAK_INTERVAL_S = 0.8

MAX_PEAK_INTERVAL_S = 15.0

RATE_NEW_WEIGHT = 0.3

LIVE_FIELDS = [
    "seq", "t_ms", "raw_adc", "ok", "plot_time_s", "segment",
    "break_before", "filtered_adc", "postguard_adc", "movement",
    "peak", "peak_time_s", "peak_value_adc", "instant_bpm", "bpm",
]

class RespirationDetector:
    """Port the friend's guard and strict center-maximum detector."""

    def __init__(self):
        self.history = deque(maxlen=VELOCITY_WINDOW)
        self.window = deque(maxlen=PEAK_WINDOW)
        self.safe = None
        self.last_peak = None
        self.bpm = np.nan
        self.instant = np.nan

    def update(self, value, t):
        if self.safe is None:
            self.safe = value
            self.history.extend([value] * VELOCITY_WINDOW)
        moving = abs(value - self.history[0]) > MOVEMENT_THRESHOLD_ADC
        guarded = self.safe if moving else value
        if not moving:
            self.safe = value
        self.history.append(value)
        event = 0
        peak_time = peak_value = np.nan
        # Never estimate an interval across a known movement artifact.
        if moving:
            self.window.clear()
            self.last_peak = None
            self.bpm = self.instant = np.nan
        else:
            self.window.append((t, guarded))
            confirmation_delay = (PEAK_WINDOW // 2) * EXPECTED_INTERVAL_MS / 1000.0
            if self.last_peak is not None and t - self.last_peak >= MAX_PEAK_INTERVAL_S + confirmation_delay:
                self.last_peak = None
                self.bpm = self.instant = np.nan
            if len(self.window) == PEAK_WINDOW:
                middle = PEAK_WINDOW // 2
                pt, pv = self.window[middle]
                unique_max = all(pv > v for i, (_, v) in enumerate(self.window) if i != middle)
                # Reject tiny maxima even when they are the largest sample in the window.
                left_floor = min(v for _, v in list(self.window)[:middle])
                right_floor = min(v for _, v in list(self.window)[middle + 1:])
                local_height = min(pv - left_floor, pv - right_floor)
                strong_enough = local_height >= MIN_LOCAL_PEAK_HEIGHT_ADC
                interval = None if self.last_peak is None else pt - self.last_peak
                if unique_max and strong_enough and (interval is None or interval > MIN_PEAK_INTERVAL_S):
                    event, peak_time, peak_value = 1, pt, pv
                    if interval is not None and interval < MAX_PEAK_INTERVAL_S:
                        self.instant = 60.0 / interval
                        self.bpm = self.instant if not np.isfinite(self.bpm) else (
                            (1 - RATE_NEW_WEIGHT) * self.bpm + RATE_NEW_WEIGHT * self.instant)
                    self.last_peak = pt
        return guarded, int(moving), event, peak_time, peak_value, self.instant, self.bpm

class LiveProcessor:
    """Maintain causal SOS state at the configured 50 ms sampling cadence."""

    def __init__(self):
        self.sos = signal.butter(FILTER_ORDER, FILTER_CUTOFF_HZ, btype="lowpass",
                                 fs=1000.0 / EXPECTED_INTERVAL_MS, output="sos")
        self.zi = None
        self.detector = RespirationDetector()
        self.previous = None
        self.plot_time = 0.0
        self.segment = -1

    def update(self, seq, stamp, raw, ok):
        valid = ok == 1 and 0 <= raw <= 4095
        broken = self.previous is None
        if self.previous is not None:
            ps, pt, pv = self.previous
            dt = stamp - pt
            broken = seq - ps != 1 or abs(dt - EXPECTED_INTERVAL_MS) > INTERVAL_TOLERANCE_MS or not pv
            # Preserve known gaps; reset downtime cannot be reconstructed.
            self.plot_time += dt / 1000.0 if dt > 0 and seq > ps else EXPECTED_INTERVAL_MS / 1000.0
        broken = broken or not valid
        if broken:
            self.zi = None
            self.detector = RespirationDetector()
            self.segment += 1
        self.previous = (seq, stamp, valid)
        if valid:
            if self.zi is None:
                self.zi = signal.sosfilt_zi(self.sos) * raw
            y, self.zi = signal.sosfilt(self.sos, [float(raw)], zi=self.zi)
            filtered = float(y[0])
            guarded, moving, event, pt, pv, instant, bpm = self.detector.update(filtered, self.plot_time)
        else:
            filtered = guarded = pt = pv = instant = bpm = np.nan
            moving = event = 0
        return [seq, stamp, raw, ok, self.plot_time, self.segment, int(broken),
                filtered, guarded, moving, event, pt, pv, instant, bpm]

def parse_packet(packet):
    values = list(map(int, packet.decode("ascii").strip().split(",")))
    if len(values) != 4:
        raise ValueError("Expected seq,t_ms,raw_adc,ok")
    seq, stamp, raw, ok = values
    if not (0 <= seq < 2**32 and 0 <= stamp < 2**32 and 0 <= raw <= 4095 and ok in (0, 1)):
        raise ValueError("Invalid field range")
    return values

@dataclass(frozen=True)
class FsrSample(SensorSample):
    plot_time_s: float = 0.0
    break_before: bool = False
    peak_time_s: float | None = None
    peak_value_adc: float | None = None
    movement: bool = False
    raw_adc: int = 0
    filtered_adc: float | None = None
    sequence: int = 0
    conversion_ok: bool = True


def finite(value):
    return float(value) if np.isfinite(value) else None


class UartRespiration:
    def __init__(self):
        self.processor = LiveProcessor()

    def process_line(self, line):
        row = self.processor.update(*parse_packet(line.encode("ascii")))
        return FsrSample(
            timestamp_ms=row[1], respiration=finite(row[8]),
            pressure1=None, pressure2=None, pressure3=None, heart_rate=None,
            breathing_rate=finite(row[14]), plot_time_s=row[4],
            break_before=bool(row[6]),
            peak_time_s=finite(row[11]) if row[10] else None,
            peak_value_adc=finite(row[12]) if row[10] else None,
            movement=bool(row[9]), raw_adc=row[2], filtered_adc=finite(row[7]),
            sequence=row[0], conversion_ok=bool(row[3]))


def main():
    import argparse
    import csv
    import sys
    import serial
    from .protocol import LineDecoder
    parser = argparse.ArgumentParser(description="Process UART FSR samples into respiration peaks and rate")
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()
    processor, decoder = LiveProcessor(), LineDecoder()
    writer = csv.writer(sys.stdout)
    writer.writerow(LIVE_FIELDS)
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as device:
            while True:
                for line in decoder.feed(device.read(min(device.in_waiting or 1, 4096))):
                    try:
                        packet = parse_packet(line.encode("ascii"))
                    except (ValueError, UnicodeError):
                        continue
                    writer.writerow(processor.update(*packet))
                    sys.stdout.flush()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

