"""Causal breathing phase and adaptive guidance; no Qt or serial ownership.

The existing confirmed peaks/FFT remain unchanged. This tracker uses lightly
filtered raw samples for prompt phase cues, never the display's held rate.
All timing constants below are experimental controller settings, not sleep
classification thresholds. A relaxation target does not establish sleep onset.
"""

from collections import deque
from dataclasses import dataclass
import math
from statistics import median, pstdev


@dataclass(frozen=True)
class GuidanceSettings:
    target_bpm: float = 8.0
    amplitude_percent: int = 20
    frequency_hz: int = 50
    reverse: bool = False
    polarity: int = 1
    session_minutes: int = 20
    learning_seconds: float = 30.0


class PhaseTracker:
    """Track one FSR's extrema with hysteresis at 20 Hz.

    ADC validity, presence, movement and gaps reset this tracker. A 150 ms
    low-pass suppresses raw noise without inheriting the existing fourth-order
    filter's long delay. Its approximate lag is compensated in extrema times;
    phase accuracy must still be checked against a breathing reference.
    """

    def __init__(self, polarity=1):
        self.polarity = polarity
        self.clear()

    def clear(self):
        self.last_sample = self.processed = self.started = None
        self.value = None
        self.history = deque()
        self.cycles = deque(maxlen=64)
        self.direction = 0
        self.extreme = self.extreme_at = None
        self.trough = self.peak = None

    def feed(self, row, now):
        raw = row[3]
        if not row[4] or row[7] or not 200 <= raw < 4095:
            self.clear()
            return
        if self.last_sample is not None and (now <= self.last_sample or now - self.last_sample > .25):
            self.clear()
        dt = now - self.last_sample if self.last_sample is not None else 0.0
        self.last_sample = now
        value = self.polarity * raw
        if self.value is None:
            self.value = value
            self.started = now
        else:
            self.value += (1 - math.exp(-dt / .15)) * (value - self.value)
        if self.processed is not None and now - self.processed < .045:
            return
        self.processed = now
        value = self.value
        self.history.append((now, value))
        while self.history and self.history[0][0] < now - 20:
            self.history.popleft()
        if self.extreme is None:
            self.extreme, self.extreme_at = value, now
            return
        prominence = max(2.0, self.span * .10)
        if self.direction >= 0:
            if value >= self.extreme:
                self.extreme, self.extreme_at = value, now
            elif self.extreme - value >= prominence:
                self.peak = self.extreme_at - .15
                self.direction = -1
                self.extreme, self.extreme_at = value, now
        else:
            if value <= self.extreme:
                self.extreme, self.extreme_at = value, now
            elif value - self.extreme >= prominence:
                trough = self.extreme_at - .15
                if self.trough is not None and self.peak is not None:
                    period = trough - self.trough
                    inhale = (self.peak - self.trough) / period if period > 0 else 0
                    if 1.5 <= period <= 12 and .2 <= inhale <= .8:
                        self.cycles.append((trough, period, inhale))
                    else:
                        self.cycles.clear()
                self.trough = trough
                self.direction = 1
                self.extreme, self.extreme_at = value, now

    @property
    def span(self):
        # Evaluated at 20 Hz, at most 400 values per sensor.
        values = sorted(value for _, value in self.history)
        return values[int(.9 * (len(values) - 1))] - values[int(.1 * (len(values) - 1))] if values else 0

    @property
    def period(self):
        return median(c[1] for c in list(self.cycles)[-5:]) if len(self.cycles) >= 2 else None

    @property
    def inhale(self):
        return min(.6, max(.3, median(c[2] for c in list(self.cycles)[-5:]))) if self.cycles else .45

    def usable(self, now):
        period = self.period
        last_turn = max(self.trough or -math.inf, self.peak or -math.inf)
        return (self.last_sample is not None and 0 <= now - self.last_sample < .75
                and self.span >= 5 and period is not None
                and now - self.cycles[-1][0] < 1.5 * period
                and now - last_turn < .8 * period)

    def phase(self, now):
        if self.direction > 0 and self.trough is not None:
            return min(self.inhale, max(0, (now - self.trough) / self.period))
        return min(.999, self.inhale + max(0, now - (self.peak or now)) / self.period)


class GuidanceController:
    """Learning -> following -> slowing/maintaining -> fading -> complete.

    feed() consumes the existing twelve-field FSR rows. tick() returns command
    strings for the existing worker; acknowledge() handles firmware replies.
    A lost sensor, expired acknowledgement, or explicit stop requires a new Start.
    """

    def __init__(self):
        self.active = False
        self.stage = "Idle"
        self.reason = ""
        self.measured_bpm = self.guide_bpm = None
        self.intensity = 0.0
        self.sensor = None

    def start(self, settings, now):
        if (not 6 <= settings.target_bpm <= 10 or not 0 <= settings.amplitude_percent <= 100
                or settings.frequency_hz < 1 or settings.polarity not in (-1, 1)
                or not 5 <= settings.session_minutes <= 60 or settings.learning_seconds < 30):
            raise ValueError("Invalid guidance settings")
        self.__init__()
        self.settings = settings
        self.trackers = [PhaseTracker(settings.polarity), PhaseTracker(settings.polarity)]
        self.started = self.last_tick = now
        self.active = True
        self.stage = "Learning"
        self.baseline = self.goal = self.active_started = self.last_sent = None
        self.stable_since = self.fade_started = None
        self.device_started = self.confirmed = False
        self.last_ack = now
        self.intensity = float(settings.amplitude_percent)
        self._device_stamp = self._host_stamp = None
        self._sample_clock = 0.0
        self.received = [None, None]
        self.reference_bpm = self.reference_at = None
        self.guide_phase = 0.0
        self.phase_at = now
        self.sent_period = None
        return ["STOP_ALL"]

    def update_rate(self, bpm, now, held=False):
        """Accept the existing FFT estimator's fresh rate, never a held display value."""
        if not self.active:
            return
        valid = bpm is not None and math.isfinite(bpm) and 5 <= bpm <= 40 and not held
        self.reference_bpm = float(bpm) if valid else None
        self.reference_at = now if valid else None

    def feed(self, row, now):
        if not self.active or row[0] not in (1, 2):
            return
        # Keep waveform time in the device's clock domain. Freshness and session
        # deadlines use the host clock, so normal MCU oscillator drift cannot
        # accumulate into a false data gap or shift the breathing intervals.
        stamp = row[2]
        if self._device_stamp is None:
            self._device_stamp, self._host_stamp = stamp, now
        delta = ((stamp - self._device_stamp + 2**31) % 2**32 - 2**31) / 1000.0
        # A reboot/clock discontinuity invalidates this session, rather than
        # counting a discontinuity as breathing or automatically restarting it.
        if delta < -.1 or abs(delta - (now - self._host_stamp)) > 2:
            self.reason = "Device clock changed or sensor data delayed; restart guidance."
            return
        self._sample_clock += delta
        self._device_stamp, self._host_stamp = stamp, now
        index = row[0] - 1
        self.received[index] = now
        self.trackers[index].feed(row, self._sample_clock)

    def _tracker_now(self, index, now):
        """Project a recently received device sample without accumulating clock skew."""
        tracker = self.trackers[index]
        return (tracker.last_sample or 0.0) + max(0, now - (self.received[index] or 0.0))

    def _usable(self, index, now):
        return (self.received[index] is not None and now - self.received[index] < .75
                and self.trackers[index].usable(self._tracker_now(index, now)))

    def acknowledge(self, now):
        if self.active and self.device_started:
            self.last_ack = now
            self.confirmed = True

    def stop(self, reason="Stopped"):
        was_active = self.active
        self.active = False
        self.stage = reason
        self.intensity = 0.0
        return ["STOP_ALL"] if was_active else []

    def _fade(self, now, reason):
        if self.fade_started is None:
            self.fade_started = now
            self.fade_intensity = self.intensity
            self.stage = "Fading"
            self.reason = reason

    def tick(self, now):
        if not self.active:
            return []
        dt = max(0, min(now - self.last_tick, .5))
        self.last_tick = now
        if self.reason and self.fade_started is None:
            return self.stop(self.reason)
        limit = self.settings.session_minutes * 60
        if now - self.started >= limit:
            return self.stop("Complete · session time limit")
        if self.device_started and now - self.last_ack >= 1.0:
            return self.stop("Firmware acknowledgement lost; restart guidance")
        if self.sent_period is not None:
            self.guide_phase = (self.guide_phase + (now - self.phase_at) * 1000 / self.sent_period) % 1
        self.phase_at = now
        usable = [(i, t) for i, t in enumerate(self.trackers) if self._usable(i, now)]
        fresh_rate = self.reference_at is not None and 0 <= now - self.reference_at <= 1.75
        if self.sensor is None:
            if not fresh_rate:
                return []
            learned = [(i, t) for i, t in usable
                       if self._tracker_now(i, now) - t.started >= self.settings.learning_seconds
                       and now - self.started >= self.settings.learning_seconds
                       and abs(60 / t.period - self.reference_bpm) <= max(1.5, self.reference_bpm * .2) + 1e-6]
            if not learned:
                return []
            self.sensor, tracker = max(learned, key=lambda item: item[1].span)
            self.baseline = self.reference_bpm
            self.goal = min(self.settings.target_bpm, self.baseline)
            self.guide_bpm = self.baseline
            self.active_started = now
            self.stage = "Following"
        else:
            tracker = self.trackers[self.sensor]
        if not fresh_rate or not self._usable(self.sensor, now):
            self.stable_since = None
            return self.stop("Breathing signal lost or movement detected; restart guidance")
        self.measured_bpm = self.reference_bpm
        if abs(60 / tracker.period - self.measured_bpm) > max(1.5, self.measured_bpm * .2) + 1e-6:
            return self.stop("Phase and rate estimates disagree; restart guidance")
        elapsed = now - self.active_started
        inhale = tracker.inhale if elapsed < 30 else .45 + (tracker.inhale - .45) * max(0, 1 - (elapsed - 30) / 120)
        tracker_now = self._tracker_now(self.sensor, now)
        observed = tracker.phase(tracker_now)
        # Match inhalation/exhalation direction even while their duration ratio
        # gradually changes. Mirror firmware phase to bound accumulated drift.
        observed = (observed / tracker.inhale * inhale if observed < tracker.inhale else
                    inhale + (observed - tracker.inhale) / (1 - tracker.inhale) * (1 - inhale))
        phase_error = (observed - self.guide_phase + .5) % 1 - .5
        # First follow, then aim only five percent below current measured rate.
        # If tracking is difficult, resynchronize without additional slowing.
        if elapsed >= 30 and self.fade_started is None:
            desired = max(self.goal, self.measured_bpm * .95)
            tracking = (abs(self.measured_bpm - self.guide_bpm) <= max(1, self.guide_bpm * .15)
                        and abs(phase_error) <= .25)
            if not tracking:
                # Follow a spontaneous change instead of insisting on a cue
                # that has become faster/slower than the person's breathing.
                # This is resynchronization, not additional slowing pressure.
                self.guide_bpm += (self.measured_bpm - self.guide_bpm) * dt / 5
                self.stage = "Resynchronizing"
            elif desired < self.guide_bpm:
                self.guide_bpm = max(desired, self.guide_bpm - .5 / 60 * dt)
                self.stage = "Maintaining" if self.guide_bpm <= self.goal + .2 else "Slowing"
            else:
                self.stage = "Maintaining" if self.guide_bpm <= self.goal + .2 else "Slowing"
        # Intensity decreases only with measured progress; it never grows on its
        # own when the user's breathing speeds up again.
        progress = max(0, min(1, (self.baseline - self.measured_bpm) / max(.1, self.baseline - self.goal)))
        desired_intensity = self.settings.amplitude_percent * (1 - .5 * progress)
        self.intensity = max(desired_intensity, self.intensity - self.settings.amplitude_percent / 120 * dt) \
            if desired_intensity < self.intensity else self.intensity
        recent = [c[1] for c in tracker.cycles if c[0] >= tracker_now - 60]
        steady = (len(recent) >= 5 and pstdev(recent) / median(recent) <= .15
                  and abs(self.measured_bpm - self.goal) <= 1
                  and abs(60 / tracker.period - self.goal) <= 1)
        self.stable_since = (self.stable_since if self.stable_since is not None else now) if steady else None
        if elapsed >= 300 and self.stable_since is not None and now - self.stable_since >= 180:
            self._fade(now, "Stable target reached; guidance complete (sleep not inferred)")
        if now - self.started >= limit - 60:
            self._fade(now, "Session time limit")
        if self.fade_started is not None:
            self.intensity = self.fade_intensity * max(0, 1 - (now - self.fade_started) / 60)
            if now - self.fade_started >= 60:
                return self.stop("Complete · " + self.reason)
        # Never use the FFT estimate's held value to renew playback or finish a session.
        period_ms = min(12000, max(1500, round(60000 / self.guide_bpm)))
        phase = min(999, round(observed * 1000))
        if not self.device_started:
            self.device_started = True
            self.last_ack = self.last_sent = now
            self.guide_phase = phase / 1000
            self.sent_period = period_ms
            return [f"GUIDE_START,{self.settings.frequency_hz},{round(self.intensity)},"
                    f"{period_ms},{round(inhale * 100)},{int(self.settings.reverse)},{phase}"]
        if not self.confirmed or now - self.last_sent < .25:
            return []
        self.last_sent = now
        # Correct phase gently only while following or after a substantial loss
        # of pace agreement; continual breath resets would defeat slowing.
        hint = phase if elapsed < 30 or abs(phase_error) > .25 or \
            abs(self.measured_bpm - self.guide_bpm) > max(1, self.guide_bpm * .15) else 1000
        if hint != 1000:
            # Same bounded correction as Guide_Update. A delayed reply cannot
            # renew the session indefinitely: missing acknowledgements stop it.
            correction = (hint / 1000 - self.guide_phase + .5) % 1 - .5
            self.guide_phase = (self.guide_phase + max(-.02, min(.02, correction / 4))) % 1
        self.sent_period = period_ms
        return [f"GUIDE_UPDATE,{period_ms},{round(inhale * 100)},{round(self.intensity)},{hint}"]
