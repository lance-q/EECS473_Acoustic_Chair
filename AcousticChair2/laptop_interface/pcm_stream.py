"""Credit-based PCM sender, advanced only by the serial worker thread.

Wire extension (all lines are ASCII):
 PCM_INFO -> PCM_INFO,<enabled>,<ring capacity>,<maximum block samples>
 PCM_OPEN,<session>,<one-based output>,<actual sample rate>
 PCM_DATA,<session>,<sequence>,<count>,<CRC16 decimal>,<base64 packed12>
 PCM_START/PCM_END/PCM_STOP/PCM_STATUS,<session>
 Success -> PCM_STATUS,<session>,<next sequence>,<free>,<state>,<underruns>,<DMA misses>
 States: 0 idle, 1 prefill, 2 running, 3 draining, 4 stopping, 5 underrun.
 Twelve-bit pairs are packed as [a>>4, ((a&15)<<4)|(b>>8), b&255].
 CRC-16/CCITT-FALSE covers the packed bytes, including a midscale odd-count pad.
"""

import base64
import binascii
from dataclasses import dataclass
import secrets
import time

import numpy as np


@dataclass(frozen=True)
class AudioRequest:
    samples: np.ndarray
    channel: int
    rate: int
    loop: bool
    capacity: int
    block: int


def pcm_packet(session, sequence, samples):
    values = np.asarray(samples, dtype=np.int64)
    if values.ndim != 1 or not 1 <= len(values) <= 256 or np.any((values < 0) | (values > 4095)):
        raise ValueError("PCM block must contain unsigned 12-bit DAC codes")
    count = len(values)
    if count % 2:
        values = np.append(values, 2048)
    a, b = values[::2], values[1::2]
    raw = np.column_stack((a >> 4, (a & 15) << 4 | b >> 8, b & 255)).astype(np.uint8).tobytes()
    encoded = base64.b64encode(raw).decode("ascii")
    return f"PCM_DATA,{session},{sequence},{count},{binascii.crc_hqx(raw, 0xffff)},{encoded}"


class PcmSender:
    """One acknowledged block in flight; credits never assume host/device clock sync."""

    def __init__(self, report):
        self.report = report
        self.request = None
        self.session = 0
        self.pending = None
        self.phase = "idle"
        self.next_at = 0.0

    def begin(self, request):
        if self.request is not None:
            raise ValueError("Stop the current debug stream before starting another")
        if (not len(request.samples) or not 1 <= request.block <= 256
                or request.capacity < request.block or not 1 <= request.channel <= 32):
            raise ValueError("Invalid PCM stream configuration")
        self.request = request
        self.session = secrets.randbelow(0x7ffffffe) + 1
        self.sequence = self.position = self.queued = 0
        self.free = 0
        self.phase = "opening"
        self.pending = None
        self.first_open = True
        self.opened_at = time.monotonic()
        self.next_at = 0.0
        self.error = ""
        self.last_response = "none"
        self.pending_description = "PCM_OPEN"
        self.probe_sent = False
        self.report("Opening debug PCM stream…", True, request.channel)

    def stop(self, error=""):
        if self.request is not None:
            self.error = error or self.error
            if self.phase == "opening" and self.first_open:
                self.finish()  # OPEN has not reached the device yet.
                return
            self.phase = "stopping"
            self.pending = None
            self.next_at = 0.0
            self.stopping_at = time.monotonic()

    def finish(self):
        channel = self.request.channel
        self.request = None
        self.pending = None
        self.phase = "idle"
        self.report(self.error or "Debug PCM stopped", False, channel)

    def feed(self, line):
        if self.request is None:
            return
        if line == "ERR input":
            self.last_response = line
            self.stop("Device reported serial input overflow or an invalid packet line")
            return
        if not line.startswith("PCM_"):
            return
        self.last_response = line[:120]
        fields = line.split(",")
        try:
            if int(fields[1]) != self.session:
                return
            if fields[0] == "PCM_BUSY":
                if self.phase == "opening":
                    self.pending = None
                    self.next_at = time.monotonic() + 0.05
                return
            if fields[0] == "PCM_ERR":
                if self.phase == "stopping":
                    self.error = (self.error or "Debug stop rejected") + "; stop unconfirmed"
                    self.finish()
                    return
                self.stop("Device rejected PCM packet; playback stopped")
                return
            if fields[0] != "PCM_STATUS":
                return
            if len(fields) != 7:
                raise ValueError("PCM_STATUS must contain 7 fields")
            sequence, free, state, underruns, misses = map(int, fields[2:])
            if not 0 <= free <= self.request.capacity or state not in range(6):
                raise ValueError("Invalid PCM status")
            if self.phase == "stopping":
                if state not in (0, 4, 5):
                    return  # Late ACK from a packet sent before STOP.
                self.pending = None
                self.next_at = time.monotonic() + 0.02
                if state == 0:
                    self.finish()
                return
            if underruns:
                self.stop(f"PCM buffer underrun ({underruns}); playback stopped")
                return
            if self.pending and self.pending[0] == "data":
                if sequence != self.sequence + 1:
                    return
                self.sequence = sequence
            elif sequence != self.sequence:
                return
            self.pending = None
            self.free = free
            if self.phase == "opening" and state == 1:
                self.phase = "prefill"
                self.initial_misses = misses
            elif self.phase == "arming" and state == 1:
                self.phase = "armed"
            elif self.phase == "starting" and state in (0, 2, 3, 4):
                if state == 0:
                    self.finish()
                    return
                self.phase = "playing" if state == 2 else "draining"
                self.report("Playing debug PCM", True, self.request.channel)
            elif self.phase == "ending" and state in (0, 3, 4):
                self.phase = "draining"
            elif self.phase in ("playing", "draining") and state == 0:
                if self.phase == "playing":
                    self.error = "Debug PCM stopped by device / normal controls"
                self.finish()
                return
            if misses > getattr(self, "initial_misses", misses):
                self.stop("DAC transfer missed its timer deadline; playback stopped")
        except (ValueError, IndexError):
            self.stop(f"Malformed PCM response: {self.last_response}")

    def next_commands(self, now=None):
        if self.request is None:
            return []
        now = time.monotonic() if now is None else now
        if self.phase == "opening" and now - self.opened_at > 3:
            self.stop("PCM open timed out; check debug firmware support")
        if self.phase == "stopping" and now - self.stopping_at > 2:
            self.error = self.error or "Debug stop unconfirmed; check the connection"
            self.finish()
            return []
        if self.pending:
            if now - self.pending[1] > 1.5:
                if self.phase == "stopping":
                    self.error = (self.error or "PCM acknowledgement timed out") + "; stop unconfirmed"
                    self.finish()
                    return []
                self.stop(f"{self.pending_description} acknowledgement timed out; "
                          f"last device reply: {self.last_response}")
            elif (self.pending[0] == "data" and now - self.pending[1] > 0.15
                  and not self.probe_sent):
                # A data block can have arrived even if its ACK was lost. Query
                # its sequence/credits without resending or duplicating samples.
                self.probe_sent = True
                return [f"PCM_STATUS,{self.session}"]
            else:
                return []
        if now < self.next_at:
            return []
        r = self.request
        kind = "control"
        if self.phase == "opening":
            commands = ([f"STOP,{r.channel}"] if self.first_open else [])
            self.first_open = False
            commands.append(f"PCM_OPEN,{self.session},{r.channel},{r.rate}")
        elif self.phase == "stopping":
            commands = [f"PCM_STOP,{self.session}"]
        elif self.phase in ("draining", "ending"):
            commands = [f"PCM_STATUS,{self.session}"]
            self.next_at = now + 0.05
        elif self.phase == "prefill" and self.queued >= (
                r.capacity // 2 if r.loop else min(r.capacity // 2, len(r.samples))):
            if not r.loop and self.position == len(r.samples):
                commands = [f"PCM_END,{self.session}"]
                self.phase = "arming"
            else:
                commands = [f"PCM_START,{self.session}"]
                self.phase = "starting"
        elif self.phase == "armed":
            commands = [f"PCM_START,{self.session}"]
            self.phase = "starting"
        elif self.phase == "playing" and self.position == len(r.samples) and not r.loop:
            commands = [f"PCM_END,{self.session}"]
            self.phase = "ending"
        elif self.phase in ("prefill", "playing"):
            count = r.block if r.loop else min(r.block, len(r.samples) - self.position)
            if count > 0 and self.free >= count:
                indices = (np.arange(count) + self.position) % len(r.samples)
                commands = [pcm_packet(self.session, self.sequence, r.samples[indices])]
                self.position += count
                if r.loop:
                    self.position %= len(r.samples)
                self.queued += count
                kind = "data"
            else:
                commands = [f"PCM_STATUS,{self.session}"]
                self.next_at = now + 0.02
        else:
            return []
        self.pending = (kind, now)
        self.probe_sent = False
        self.pending_description = (f"PCM_DATA sequence {self.sequence}" if kind == "data"
                                    else commands[-1].split(",", 1)[0])
        return commands
