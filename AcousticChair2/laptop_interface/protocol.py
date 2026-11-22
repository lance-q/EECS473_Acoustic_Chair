"""Newline-delimited ASCII protocol shared with the STM32 command handler."""

from dataclasses import dataclass
import math

MAX_TRANSDUCERS = 32


@dataclass(frozen=True)
class DeviceInfo:
    transducer_count: int
    sample_rate_hz: int
    max_frequency_hz: int
    max_amplitude_code: int


def parse_device_info(line: str) -> DeviceInfo:
    fields = line.split(",")
    if len(fields) != 5 or fields[0] != "INFO":
        raise ValueError("Expected INFO with 5 fields")
    info = DeviceInfo(*(int(value) for value in fields[1:]))
    if not (1 <= info.transducer_count <= MAX_TRANSDUCERS
            and 1 <= info.max_frequency_hz <= info.sample_rate_hz // 2
            and 1 <= info.max_amplitude_code <= 2047):
        raise ValueError("Invalid device capabilities")
    return info


def parse_device_state(line: str) -> tuple[int, int]:
    fields = line.split(",")
    if len(fields) != 3 or fields[0] != "STATE":
        raise ValueError("Expected STATE with 3 fields")
    count, mask = (int(value) for value in fields[1:])
    if not 1 <= count <= MAX_TRANSDUCERS or not 0 <= mask < (1 << count):
        raise ValueError("Invalid device state")
    return count, mask


@dataclass(frozen=True)
class SensorSample:
    timestamp_ms: int
    respiration: float | None
    pressure1: float | None
    pressure2: float | None
    pressure3: float | None
    heart_rate: float | None
    breathing_rate: float | None = None


def optional_number(value: str) -> float | None:
    if value.strip().upper() in ("", "NA", "N/A"):
        return None
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Non-finite sensor value")
    return number


def parse_sensor(line: str) -> SensorSample:
    # Optional eighth field: breathing rate in breaths/min. Blank/NA means absent.
    fields = line.strip().split(",")
    # Current firmware sends seq,timestamp_ms,raw_adc,conversion_ok.
    if len(fields) == 4 and fields[0].isdigit():
        sequence, timestamp, adc, ok = map(int, fields)
        if sequence < 0 or timestamp < 0 or not 0 <= adc <= 4095 or ok not in (0, 1):
            raise ValueError("Invalid raw sensor sample")
        return SensorSample(timestamp, float(adc) if ok else None,
                            None, None, None, None)
    if len(fields) not in (7, 8) or fields[0] != "SENSOR":
        raise ValueError("Expected SENSOR with 7 or 8 fields")
    timestamp = int(fields[1])
    if timestamp < 0:
        raise ValueError("Negative device timestamp")
    return SensorSample(timestamp, *(optional_number(v) for v in fields[2:]))


class LineDecoder:
    """Bounded framing that discards an oversized line through its newline."""

    def __init__(self, limit: int = 1024):
        self.limit = limit
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, data: bytes) -> list[str]:
        lines = []
        for byte in data:
            if byte == 10:
                if not self.discarding:
                    lines.append(self.buffer.decode("ascii", errors="replace").rstrip("\r"))
                self.buffer.clear()
                self.discarding = False
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) > self.limit:
                    self.buffer.clear()
                    self.discarding = True
        return lines


def set_zone(zone: int, frequency: int, amplitude: int) -> str:
    if not 1 <= zone <= MAX_TRANSDUCERS or frequency <= 0 or not 0 <= amplitude <= 100:
        raise ValueError("Invalid zone settings")
    return f"SET_ZONE,{zone},{frequency},{amplitude}"


def zone_command(action: str, zone: int) -> str:
    if action not in ("START", "STOP") or not 1 <= zone <= MAX_TRANSDUCERS:
        raise ValueError("Invalid zone command")
    return f"{action},{zone}"


def start_all(zones: list[int]) -> str:
    # Firmware atomically starts ONLY the listed enabled outputs.
    if (not zones or len(set(zones)) != len(zones)
            or any(not 1 <= z <= MAX_TRANSDUCERS for z in zones)):
        raise ValueError("Select at least one zone")
    return "START_ALL," + ",".join(map(str, zones))


# Smooth respiration sweep (see respiration_loop in hw/src/transducer_array.c).
RESPIRATION_ZONES = 4
RESPIRATION_MIN_PHASE_MS = 200
RESPIRATION_MAX_PHASE_MS = 60000
RESPIRATION_MIN_WIDTH_X100 = 50
RESPIRATION_MAX_WIDTH_X100 = 400


@dataclass(frozen=True)
class BreathTiming:
    inhale_ms: int
    exhale_ms: int
    pause_ms: int

    @property
    def period_ms(self) -> int:
        return self.inhale_ms + self.exhale_ms + self.pause_ms


def breath_timing(rate_per_min: float, inhale_percent: float,
                  pause_percent: float) -> BreathTiming:
    """Split one breath. The pause is a share of the whole breath; inhale is a
    share of the remaining moving time (inhale + exhale)."""
    if rate_per_min <= 0 or not 0 < inhale_percent < 100 or not 0 <= pause_percent < 100:
        raise ValueError("Invalid breathing rate or shares")
    period = round(60000 / rate_per_min)
    pause = round(period * pause_percent / 100)
    inhale = round((period - pause) * inhale_percent / 100)
    exhale = period - pause - inhale
    if (min(inhale, exhale) < RESPIRATION_MIN_PHASE_MS
            or max(inhale, exhale, pause) > RESPIRATION_MAX_PHASE_MS):
        raise ValueError("Inhale and exhale must each last 0.2-60 s")
    return BreathTiming(inhale, exhale, pause)


def respiration_start(timing: BreathTiming, width_zones: float,
                      zones: list[tuple[int, int]]) -> str:
    """RESP_START,inhale_ms,exhale_ms,pause_ms,width_x100,<freq,amp%> for A-D."""
    width = round(width_zones * 100)
    if (len(zones) != RESPIRATION_ZONES
            or not RESPIRATION_MIN_WIDTH_X100 <= width <= RESPIRATION_MAX_WIDTH_X100
            or any(frequency <= 0 or not 0 <= amplitude <= 100 for frequency, amplitude in zones)):
        raise ValueError("Invalid respiration sweep settings")
    values = (timing.inhale_ms, timing.exhale_ms, timing.pause_ms, width,
              *(int(value) for zone in zones for value in zone))
    return "RESP_START," + ",".join(map(str, values))


def parse_fsr(line):
    """Use the same twelve-field validation as the standalone receiver."""
    row = tuple(map(int, line.strip().split(",")))
    if (len(row) != 12 or row[0] not in (1, 2)
            or any(row[i] not in (0, 1) for i in (4, 7, 8))):
        raise ValueError("Invalid dual-FSR message")
    return row
