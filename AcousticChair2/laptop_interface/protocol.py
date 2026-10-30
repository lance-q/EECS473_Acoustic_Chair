"""Proposed wire protocol; firmware support must be implemented separately."""

from dataclasses import dataclass
import math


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
    if zone not in range(1, 5) or frequency <= 0 or not 0 <= amplitude <= 100:
        raise ValueError("Invalid zone settings")
    return f"SET_ZONE,{zone},{frequency},{amplitude}"


def zone_command(action: str, zone: int) -> str:
    if action not in ("START", "STOP") or zone not in range(1, 5):
        raise ValueError("Invalid zone command")
    return f"{action},{zone}"


def start_all(zones: list[int]) -> str:
    # Proposed extension: atomically start ONLY the listed enabled zones.
    if not zones or any(z not in range(1, 5) for z in zones):
        raise ValueError("Select at least one zone")
    return "START_ALL," + ",".join(map(str, zones))
