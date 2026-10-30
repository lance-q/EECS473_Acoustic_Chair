"""Disk-backed recording avoids growing an in-memory sample list indefinitely."""

import csv
from dataclasses import astuple
from datetime import datetime, timezone
import shutil
import tempfile


class Recorder:
    def __init__(self):
        self.file = tempfile.TemporaryFile(mode="w+", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "received_at_utc", "source", "device_timestamp_ms", "respiration",
            "pressure1_kpa", "pressure2_kpa", "pressure3_kpa", "heart_rate_bpm",
            "breathing_rate_per_min"])
        self.active = False
        self.count = 0

    def append(self, sample, source: str):
        if self.active:
            self.writer.writerow([datetime.now(timezone.utc).isoformat(), source,
                                  *astuple(sample)])
            self.count += 1

    def export(self, path: str):
        self.file.flush()
        self.file.seek(0)
        try:
            with open(path, "w", newline="", encoding="utf-8") as output:
                shutil.copyfileobj(self.file, output)
        finally:
            self.file.seek(0, 2)

    def close(self):
        self.file.close()
