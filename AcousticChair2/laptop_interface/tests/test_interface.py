"""Run with QT_QPA_PLATFORM=offscreen python -m unittest discover -s laptop_interface/tests."""

import csv
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
import serial
from laptop_interface.gui import MainWindow
from laptop_interface.protocol import LineDecoder, parse_sensor, set_zone, start_all
from laptop_interface.recording import Recorder
from laptop_interface.serial_comm import SerialWorker


APP = QApplication.instance() or QApplication([])
VALID = "SENSOR,12345,0.52,12.4,10.8,11.2,68"


def pump_until(predicate, seconds=3):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        APP.processEvents()
        if predicate():
            return True
        time.sleep(0.005)
    return False


class ProtocolTests(unittest.TestCase):
    def test_samples_and_optional_values(self):
        sample = parse_sensor(VALID)
        self.assertEqual(sample.timestamp_ms, 12345)
        self.assertIsNone(sample.breathing_rate)
        self.assertEqual(parse_sensor(VALID + ",12").breathing_rate, 12)
        self.assertIsNone(parse_sensor("SENSOR,1,NA,,1,2,NA").respiration)

    def test_bad_messages(self):
        for line in ("", "SENSOR,1,2", VALID.replace("0.52", "nan"),
                     VALID.replace("12345", "-1"), VALID.replace("68", "inf"),
                     VALID.replace("12.4", "oops")):
            with self.subTest(line=line), self.assertRaises(ValueError):
                parse_sensor(line)

    def test_framing_and_recovery(self):
        decoder = LineDecoder(limit=64)
        self.assertEqual(decoder.feed(b"SENSOR,123"), [])
        self.assertEqual(decoder.feed(b"45,0.52,12.4,10.8,11.2,68\r\nOK\n"), [VALID, "OK"])
        self.assertEqual(decoder.feed(b"X" * 100 + b"\nOK\n"), ["OK"])
        self.assertEqual(decoder.feed(b"\xff\n"), ["\ufffd"])

    def test_commands(self):
        self.assertEqual(set_zone(1, 120, 60), "SET_ZONE,1,120,60")
        self.assertEqual(start_all([1, 3]), "START_ALL,1,3")
        with self.assertRaises(ValueError):
            set_zone(5, 120, 50)


class RecordingTests(unittest.TestCase):
    def test_pause_resume_and_export(self):
        recorder = Recorder()
        self.addCleanup(recorder.close)
        sample = parse_sensor(VALID)
        recorder.append(sample, "simulation")
        self.assertEqual(recorder.count, 0)
        recorder.active = True
        recorder.append(sample, "simulation")
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / "samples.csv")
            recorder.export(path)
            recorder.append(sample, "serial")
            recorder.export(path)
            with open(path, newline="") as file:
                rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["device_timestamp_ms"], "12345")
        self.assertEqual(rows[1]["source"], "serial")
        self.assertTrue(rows[0]["received_at_utc"].endswith("+00:00"))


class SerialTests(unittest.TestCase):
    def test_loopback_fragmented_data_and_shutdown(self):
        worker = SerialWorker("loop://")
        samples, messages = [], []
        worker.sample.connect(samples.append)
        worker.message.connect(messages.append)
        worker.start()
        try:
            worker.send(["SENSOR,bad", VALID, "GET_STATUS"])
            self.assertTrue(pump_until(lambda: len(samples) == 1 and "GET_STATUS" in messages))
            self.assertEqual(samples[0].heart_rate, 68)
            self.assertIn("Ignored malformed sensor message", messages)
        finally:
            worker.stop()
            self.assertTrue(worker.wait(2000))

    def test_open_failure(self):
        worker = SerialWorker("invalid")
        errors = []
        worker.problem.connect(errors.append)
        with patch("laptop_interface.serial_comm.serial.serial_for_url",
                   side_effect=serial.SerialException("device unplugged")):
            worker.start()
            self.assertTrue(pump_until(lambda: bool(errors)))
            self.assertTrue(worker.wait(2000))
        self.assertIn("device unplugged", errors[0])


class WindowTests(unittest.TestCase):
    def setUp(self):
        self.window = MainWindow(30, 300)
        self.window.show()

    def tearDown(self):
        self.window.exported_count = self.window.recorder.count
        self.window.close()
        self.assertTrue(pump_until(lambda: not self.window.isVisible()))
        self.window.deleteLater()
        APP.processEvents()

    def simulate(self):
        self.window.simulation.setChecked(True)
        self.window.toggle_connection()

    def test_offline_startup_and_limits(self):
        self.assertFalse(self.window.online)
        self.assertFalse(self.window.controls.isEnabled())
        self.assertEqual(self.window.zones[0].frequency.minimum(), 30)
        self.assertEqual(self.window.zones[0].frequency.maximum(), 300)

    def test_simulation_controls_recording_and_disconnect(self):
        self.simulate()
        self.window.toggle_recording()
        self.assertTrue(pump_until(lambda: self.window.recorder.count >= 3))
        self.assertGreater(len(self.window.sensors.history), 0)
        self.assertIn("SIMULATION", self.window.connection_status.text())
        zone = self.window.zones[0]
        zone.frequency_slider.setValue(150)
        self.assertEqual(zone.frequency.value(), 150)
        zone.start_button.click()
        self.assertTrue(zone.running)
        zone.enabled.setChecked(False)
        self.assertFalse(zone.running)
        self.window.start_all_button.click()
        self.assertFalse(zone.running)
        self.assertTrue(all(z.running for z in self.window.zones[1:]))
        self.window.stop_all_button.click()
        self.assertTrue(all(not z.running for z in self.window.zones))
        self.window.toggle_connection()
        self.assertFalse(self.window.online)
        self.assertFalse(self.window.recorder.active)
        self.assertEqual(len(self.window.sensors.history), 0)

    def test_connection_failure_restores_controls(self):
        self.window.ports.setEditText("/nonexistent/acoustic-chair-port")
        self.window.toggle_connection()
        self.assertTrue(pump_until(lambda: self.window.worker is None))
        self.assertFalse(self.window.online)
        self.assertTrue(self.window.simulation.isEnabled())
        self.assertIn("Serial connection ended", self.window.connection_status.text())

    @unittest.skipUnless(hasattr(os, "openpty"), "Requires a POSIX pseudo-terminal")
    def test_live_serial_device_disconnection(self):
        master, slave = os.openpty()
        try:
            self.window.ports.setEditText(os.ttyname(slave))
            self.window.toggle_connection()
            self.assertTrue(pump_until(lambda: self.window.online))
            self.window.toggle_recording()
            os.write(master, b"SENSOR,12345,0.52,")
            APP.processEvents()
            self.assertEqual(self.window.recorder.count, 0)
            os.write(master, b"12.4,10.8,11.2,68\n")
            self.assertTrue(pump_until(lambda: self.window.recorder.count == 1))
            os.close(master)
            master = None
            self.assertTrue(pump_until(lambda: self.window.worker is None))
            self.assertFalse(self.window.online)
            self.assertFalse(self.window.recorder.active)
            self.assertTrue(self.window.simulation.isEnabled())
            self.assertIn("Serial connection ended", self.window.connection_status.text())
        finally:
            if master is not None:
                os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
