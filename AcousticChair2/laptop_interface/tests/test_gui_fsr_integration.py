"""Smoke-test the GUI and current mixed serial protocol without hardware."""

import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from laptop_interface.gui import MainWindow
from laptop_interface.tests.test_serial_stream import frame


class FakeSerial:
    def __init__(self):
        self.pending = bytearray()
        self.writes = []

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, count):
        if not self.pending:
            time.sleep(0.001)
            return b""
        count = min(count, 13)
        chunk = bytes(self.pending[:count])
        del self.pending[:count]
        return chunk

    def write(self, data):
        self.writes.append(bytes(data))
        if b"INFO\n" in data:
            self.pending.extend(b"OK\nINFO,3,4000,500,500\nSTATE,3,0\n")
            for i in range(320):
                tick = 10000 + i * 1000 // 120
                first_peak, second_peak = i == 96, i == 207
                self.pending.extend(frame(
                    42 + i, tick,
                    flags1=5 if first_peak else 1, flags2=5 if second_peak else 1,
                    peak_tick1=tick - 500 if first_peak else 0,
                    peak_tick2=tick + 1 - 500 if second_peak else 0,
                    peak_value1=123456 if first_peak else 0,
                    peak_value2=98765 if second_peak else 0,
                ))
        return len(data)


def pump_until(app, predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        app.processEvents()
        if predicate():
            return True
        time.sleep(0.005)
    return False


class GuiFsrIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_connect_and_receive_binary_samples_and_ascii_status(self):
        device = FakeSerial()
        with patch("laptop_interface.gui.available_ports", return_value=[("fake", "fake")]), \
             patch("laptop_interface.serial_comm.serial.serial_for_url", return_value=device):
            window = MainWindow()
            window.show()
            try:
                window.toggle_connection()
                self.assertTrue(pump_until(
                    self.app,
                    lambda: window.device_info is not None
                    and all(len(rows) >= 320 for rows in window.sensing.record.samples)
                    and "Device reports" in window.command_status.text(),
                ))
                self.assertEqual(window.device_info.transducer_count, 3)
                self.assertIn("0 of 3", window.command_status.text())
                self.assertEqual(window.sensing.record.samples[0][-1][4], 2650)
                self.assertEqual(window.sensing.record.samples[1][-1][4], 2048)
                window.sensing.refresh_plots()
                self.assertEqual(len(window.sensing.axes), 3)
                self.assertIn("PA0", window.sensing.axes[0].get_title())
                self.assertIn("PA4", window.sensing.axes[1].get_title())
                self.assertAlmostEqual(window.sensing.axes[0].lines[0].get_ydata()[-1], 123.456)
                self.assertAlmostEqual(window.sensing.axes[1].lines[0].get_ydata()[-1], 98.765)
                self.assertEqual(len(window.sensing.record.events), 1)
                self.assertEqual(window.sensing.record.events[0][2], "1+2")
                self.assertEqual([t.get_text() for t in window.sensing.axes[2].texts], ["1+2"])
                self.assertTrue(any(b"INFO\n" in payload for payload in device.writes))

                old_record, worker = window.sensing.record, window.worker
                window.sensing.clear_button.click()
                self.assertTrue(window.online)
                self.assertIs(window.worker, worker)
                self.assertIsNot(window.sensing.record, old_record)
                self.assertEqual(window.sensing.record.samples, [[], []])
                self.assertEqual(window.sensing.record.peaks, [[], []])
                self.assertEqual(window.sensing.record.events, [])
                self.assertEqual(window.sensing.record.fusion.pending, [])
                self.assertEqual(len(window.sensing.axes[0].lines), 0)
                self.assertEqual(len(window.sensing.axes[2].texts), 0)
                window.sensing.receive((1, 500, 20000, 1500, 1, 1499000, 1499000,
                                        0, 0, -1, 0, 0))
                self.assertEqual(window.sensing.record.origin, 20000)
                self.assertEqual(window.sensing.record.samples[0][0][2], 1499)
            finally:
                window.shutdown()
                window.close()
                window.deleteLater()
                self.app.processEvents()


if __name__ == "__main__":
    unittest.main()
