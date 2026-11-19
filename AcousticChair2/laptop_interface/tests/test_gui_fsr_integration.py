"""Smoke-test the GUI and current mixed serial protocol without hardware."""

import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from laptop_interface.gui import MainWindow
from laptop_interface.tests.test_serial_stream import frame


# Long enough that the peak pair at samples 96/207 is past the fusion delay.
SAMPLES = 640


class FakeSerial:
    def __init__(self, transducer_count=3):
        self.transducer_count = transducer_count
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
            count = self.transducer_count
            self.pending.extend(f"OK\nINFO,{count},4000,500,500\nSTATE,{count},0\n".encode())
            for i in range(SAMPLES):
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
                    and all(len(rows) >= SAMPLES for rows in window.sensing.record.samples)
                    and "Device reports" in window.command_status.text(),
                ))
                self.assertEqual(window.device_info.transducer_count, 3)
                self.assertIn("0 of 3", window.command_status.text())
                self.assertEqual(window.sensing.record.samples[0][-1][4], 2650)
                self.assertEqual(window.sensing.record.samples[1][-1][4], 2048)
                window.sensing.refresh_plots()
                axes = window.sensing.axes
                # Main window: one panel with both filtered signals and their MCU peaks.
                self.assertEqual(len(axes), 1)
                lines = {line.get_gid(): line for line in axes[0].lines}
                self.assertAlmostEqual(lines["filtered0"].get_ydata()[-1], 123.456)
                self.assertAlmostEqual(lines["filtered1"].get_ydata()[-1], 98.765)
                self.assertEqual(len(lines["peak0"].get_xdata()), 1)
                self.assertEqual(len(lines["peak1"].get_xdata()), 1)
                # Merged breaths are still found (and counted) but not drawn.
                self.assertEqual(len(window.sensing.record.events), 1)
                self.assertEqual(window.sensing.record.events[0][2], "1+2")
                self.assertEqual(window.sensing.rate_label.text(), "Rate (FFT, 20 s): -- /min")
                self.assertEqual(window.sensing.count_label.text(), "Rate (count, 30 s): -- /min")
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
