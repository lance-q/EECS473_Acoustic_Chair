"""Exercise the preset loop and full FSR plots through a simulated serial device."""

import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QPushButton

from laptop_interface.respiration_test import RespirationTestWindow
from laptop_interface.tests.test_gui_fsr_integration import FakeSerial, pump_until


class RespirationTestWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_preset_loop_and_full_plots_share_one_serial_connection(self):
        device = FakeSerial()
        with patch("laptop_interface.gui.available_ports", return_value=[("fake", "fake")]), \
             patch("laptop_interface.serial_comm.serial.serial_for_url", return_value=device) as open_port:
            window = RespirationTestWindow()
            window.sensing.timer.stop()
            window.show()
            try:
                self.assertIs(window.pages.currentWidget(), window.respiration)
                self.assertEqual(window.pages.count(), 1)
                self.assertEqual([[field.value() for field in row]
                                  for row in window.respiration_fields], [[50, 20, 2000]] * 3)
                self.assertFalse(window.respiration.isEnabled())
                self.assertEqual(len(window.sensing.axes), 6)
                window.toggle_connection()
                self.assertTrue(pump_until(
                    self.app,
                    lambda: window.device_info is not None
                    and all(len(rows) >= 320 for rows in window.sensing.record.samples),
                ))
                self.assertTrue(window.respiration.isEnabled())
                self.assertTrue(window.command_status.isVisible())
                self.assertEqual(open_port.call_count, 1)
                self.assertFalse(any(b"RESP_START" in item for item in device.writes))

                buttons = {button.text(): button for button in window.respiration.findChildren(QPushButton)}
                buttons["Start / Apply parameters"].click()
                expected = b"RESP_START,50,20,2000,50,20,2000,50,20,2000\n"
                self.assertTrue(pump_until(self.app, lambda: any(expected in item for item in device.writes)))
                old_stop_count = sum(b"STOP_ALL\n" in item for item in device.writes)
                buttons["Stop loop"].click()
                self.assertTrue(pump_until(
                    self.app,
                    lambda: sum(b"STOP_ALL\n" in item for item in device.writes) > old_stop_count,
                ))

                record = window.sensing.record
                record.periodic_rates.append((record.epoch, record.now - .1, 12.0, .8, "FSR1+FSR2"))
                window.sensing.last_received = time.monotonic()
                window.sensing.refresh_plots()
                axes = window.sensing.axes
                self.assertIn("FSR1 / PA0 | Raw ADC", axes[0].get_title())
                self.assertIn("FSR1 / PA0 | BW4", axes[1].get_title())
                self.assertIn("FSR2 / PA4 | Raw ADC", axes[2].get_title())
                self.assertIn("FSR2 / PA4 | BW4", axes[3].get_title())
                self.assertIn("Merged breaths", axes[4].get_title())
                self.assertIn("12.0 /min", axes[5].get_title())
                self.assertEqual(axes[0].lines[0].get_ydata()[-1], 2650)
                self.assertAlmostEqual(axes[1].lines[0].get_ydata()[-1], 123.456)
                self.assertEqual([text.get_text() for text in axes[4].texts], ["1+2"])
                self.assertTrue(any(line.get_label() == "Periodic estimate" for line in axes[5].lines))
            finally:
                window.shutdown()
                window.close()
                window.deleteLater()
                self.app.processEvents()


if __name__ == "__main__":
    unittest.main()
