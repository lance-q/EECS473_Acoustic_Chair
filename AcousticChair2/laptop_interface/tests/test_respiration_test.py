"""Exercise the preset loop and full FSR plots through a simulated serial device."""

import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QPushButton

from laptop_interface.respiration_test import RespirationTestWindow
from laptop_interface.tests.test_gui_fsr_integration import SAMPLES, FakeSerial, pump_until


class RespirationTestWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_preset_loop_and_full_plots_share_one_serial_connection(self):
        device = FakeSerial(transducer_count=4)
        with patch("laptop_interface.gui.available_ports", return_value=[("fake", "fake")]), \
             patch("laptop_interface.serial_comm.serial.serial_for_url", return_value=device) as open_port:
            window = RespirationTestWindow()
            window.sensing.timer.stop()
            window.show()
            try:
                self.assertIs(window.pages.currentWidget(), window.respiration)
                self.assertEqual(window.pages.count(), 1)
                self.assertEqual([[field.value() for field in row]
                                  for row in window.respiration_fields], [[50, 20]] * 4)
                self.assertEqual([[slider.value() for slider in row]
                                  for row in window.respiration_sliders], [[50, 20]] * 4)
                self.assertEqual((window.respiration_rate.value(), window.respiration_inhale.value(),
                                  window.respiration_pause.value(), window.respiration_width.value()),
                                 (6.0, 40, 0, 1.5))
                self.assertIn("Inhale 4.0 s", window.respiration_timing.text())
                # Fractional rhythm controls stay in sync with their sliders.
                window.respiration_rhythm_sliders[0].setValue(75)
                self.assertAlmostEqual(window.respiration_rate.value(), 7.5)
                window.respiration_rate.setValue(6.0)
                self.assertEqual(window.respiration_rhythm_sliders[0].value(), 60)
                window.respiration_sliders[0][1].setValue(35)
                self.assertEqual(window.respiration_fields[0][1].value(), 35)
                window.respiration_fields[0][1].setValue(20)
                self.assertEqual(window.respiration_sliders[0][1].value(), 20)
                self.assertFalse(window.respiration.isEnabled())
                self.assertEqual(len(window.sensing.axes), 3)
                window.toggle_connection()
                self.assertTrue(pump_until(
                    self.app,
                    lambda: window.device_info is not None
                    and all(len(rows) >= SAMPLES for rows in window.sensing.record.samples),
                ))
                self.assertTrue(window.respiration.isEnabled())
                self.assertTrue(window.command_status.isVisible())
                self.assertEqual(open_port.call_count, 1)
                self.assertFalse(any(b"RESP_START" in item for item in device.writes))

                buttons = {button.text(): button for button in window.respiration.findChildren(QPushButton)}
                buttons["Start / Apply parameters"].click()
                expected = b"RESP_START,4000,6000,0,150," + b",".join([b"50,20"] * 4) + b"\n"
                self.assertTrue(pump_until(self.app, lambda: any(expected in item for item in device.writes)))
                old_stop_count = sum(b"STOP_ALL\n" in item for item in device.writes)
                buttons["Stop loop"].click()
                self.assertTrue(pump_until(
                    self.app,
                    lambda: sum(b"STOP_ALL\n" in item for item in device.writes) > old_stop_count,
                ))

                window.sensing.last_received = time.monotonic()
                window.sensing.refresh_plots()
                axes = window.sensing.axes
                lines = {line.get_gid(): line for line in axes[0].lines}
                # Panel 1: both filtered signals on one axis and each sensor's MCU peak (red x).
                self.assertIn("FSR1 / PA0 and FSR2 / PA4 | BW4", axes[0].get_title())
                self.assertAlmostEqual(lines["filtered0"].get_ydata()[-1], 123.456)
                self.assertAlmostEqual(lines["filtered1"].get_ydata()[-1], 98.765)
                self.assertEqual(len(lines["peak0"].get_xdata()), 1)
                self.assertEqual(len(lines["peak1"].get_xdata()), 1)
                # Panels 2-3: raw signals; no merged-breath or rate panels.
                self.assertIn("FSR1 / PA0 | Raw ADC", axes[1].get_title())
                self.assertIn("FSR2 / PA4 | Raw ADC", axes[2].get_title())
                self.assertEqual(axes[1].lines[0].get_ydata()[-1], 2650)
                self.assertEqual(axes[2].lines[0].get_ydata()[-1], 2048)
                self.assertFalse(any("Merged" in ax.get_title() or "breathing" in ax.get_title()
                                     for ax in axes))
                # Live breathing rate at the top right; the fake device has no breathing rhythm.
                self.assertEqual(window.sensing.rate_label.text(), "Rate (FFT, 20 s): -- /min")
                # Counting method: one merged breath but less than 15 s of data, so no rate yet.
                self.assertEqual(window.sensing.count_label.text(), "Rate (count, 30 s): -- /min")
            finally:
                window.shutdown()
                window.close()
                window.deleteLater()
                self.app.processEvents()


if __name__ == "__main__":
    unittest.main()
