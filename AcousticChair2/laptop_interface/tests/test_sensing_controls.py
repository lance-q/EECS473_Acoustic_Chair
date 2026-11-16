"""Verify recording and clear actions without opening a serial port."""

import csv
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication
from laptop_interface.sensing import SensingPanel


class SensingControlsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.panel = SensingPanel()
        self.panel.timer.stop()
        self.panel.show()
        self.app.processEvents()

    def tearDown(self):
        self.panel.shutdown()
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()

    def start(self, path):
        with patch("laptop_interface.sensing.QFileDialog.getSaveFileName",
                   return_value=(str(path), "CSV files (*.csv)")):
            self.panel.record_button.click()
        self.assertIsNotNone(self.panel.recorder)
        self.assertFalse(self.panel.record_button.isEnabled())
        self.assertTrue(self.panel.end_record_button.isEnabled())

    def sample(self):
        self.panel.receive((1, 0, 1000, 1234, 1, 1250500, 1200000,
                            0, 0, -1, 0, 0))
        self.panel.receive((2, 0, 1001, 2345, 1, 2100500, 2100000,
                            0, 0, -1, 0, 0))

    def test_end_saves_file_but_keeps_display_history(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "samples.csv"
            self.start(path)
            self.sample()
            self.panel.end_record_button.click()
            self.assertIsNone(self.panel.recorder)
            self.assertTrue(self.panel.record_button.isEnabled())
            self.assertFalse(self.panel.end_record_button.isEnabled())
            self.assertEqual([len(rows) for rows in self.panel.record.samples], [1, 1])
            self.assertIn(str(path), self.panel.record_status.text())
            self.panel.receive((1, 1, 1008, 1235, 1, 1251000, 1200000,
                                0, 0, -1, 0, 0))
            self.assertEqual([len(rows) for rows in self.panel.record.samples], [2, 1])
            with path.open(newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r["filtered_adc"] for r in rows], ["1250.5", "2100.5"])
            self.assertEqual([r["fusion_confirmed"] for r in rows], ["0", "0"])

    def test_clear_saves_active_recording_and_resets_history(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "samples.csv"
            self.start(path)
            self.sample()
            old_record = self.panel.record
            self.panel.clear_button.click()
            self.assertIsNone(self.panel.recorder)
            self.assertIsNot(self.panel.record, old_record)
            self.assertEqual(self.panel.record.samples, [[], []])
            self.assertEqual(self.panel.record.events, [])
            self.assertIsNone(self.panel.record.origin)
            self.assertIn("Data cleared", self.panel.record_status.text())
            self.assertIn(str(path), self.panel.record_status.text())
            self.assertTrue(self.panel.record_button.isEnabled())
            self.assertFalse(self.panel.end_record_button.isEnabled())
            with path.open(newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r["raw_adc"] for r in rows], ["1234", "2345"])

    def test_clear_preserves_display_if_saving_fails(self):
        with tempfile.TemporaryDirectory() as folder:
            self.start(Path(folder) / "samples.csv")
            self.sample()
            old_record = self.panel.record
            with patch.object(self.panel.recorder, "advance", side_effect=OSError("disk full")):
                self.panel.clear_button.click()
            self.assertIs(self.panel.record, old_record)
            self.assertEqual([len(rows) for rows in self.panel.record.samples], [1, 1])
            self.assertIn("disk full", self.panel.record_status.text())
            self.assertTrue(self.panel.record_button.isEnabled())
            self.assertFalse(self.panel.end_record_button.isEnabled())


if __name__ == "__main__":
    unittest.main()
