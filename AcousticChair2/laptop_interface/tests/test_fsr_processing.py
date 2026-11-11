"""Parity and integration checks for the UART respiration processing port."""
import ast
from collections import deque
import csv
from pathlib import Path
import unittest
import numpy as np
from scipy import signal
from laptop_interface.fsr_processing import UartRespiration, FsrSample
from laptop_interface.recording import Recorder


class FsrProcessingTests(unittest.TestCase):
    def test_serial_worker_routes_raw_uart_and_control_replies(self):
        import time
        from PySide6.QtWidgets import QApplication
        from laptop_interface.serial_comm import SerialWorker
        app = QApplication.instance() or QApplication([])
        worker = SerialWorker('loop://')
        samples, messages = [], []
        worker.sample.connect(samples.append)
        worker.message.connect(messages.append)
        worker.send(['1,50,2000,1', '2,100,2010,1', 'INFO,3,8000,500,500'])
        worker.start()
        try:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline and (len(samples) < 2 or not messages):
                app.processEvents()
                time.sleep(.005)
            self.assertEqual(len(samples), 2)
            self.assertIsInstance(samples[0], FsrSample)
            self.assertIn('INFO,3,8000,500,500', messages)
        finally:
            worker.stop()
            worker.wait(3000)
            self.assertFalse(worker.isRunning())

    def test_original_script_parity_with_motion_gaps_and_invalid_adc(self):
        source = (Path(__file__).resolve().parents[2] / 'hw/src/fsr_live_respiration.py').read_text()
        nodes = [n for n in ast.parse(source).body
                 if (isinstance(n, ast.Assign) and isinstance(n.value, (ast.Constant, ast.UnaryOp))
                     and all(isinstance(t, ast.Name) for t in n.targets))
                 or (isinstance(n, ast.ClassDef) and n.name in {'RespirationDetector', 'LiveProcessor'})]
        namespace = dict(np=np, signal=signal, deque=deque)
        exec(compile(ast.Module(body=nodes, type_ignores=[]), '<reference>', 'exec'), namespace)
        reference, actual = namespace['LiveProcessor'](), UartRespiration()
        peaks = 0
        for i in range(2400):
            seq = i + int(i >= 1400)
            raw = int(2000 + 100*np.sin(2*np.pi*.2*i*.05) + (600 if 600 <= i < 620 else 0))
            ok = int(i != 1200)
            row = reference.update(seq, i*50, raw, ok)
            sample = actual.process_line(f'{seq},{i*50},{raw},{ok}')
            for value, expected in ((sample.respiration, row[8]), (sample.filtered_adc, row[7]),
                                    (sample.breathing_rate, row[14])):
                if np.isfinite(expected):
                    self.assertEqual(value, expected)
                else:
                    self.assertIsNone(value)
            self.assertEqual(sample.peak_time_s is not None, bool(row[10]))
            self.assertEqual(sample.movement, bool(row[9]))
            if row[10]:
                peaks += 1
                self.assertEqual(sample.peak_time_s, row[11])
                self.assertEqual(sample.peak_value_adc, row[12])
        self.assertGreater(peaks, 5)

    def test_packets_and_recording(self):
        pipeline = UartRespiration()
        for line in ('INFO,3,8000,500,500', '1,50,4096,1', '1,50,2000,2', '1,50,2000'):
            with self.assertRaises(ValueError):
                pipeline.process_line(line)
        sample = pipeline.process_line('1,50,2000,1')
        self.assertIsInstance(sample, FsrSample)
        self.assertIsNone(sample.heart_rate)
        recorder = Recorder()
        try:
            recorder.active = True
            recorder.append(sample, 'serial')
            recorder.file.seek(0)
            row = next(csv.DictReader(recorder.file))
            self.assertNotIn(None, row)
            self.assertEqual(row['fsr_raw_adc'], '2000')
            self.assertEqual(row['fsr_sequence'], '1')
        finally:
            recorder.close()

    def test_panel_marks_and_reset(self):
        from PySide6.QtWidgets import QApplication
        from laptop_interface.sensor_plot import SensorPanel
        app = QApplication.instance() or QApplication([])
        panel = SensorPanel()
        pipeline = UartRespiration()
        try:
            for i in range(600):
                raw = int(2000 + 100*np.sin(2*np.pi*.2*i*.05))
                panel.receive(pipeline.process_line(f'{i},{i*50},{raw},1'))
            panel.render()
            self.assertGreater(len(panel.peaks), 2)
            self.assertIn('12.', panel.values['breathing_rate'][0].text())
            self.assertIn('—', panel.values['heart_rate'][0].text())
            panel.reset()
            self.assertFalse(panel.peaks)
            self.assertFalse(panel.history)
        finally:
            panel.shutdown()
            app.processEvents()
