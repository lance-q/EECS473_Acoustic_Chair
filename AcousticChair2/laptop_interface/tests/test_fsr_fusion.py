"""Hardware-independent dual-FSR protocol and reference parity checks."""
import ast
from pathlib import Path
import unittest

import numpy as np
from laptop_interface.fsr_fusion import Fusion, Recording
from laptop_interface.protocol import parse_dual_fsr


class Writer:
    def __init__(self):
        self.rows = []

    def writerow(self, row):
        self.rows.append(row)


class DualFsrTests(unittest.TestCase):
    def test_packet_validation(self):
        self.assertEqual(parse_dual_fsr("1,0,100,2000,1,2000000,2000000,0,1,-1,0,2000000")[0], 1)
        for line in ("1,2", "3,0,100,2000,1,0,0,0,0,-1,0,0",
                     "1,0,100,5000,1,0,0,0,0,-1,0,0",
                     "1,0,100,2000,1,0,0,2,0,-1,0,0"):
            with self.assertRaises(ValueError):
                parse_dual_fsr(line)

    def test_pair_once_and_preserve_single(self):
        fusion = Fusion()
        fusion.add(1, 1.0)
        fusion.add(2, 1.3)
        fusion.add(1, 3.0)
        self.assertEqual(fusion.advance(2), [])
        self.assertEqual(fusion.advance(5), [(1.0, "1+2", 1.0, 1.3),
                                           (3.0, "1", 3.0, None)])
        self.assertEqual(fusion.advance(10), [])

    def test_matches_standalone_with_motion_gaps_and_restart(self):
        # Execute the reference classes without opening serial or a GUI.
        source = Path(__file__).resolve().parents[2] / "hw/src/fsr_mcu_view.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        selected = [node for node in tree.body if
                    isinstance(node, (ast.Import, ast.ImportFrom)) and
                    ((isinstance(node, ast.ImportFrom) and node.module == "collections") or
                     (isinstance(node, ast.Import) and node.names[0].name == "numpy")) or
                    isinstance(node, ast.ClassDef) or
                    isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in
                        {"MATCH_WINDOW_S", "DETECTOR_LOOKAHEAD_S", "FUSION_DELAY_S",
                         "RATE_WINDOW_S", "RATE_MIN_OBSERVATION_S"} for t in node.targets)]
        namespace = {}
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(source), "exec"), namespace)
        actual = Recording(Writer(), Writer())
        reference = namespace["Recording"](Writer(), Writer())
        for seq in list(range(850)) + list(range(60)):
            if seq == 440:
                continue
            for ch in (1, 2):
                tick = seq * 50 + ch - 1
                peak = int(seq % 100 == (10 if ch == 1 else 14))
                move = int(400 <= seq < 420)
                row = (ch, seq, tick, 2000, 1, 2000000, 2000000,
                       move, peak, -1, max(0, tick - 500), 2000000)
                for record in (actual, reference):
                    record.ingest(row)
                    record.advance()
        self.assertEqual(actual.events, reference.events)
        np.testing.assert_allclose(actual.rates, reference.rates, equal_nan=True)
        self.assertTrue(any(np.isfinite(r[2]) for r in actual.rates))


if __name__ == "__main__":
    unittest.main()
