"""Run directly or with python -m laptop_interface.main."""

import argparse
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from PySide6.QtWidgets import QApplication
from laptop_interface.gui import MainWindow


def main():
    parser = argparse.ArgumentParser(description="Acoustic chair desktop interface")
    parser.add_argument("--frequency-min", type=int, default=20)
    parser.add_argument("--frequency-max", type=int, default=250)
    parser.add_argument("--simulate", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.frequency_min < args.frequency_max <= 100000:
        parser.error("Frequency limits must satisfy 1 <= min < max <= 100000 Hz")
    app = QApplication(sys.argv[:1])
    app.setApplicationName("Acoustic Chair")
    window = MainWindow(args.frequency_min, args.frequency_max)
    window.show()
    if args.simulate:
        window.simulation.setChecked(True)
        window.toggle_connection()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
