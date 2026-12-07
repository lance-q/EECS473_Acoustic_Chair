"""Test the preset respiration loop alongside the FSR plots and breathing rates."""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from PySide6.QtCore import QCoreApplication, QEvent
from PySide6.QtWidgets import QApplication

from laptop_interface.gui import MainWindow


class RespirationTestWindow(MainWindow):
    def __init__(self):
        super().__init__(show_raw=True)
        self.setWindowTitle("Acoustic Chair · Respiration Loop Test")
        self.pages.setCurrentWidget(self.respiration)
        for frequency, amplitude, duration in self.respiration_fields:
            frequency.setValue(50)
            amplitude.setValue(20)
            duration.setValue(2000)

        # Keep command feedback visible while the respiration tab is selected.
        layout = self.centralWidget().widget().layout()
        layout.insertWidget(layout.indexOf(self.pages) + 1, self.command_status)
        # The test only needs the loop; removing the manual tab also makes the
        # controls compact enough to leave more room for the plots.
        self.pages.removeTab(self.pages.indexOf(self.controls))
        self.pages.removeTab(self.pages.indexOf(self.closed_loop))


def main():
    app = QApplication(sys.argv[:1])
    app.setApplicationName("Acoustic Chair Respiration Test")
    window = RespirationTestWindow()
    app.aboutToQuit.connect(window.shutdown)
    window.show()
    try:
        return app.exec()
    finally:
        window.shutdown()
        window.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


if __name__ == "__main__":
    sys.exit(main())
