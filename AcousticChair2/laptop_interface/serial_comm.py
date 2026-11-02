"""Serial ownership, reads, and writes stay entirely in the worker thread."""

from queue import Queue, Empty, Full
from threading import Event

from PySide6.QtCore import QThread, Signal
import serial
from serial.tools import list_ports

from .protocol import LineDecoder, parse_sensor


def available_ports() -> list[tuple[str, str]]:
    return [(p.device, f"{p.device} — {p.description}") for p in list_ports.comports()]


class SerialWorker(QThread):
    sample = Signal(object)
    connected = Signal()
    problem = Signal(str)
    message = Signal(str)

    def __init__(self, port: str, baudrate: int = 115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate
        self.commands = Queue(maxsize=128)
        self.stopping = Event()

    def send(self, commands: list[str]) -> bool:
        try:
            self.commands.put_nowait(commands)
            return True
        except Full:
            self.problem.emit("Command queue full; reconnect before continuing.")
            self.stop()
            return False

    def stop(self):
        self.stopping.set()

    def run(self):
        decoder = LineDecoder()
        try:
            with serial.serial_for_url(self.port, baudrate=self.baudrate,
                                       timeout=0.01, write_timeout=0.25) as device:
                self.connected.emit()
                while not self.stopping.is_set():
                    try:
                        commands = self.commands.get_nowait()
                    except Empty:
                        commands = []
                    if commands:
                        payload = ("\n".join(commands) + "\n").encode("ascii")
                        if device.write(payload) != len(payload):
                            raise serial.SerialException("Incomplete command write")
                    for line in decoder.feed(device.read(min(device.in_waiting or 1, 4096))):
                        if not line:
                            continue
                        if not line.startswith("SENSOR,"):
                            self.message.emit(line[:200])
                            continue
                        try:
                            self.sample.emit(parse_sensor(line))
                        except ValueError:
                            self.message.emit("Ignored malformed sensor message")
                # Best effort only; a lost USB link cannot guarantee physical shutdown.
                device.write(b"STOP_ALL\n")
        except (serial.SerialException, OSError, ValueError) as exc:
            self.problem.emit(f"Serial connection ended: {exc}")
