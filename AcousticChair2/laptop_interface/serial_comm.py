"""Serial ownership, reads, and writes stay entirely in the worker thread."""

from queue import Queue, Empty, Full
from threading import Event

from PySide6.QtCore import QThread, Signal
import serial
from serial.tools import list_ports

from .protocol import parse_fsr
from .serial_stream import SerialStreamDecoder


def available_ports() -> list[tuple[str, str]]:
    return [(p.device, f"{p.device} â€” {p.description}") for p in list_ports.comports()]


def command_payload(commands: list[str]) -> bytes:
    """Terminate damaged prior input before status probes or emergency stops.

    The firmware ignores empty lines. The leading newline allows recovery if
    a previous packet's terminator was lost; empty lines are ignored by the firmware.
    """
    recover = "STOP_ALL" in commands
    return (("\n" if recover else "") + "\n".join(commands) + "\n").encode("ascii")


class SerialWorker(QThread):
    sensor = Signal(object)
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
        decoder = SerialStreamDecoder()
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
                        payload = command_payload(commands)
                        if device.write(payload) != len(payload):
                            raise serial.SerialException("Incomplete command write")
                    for kind, item in decoder.feed(device.read(min(device.in_waiting or 1, 4096))):
                        if kind == "sensor":
                            self.sensor.emit(item)
                            continue
                        line = item
                        if not line:
                            continue
                        fields = line.split(",")
                        if len(fields) == 12:
                            try:
                                self.sensor.emit(parse_fsr(line))
                            except ValueError:
                                pass  # Discard malformed telemetry without disrupting control.
                            continue
                        if line.startswith("SENSOR,") or (
                                len(fields) in (4, 12) and fields[0].isdigit()):
                            continue
                        self.message.emit(line[:200])
                # Best effort only; a lost USB link cannot guarantee physical shutdown.
                device.write(command_payload(["STOP_ALL"]))
        except (serial.SerialException, OSError, ValueError) as exc:
            self.problem.emit(f"Serial connection ended: {exc}")
