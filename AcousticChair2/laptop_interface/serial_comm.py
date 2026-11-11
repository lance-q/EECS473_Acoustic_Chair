"""Serial ownership, reads, and writes stay entirely in the worker thread."""

from queue import Queue, Empty, Full
from threading import Event

from PySide6.QtCore import QThread, Signal
import serial
from serial.tools import list_ports

from .protocol import LineDecoder, parse_sensor
from .pcm_stream import AudioRequest, PcmSender


def available_ports() -> list[tuple[str, str]]:
    return [(p.device, f"{p.device} — {p.description}") for p in list_ports.comports()]


def command_payload(commands: list[str]) -> bytes:
    """Terminate damaged prior input before status probes or emergency stops.

    The firmware ignores empty lines. The leading newline allows recovery if
    a previous packet's terminator was lost; it never retransmits PCM samples.
    """
    recover = any(command == "STOP_ALL" or command.startswith(("PCM_STOP,", "PCM_STATUS,"))
                  for command in commands)
    return (("\n" if recover else "") + "\n".join(commands) + "\n").encode("ascii")


class SerialWorker(QThread):
    sample = Signal(object)
    connected = Signal()
    problem = Signal(str)
    message = Signal(str)
    audio_state = Signal(str, bool, int)

    def __init__(self, port: str, baudrate: int = 115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate
        self.commands = Queue(maxsize=128)
        self.stopping = Event()
        self.audio_stopping = Event()

    def send(self, commands: list[str]) -> bool:
        if "STOP_ALL" in commands:
            self.audio_stopping.set()
        try:
            self.commands.put_nowait(commands)
            return True
        except Full:
            self.problem.emit("Command queue full; reconnect before continuing.")
            self.stop()
            return False

    def play_audio(self, request: AudioRequest) -> bool:
        """Queue immutable prepared PCM; serial access remains in run()."""
        try:
            self.commands.put_nowait(request)
            return True
        except Full:
            self.audio_state.emit("Command queue full; debug playback not started", False, request.channel)
            return False

    def stop_audio(self):
        self.audio_stopping.set()

    def stop(self):
        self.stopping.set()

    def run(self):
        decoder = LineDecoder()
        audio = PcmSender(self.audio_state.emit)
        try:
            with serial.serial_for_url(self.port, baudrate=self.baudrate,
                                       timeout=0.01, write_timeout=0.25) as device:
                self.connected.emit()
                while not self.stopping.is_set():
                    try:
                        commands = self.commands.get_nowait()
                    except Empty:
                        commands = []
                    if isinstance(commands, AudioRequest):
                        try:
                            audio.begin(commands)
                        except ValueError as exc:
                            self.audio_state.emit(str(exc), audio.request is not None, commands.channel)
                        commands = []
                    if self.audio_stopping.is_set():
                        self.audio_stopping.clear()
                        audio.stop()
                    commands = list(commands) + audio.next_commands()
                    if commands:
                        payload = command_payload(commands)
                        if device.write(payload) != len(payload):
                            raise serial.SerialException("Incomplete command write")
                    for line in decoder.feed(device.read(min(device.in_waiting or 1, 4096))):
                        if not line:
                            continue
                        audio.feed(line)
                        if line.startswith("PCM_") and not line.startswith("PCM_INFO,"):
                            continue
                        if not (line.startswith("SENSOR,") or
                                (len(line.split(",")) == 4 and line.split(",", 1)[0].isdigit())):
                            self.message.emit(line[:200])
                            continue
                        try:
                            self.sample.emit(parse_sensor(line))
                        except ValueError:
                            self.message.emit("Ignored malformed sensor message")
                # Best effort only; a lost USB link cannot guarantee physical shutdown.
                device.write(command_payload(["STOP_ALL"]))
        except (serial.SerialException, OSError, ValueError) as exc:
            self.problem.emit(f"Serial connection ended: {exc}")
        finally:
            if audio.request is not None:
                self.audio_state.emit("Debug PCM disconnected", False, audio.request.channel)
