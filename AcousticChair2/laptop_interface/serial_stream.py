"""Separate binary FSR frames and newline-delimited control replies."""

from hw.src.fsr_mcu_view import FRAME_MAGIC, FRAME_STRUCT, FrameDecoder


class SerialStreamDecoder:
    """Decode complete frames and ASCII replies from the same serial stream.

    The MCU sends a complete binary frame or a complete reply at a time, but a
    serial read may split either at any byte. After a damaged frame, discard
    bytes until the next valid frame instead of treating its payload as text.
    """

    def __init__(self, line_limit=1024):
        self.line_limit = line_limit
        self.pending = bytearray()
        self.discard_line = False
        self.resynchronizing = False
        self.rejected_frames = 0

    def _retain_possible_header(self):
        if self.pending.endswith(FRAME_MAGIC[:1]):
            self.pending[:] = FRAME_MAGIC[:1]
        else:
            self.pending.clear()

    def feed(self, chunk):
        """Return ordered ``('sensor', row)`` and ``('message', line)`` items."""
        self.pending.extend(chunk)
        result = []
        while self.pending:
            header = self.pending.find(FRAME_MAGIC)
            if self.resynchronizing:
                if header < 0:
                    self._retain_possible_header()
                    break
                if header:
                    del self.pending[:header]
                # Wait for a whole candidate before checking its CRC.
                if len(self.pending) < FRAME_STRUCT.size:
                    break
                decoder = FrameDecoder()
                rows = decoder.feed(self.pending[:FRAME_STRUCT.size])
                if len(rows) != 2:
                    self.rejected_frames += 1
                    del self.pending[0]
                    continue
                del self.pending[:FRAME_STRUCT.size]
                self.resynchronizing = False
                result.extend(("sensor", row) for row in rows)
                continue

            newline = self.pending.find(b"\n")
            if self.discard_line:
                if header >= 0 and (newline < 0 or header < newline):
                    del self.pending[:header]
                    self.discard_line = False
                elif newline >= 0:
                    del self.pending[:newline + 1]
                    self.discard_line = False
                else:
                    self._retain_possible_header()
                    break
                continue

            if header == 0:
                if len(self.pending) < FRAME_STRUCT.size:
                    break
                decoder = FrameDecoder()
                rows = decoder.feed(self.pending[:FRAME_STRUCT.size])
                if len(rows) != 2:
                    self.rejected_frames += 1
                    del self.pending[0]
                    self.resynchronizing = True
                    continue
                del self.pending[:FRAME_STRUCT.size]
                result.extend(("sensor", row) for row in rows)
                continue

            if newline >= 0 and (header < 0 or newline < header):
                raw_line = bytes(self.pending[:newline]).rstrip(b"\r")
                del self.pending[:newline + 1]
                if len(raw_line) <= self.line_limit and all(
                        byte == 9 or 32 <= byte <= 126 for byte in raw_line):
                    result.append(("message", raw_line.decode("ascii")))
                continue
            if header > 0:
                # A binary frame cannot occur inside a complete ASCII reply.
                del self.pending[:header]
                continue
            if len(self.pending) > self.line_limit:
                self.discard_line = True
                self._retain_possible_header()
            break
        return result
