"""Exercise the actual mixed UART stream without a board or Qt."""

import binascii
import struct
import unittest

from hw.src.fsr_mcu_view import FRAME_MAGIC, FRAME_STRUCT
from laptop_interface.serial_stream import SerialStreamDecoder


def frame(sequence, tick=1234, flags1=5, flags2=3, peak_tick1=None,
          peak_tick2=0, peak_value1=121000, peak_value2=0):
    if peak_tick1 is None:
        peak_tick1 = tick - 500
    packet = FRAME_STRUCT.pack(
        FRAME_MAGIC, 1, sequence,
        tick, 2650, flags1, 123456, 123000, -1, peak_tick1, peak_value1,
        tick + 1, 2048, flags2, 98765, 98000, 12000, peak_tick2, peak_value2,
        0,
    )
    return packet[:-2] + struct.pack("<H", binascii.crc_hqx(packet[:-2], 0xffff))


class SerialStreamTests(unittest.TestCase):
    def test_fragmented_binary_frames_and_ascii_replies(self):
        # The sequence contains both the magic bytes and a newline in its payload.
        first_sequence = 0x000A5AA5
        first = frame(first_sequence)
        second = frame(42)
        stream = b"INFO,3,4000,500,500\r\n" + first + b"OK\n" + second + b"STATE,3,0\n"
        expected = [
            ("message", "INFO,3,4000,500,500"),
            ("sensor", [1, first_sequence, 1234, 2650, 1, 123456, 123000, 0, 1, -1, 734, 121000]),
            ("sensor", [2, first_sequence, 1235, 2048, 1, 98765, 98000, 1, 0, 12000, 0, 0]),
            ("message", "OK"),
            ("sensor", [1, 42, 1234, 2650, 1, 123456, 123000, 0, 1, -1, 734, 121000]),
            ("sensor", [2, 42, 1235, 2048, 1, 98765, 98000, 1, 0, 12000, 0, 0]),
            ("message", "STATE,3,0"),
        ]
        for size in (1, 2, 7, 62, 63, 64, len(stream)):
            with self.subTest(chunk_size=size):
                decoder = SerialStreamDecoder()
                actual = []
                for offset in range(0, len(stream), size):
                    actual.extend(decoder.feed(stream[offset:offset + size]))
                self.assertEqual(actual, expected)

    def test_bad_frame_is_discarded_until_next_valid_frame(self):
        bad = bytearray(frame(1))
        bad[10] ^= 0x40
        stream = bytes(bad) + b"ERR misleading\n" + frame(2) + b"OK\n"
        decoder = SerialStreamDecoder()
        actual = []
        for offset in range(0, len(stream), 5):
            actual.extend(decoder.feed(stream[offset:offset + 5]))
        self.assertGreater(decoder.rejected_frames, 0)
        self.assertEqual([item[1][1] for item in actual if item[0] == "sensor"], [2, 2])
        self.assertEqual([item[1] for item in actual if item[0] == "message"], ["OK"])

    def test_oversized_line_recovers_for_following_data(self):
        decoder = SerialStreamDecoder(line_limit=16)
        self.assertEqual(decoder.feed(b"X" * 30), [])
        self.assertEqual(decoder.feed(b"trailing\nOK\n"), [("message", "OK")])
        decoder = SerialStreamDecoder(line_limit=16)
        self.assertEqual(decoder.feed(b"X" * 30), [])
        actual = []
        for byte in frame(7):
            actual.extend(decoder.feed(bytes((byte,))))
        self.assertEqual([item[1][1] for item in actual if item[0] == "sensor"], [7, 7])


if __name__ == "__main__":
    unittest.main()
