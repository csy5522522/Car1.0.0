import struct
import unittest

from competition.radar import Radar, decode, encode


class ScriptedPort:
    def __init__(self, replies):
        self.replies = replies
        self.pending = bytearray()
        self.writes = []

    @property
    def in_waiting(self):
        return len(self.pending)

    def reset_input_buffer(self):
        self.pending.clear()

    def reset_output_buffer(self):
        pass

    def write(self, raw):
        node, kind, data = decode(raw[:-1])
        self.writes.append((kind, data))
        for category, payload in self.replies.get(kind, []):
            self.pending.extend(encode(node, category, 0, payload))
        return len(raw)

    def read(self, maximum):
        maximum = min(maximum, 11)
        raw = self.pending[:maximum]
        del self.pending[:maximum]
        return raw


class RadarTest(unittest.TestCase):
    def test_documented_frame_vectors_and_bad_crc(self):
        vectors = [(1, 1, 0, b"", "06 4C 52 06 01 01 01 01 01 03 AD F8 00"),
                   (1, 5, 1, b"\x02", "07 4C 52 06 01 05 01 02 01 04 02 95 78 00"),
                   (0, 4, 2, b"", "04 4C 52 06 03 04 02 01 01 03 32 73 00")]
        for node, command, seq, payload, expected in vectors:
            with self.subTest(command=command):
                frame = encode(node, command, seq, payload)
                self.assertEqual(frame, bytes.fromhex(expected))
                self.assertEqual(decode(frame[:-1]), (node, command, payload))
                with self.assertRaises(ValueError):
                    decode(frame[:-2] + bytes([frame[-2] ^ 1]))

    def device(self, grid_sequence=11):
        saved = bytearray(33)
        saved[17] = 1
        closed_scan = [
            (0x82, b"\x07\0"), (0x83, bytes([2, 1, 1, 14, 0])),
            (0x8D, struct.pack("<IBB", grid_sequence, 1, 6)),
            (0x87, struct.pack("<IBBBBhhBBH", 11, 14, 1, 0, 1, 325, 1650, 6, 94, 80)),
            (0x83, bytes([4, 4, 0, 14, 0])),
        ]
        port = ScriptedPort({0x01: [(0x81, struct.pack("<BBBBhhHBH", 1, 35, 6, 1, 150,
                                                     2250, 0, 0, 500)), (0x82, b"\x01\0")],
                             0x13: [(0x8E, bytes(saved)), (0x82, b"\x13\0")],
                             0x07: closed_scan, 0x04: [(0x82, b"\x04\0")]})
        config = {"node": 1, "expected_pose": {"1": [150, 2250, 0]},
                  "field_transform": [-1, 0, 2400, 0, 1, 0], "obstacle_pad_mm": 10}
        return port, Radar(port, config, 1, clock=lambda: 0)

    def test_matched_scan_is_transformed_and_stopped(self):
        port, radar = self.device()
        self.assertEqual(radar.scan(10., lambda: None), [(2075, 1650, 35)])
        self.assertEqual(port.writes[-1], (0x04, b""))

    def test_unmatched_grid_fails_and_stops(self):
        port, radar = self.device(grid_sequence=12)
        with self.assertRaisesRegex(RuntimeError, "不匹配"):
            radar.scan(10., lambda: None)
        self.assertEqual(port.writes[-1], (0x04, b""))


if __name__ == "__main__":
    unittest.main()
