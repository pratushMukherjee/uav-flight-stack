"""Unit tests for gcs.mav_parser — run via ctest.

Kept pure-stdlib (unittest). Exercised: CRC-X.25 vector, encoder/decoder
round-trip for HEARTBEAT, ATTITUDE, RC_CHANNELS_OVERRIDE, STATUSTEXT, and
parser error paths (bad CRC, mid-stream junk resync, signed frame skip).
"""

from __future__ import annotations

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mav_parser as mp  # noqa: E402


class TestCrc(unittest.TestCase):
    def test_known_vector(self):
        # Same vector as the C++ side: MAVLink-style CRC of "123456789" without final XOR = 0x6F91.
        self.assertEqual(mp.crc_x25(b"123456789"), 0x6F91)

    def test_accumulate_matches_batch(self):
        data = b"hello uav"
        crc = 0xFFFF
        for b in data:
            crc = mp.crc_x25_accumulate(crc, b)
        self.assertEqual(crc, mp.crc_x25(data))


class TestRoundtrip(unittest.TestCase):
    def _roundtrip(self, buf, expected_msgid):
        p = mp.Parser()
        got = []
        for b in buf:
            p.feed(b, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0].msgid, expected_msgid)
        return got[0]

    def test_heartbeat(self):
        enc = mp.Encoder(sysid=5, compid=10)
        buf = enc.heartbeat()
        f = self._roundtrip(buf, mp.MSG_HEARTBEAT)
        self.assertEqual(f.sysid, 5)
        self.assertEqual(f.compid, 10)
        hb = mp.decode_heartbeat(f.payload)
        self.assertEqual(hb["type"], 2)
        self.assertEqual(hb["mavlink_version"], 3)

    def test_attitude(self):
        enc = mp.Encoder()
        buf = enc.attitude(12345, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03)
        f = self._roundtrip(buf, mp.MSG_ATTITUDE)
        att = mp.decode_attitude(f.payload)
        self.assertAlmostEqual(att["roll"], 0.1, places=5)
        self.assertAlmostEqual(att["pitch"], 0.2, places=5)
        self.assertAlmostEqual(att["yaw"], 0.3, places=5)

    def test_rc_override(self):
        enc = mp.Encoder()
        ch = [1500, 1400, 1300, 1200, 1100, 1000, 1900, 1800]
        buf = enc.rc_override(1, 2, ch)
        f = self._roundtrip(buf, mp.MSG_RC_CHANNELS_OVERRIDE)
        # Read back channels.
        pad = f.payload + b"\x00" * max(0, 18 - len(f.payload))
        got = list(struct.unpack("<8H", pad[:16]))
        self.assertEqual(got, ch)

    def test_statustext(self):
        enc = mp.Encoder()
        buf = enc.statustext(6, "uav up")
        f = self._roundtrip(buf, mp.MSG_STATUSTEXT)
        st = mp.decode_statustext(f.payload)
        self.assertEqual(st["severity"], 6)
        self.assertEqual(st["text"], "uav up")


class TestErrorPaths(unittest.TestCase):
    def test_bad_crc_rejected(self):
        enc = mp.Encoder()
        buf = bytearray(enc.heartbeat())
        buf[10] ^= 0xFF
        p = mp.Parser()
        got = []
        for b in buf:
            p.feed(b, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 0)
        self.assertGreaterEqual(p.bad, 1)

    def test_resync_after_junk(self):
        junk = bytes([0, 1, 2, 3, 0xFF, 0xAA])
        enc = mp.Encoder()
        buf = enc.heartbeat()
        p = mp.Parser()
        got = []
        for b in junk + buf:
            p.feed(b, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 1)

    def test_two_frames_back_to_back(self):
        enc = mp.Encoder()
        a = enc.heartbeat()
        b = enc.attitude(1, 0.0, 0.0, 0.0)
        p = mp.Parser()
        got = []
        for byte in a + b:
            p.feed(byte, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 2)
        self.assertEqual(got[0].msgid, mp.MSG_HEARTBEAT)
        self.assertEqual(got[1].msgid, mp.MSG_ATTITUDE)

    def test_signed_frame_consumed(self):
        # Emit a heartbeat, flip signed bit, recompute CRC, append 13 signature bytes.
        enc = mp.Encoder()
        buf = bytearray(enc.heartbeat())
        buf[2] = 0x01  # incompat
        payload_len = buf[1]
        crc = mp.crc_x25_with_extra(bytes(buf[1:1 + 9 + payload_len]),
                                    mp.CRC_EXTRA[mp.MSG_HEARTBEAT])
        buf[10 + payload_len] = crc & 0xFF
        buf[11 + payload_len] = (crc >> 8) & 0xFF
        buf.extend(bytes(range(13)))
        p = mp.Parser()
        got = []
        for b in buf:
            p.feed(b, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 1)
        self.assertTrue(got[0].signed_frame)


class TestParserInternals(unittest.TestCase):
    def test_reset_clears_state(self):
        p = mp.Parser()
        p.feed(mp.STX_V2)
        p.feed(5)  # len
        p.reset()
        # After reset, random non-STX byte should stay idle.
        p.feed(0x00)
        self.assertEqual(p._state, "idle")

    def test_truncated_frame_no_callback(self):
        enc = mp.Encoder()
        buf = enc.heartbeat()[:-4]
        p = mp.Parser()
        got = []
        for b in buf:
            p.feed(b, on_frame=lambda f: got.append(f))
        self.assertEqual(len(got), 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
