"""MAVLink v2 subset parser — pure Python stdlib.

Implements the same byte-FSM decoder and CRC-16/X.25 that the C++ parser uses,
plus encoders for HEARTBEAT, ATTITUDE, RC_CHANNELS_OVERRIDE, and STATUSTEXT.

No external dependencies (no pymavlink).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Callable, List, Optional


STX_V2 = 0xFD
INCOMPAT_FLAG_SIGNED = 0x01

MSG_HEARTBEAT = 0
MSG_ATTITUDE = 30
MSG_GLOBAL_POSITION_INT = 33
MSG_RC_CHANNELS_OVERRIDE = 70
MSG_COMMAND_LONG = 76
MSG_STATUSTEXT = 253

CRC_EXTRA = {
    MSG_HEARTBEAT: 50,
    MSG_ATTITUDE: 39,
    MSG_GLOBAL_POSITION_INT: 104,
    MSG_RC_CHANNELS_OVERRIDE: 124,
    MSG_COMMAND_LONG: 152,
    MSG_STATUSTEXT: 83,
}


def crc_x25_accumulate(crc: int, b: int) -> int:
    tmp = b ^ (crc & 0xFF)
    tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def crc_x25(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc = crc_x25_accumulate(crc, b)
    return crc


def crc_x25_with_extra(data: bytes, extra: int) -> int:
    return crc_x25_accumulate(crc_x25(data), extra)


@dataclass
class Frame:
    seq: int = 0
    sysid: int = 0
    compid: int = 0
    msgid: int = 0
    incompat_flags: int = 0
    compat_flags: int = 0
    signed_frame: bool = False
    payload: bytes = b""


class Parser:
    """Byte-driven MAVLink v2 parser. Matches the C++ implementation semantics."""

    _STATES = ("idle", "len", "incompat", "compat", "seq", "sysid", "compid",
               "msgid0", "msgid1", "msgid2", "payload", "crc_lo", "crc_hi", "sig")

    def __init__(self):
        self._state = "idle"
        self._cur = Frame()
        self._len = 0
        self._pay = bytearray()
        self._crc_lo = 0
        self._sig_idx = 0
        self.ok = 0
        self.bad = 0

    def reset(self) -> None:
        self._state = "idle"
        self._cur = Frame()
        self._len = 0
        self._pay = bytearray()
        self._crc_lo = 0
        self._sig_idx = 0

    def _abort(self) -> None:
        self.bad += 1
        self.reset()

    def feed(self, b: int, on_frame: Optional[Callable[[Frame], None]] = None) -> Optional[Frame]:
        st = self._state
        if st == "idle":
            if b == STX_V2:
                self._cur = Frame()
                self._pay = bytearray()
                self._state = "len"
        elif st == "len":
            self._len = b
            self._state = "incompat"
        elif st == "incompat":
            self._cur.incompat_flags = b
            self._cur.signed_frame = bool(b & INCOMPAT_FLAG_SIGNED)
            self._state = "compat"
        elif st == "compat":
            self._cur.compat_flags = b
            self._state = "seq"
        elif st == "seq":
            self._cur.seq = b
            self._state = "sysid"
        elif st == "sysid":
            self._cur.sysid = b
            self._state = "compid"
        elif st == "compid":
            self._cur.compid = b
            self._state = "msgid0"
        elif st == "msgid0":
            self._cur.msgid = b
            self._state = "msgid1"
        elif st == "msgid1":
            self._cur.msgid |= (b << 8)
            self._state = "msgid2"
        elif st == "msgid2":
            self._cur.msgid |= (b << 16)
            self._state = "payload" if self._len > 0 else "crc_lo"
        elif st == "payload":
            self._pay.append(b)
            if len(self._pay) >= self._len:
                self._state = "crc_lo"
        elif st == "crc_lo":
            self._crc_lo = b
            self._state = "crc_hi"
        elif st == "crc_hi":
            rx_crc = self._crc_lo | (b << 8)
            self._cur.payload = bytes(self._pay)
            buf = bytes([self._len, self._cur.incompat_flags, self._cur.compat_flags,
                         self._cur.seq, self._cur.sysid, self._cur.compid,
                         self._cur.msgid & 0xFF, (self._cur.msgid >> 8) & 0xFF,
                         (self._cur.msgid >> 16) & 0xFF]) + self._cur.payload
            extra = CRC_EXTRA.get(self._cur.msgid, 0)
            calc = crc_x25_with_extra(buf, extra)
            if calc != rx_crc:
                self._abort()
                return None
            if self._cur.signed_frame:
                self._sig_idx = 0
                self._state = "sig"
                return None
            return self._emit(on_frame)
        elif st == "sig":
            self._sig_idx += 1
            if self._sig_idx >= 13:
                return self._emit(on_frame)
        else:
            # Shouldn't happen
            self._abort()
        return None

    def _emit(self, on_frame) -> Frame:
        self.ok += 1
        f = self._cur
        self._state = "idle"
        if on_frame is not None:
            on_frame(f)
        return f


# ---------- Encoders -----------------------------------------------------------

class Encoder:
    def __init__(self, sysid: int = 1, compid: int = 1):
        self.sysid = sysid
        self.compid = compid
        self.seq = 0

    def _encode(self, msgid: int, payload: bytes) -> bytes:
        # Trim trailing zeros (MAVLink v2 behavior).
        while len(payload) and payload[-1] == 0:
            payload = payload[:-1]
        body = struct.pack(
            "<BBBBBBBBB",
            len(payload), 0, 0, self.seq & 0xFF, self.sysid, self.compid,
            msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF,
        ) + payload
        self.seq = (self.seq + 1) & 0xFF
        crc = crc_x25_with_extra(body, CRC_EXTRA.get(msgid, 0))
        return bytes([STX_V2]) + body + struct.pack("<H", crc)

    def heartbeat(self) -> bytes:
        pl = struct.pack("<IBBBBB", 0, 2, 3, 0, 4, 3)
        return self._encode(MSG_HEARTBEAT, pl)

    def attitude(self, time_boot_ms: int, roll: float, pitch: float, yaw: float,
                 rollspeed: float = 0.0, pitchspeed: float = 0.0, yawspeed: float = 0.0) -> bytes:
        pl = struct.pack("<Iffffff", time_boot_ms & 0xFFFFFFFF,
                         roll, pitch, yaw, rollspeed, pitchspeed, yawspeed)
        return self._encode(MSG_ATTITUDE, pl)

    def rc_override(self, target_system: int, target_component: int,
                    chans: List[int]) -> bytes:
        chans = list(chans) + [0] * max(0, 8 - len(chans))
        chans = chans[:8]
        pl = struct.pack("<8H", *chans) + bytes([target_system & 0xFF, target_component & 0xFF])
        return self._encode(MSG_RC_CHANNELS_OVERRIDE, pl)

    def statustext(self, severity: int, text: str) -> bytes:
        b = text.encode("utf-8")[:50].ljust(50, b"\x00")
        pl = bytes([severity & 0xFF]) + b
        return self._encode(MSG_STATUSTEXT, pl)


# ---------- Decoders -----------------------------------------------------------

def decode_attitude(payload: bytes):
    # Pad to 28 bytes if trimmed (MAVLink v2 may trim trailing zeros).
    pad = payload + b"\x00" * max(0, 28 - len(payload))
    t, r, p, y, rs, ps, ys = struct.unpack("<Iffffff", pad[:28])
    return {
        "time_boot_ms": t, "roll": r, "pitch": p, "yaw": y,
        "rollspeed": rs, "pitchspeed": ps, "yawspeed": ys,
    }


def decode_heartbeat(payload: bytes):
    pad = payload + b"\x00" * max(0, 9 - len(payload))
    custom_mode, type_, autopilot, base_mode, system_status, mavlink_version = \
        struct.unpack("<IBBBBB", pad[:9])
    return {
        "custom_mode": custom_mode, "type": type_, "autopilot": autopilot,
        "base_mode": base_mode, "system_status": system_status,
        "mavlink_version": mavlink_version,
    }


def decode_statustext(payload: bytes):
    sev = payload[0] if len(payload) > 0 else 0
    text = payload[1:].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
    return {"severity": sev, "text": text}
