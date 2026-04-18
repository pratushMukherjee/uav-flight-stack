"""Tkinter Ground Control Station — stdlib only.

Opens UDP listener on port 14550, decodes MAVLink v2 HEARTBEAT, ATTITUDE, and
STATUSTEXT via `gcs.mav_parser`, and renders:

 - Artificial horizon (Tk Canvas)
 - Altitude tape
 - Text readouts
 - RC override keyboard input (W/S throttle, A/D yaw, arrows pitch/roll)

Run alongside `fcs_sitl.exe`:

    python gcs/gcs.py
    ./build/fcs_sitl.exe flight_plans/hover_30s.json --duration 30
"""

from __future__ import annotations

import math
import os
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mav_parser as mp

try:
    import tkinter as tk
    from tkinter import font as tkfont
    HAS_TK = True
except ImportError:
    HAS_TK = False


UDP_PORT = 14550


class GcsState:
    def __init__(self):
        self.lock = threading.Lock()
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.alt = 0.0
        self.heartbeat_time = 0.0
        self.statustext = ""
        self.rc = [1500] * 8
        self.rc[2] = 1000  # throttle idle
        self.rc_dirty = False

    def apply_attitude(self, payload: bytes):
        a = mp.decode_attitude(payload)
        with self.lock:
            self.roll = a["roll"]
            self.pitch = a["pitch"]
            self.yaw = a["yaw"]

    def apply_heartbeat(self):
        with self.lock:
            self.heartbeat_time = time.time()

    def apply_statustext(self, payload: bytes):
        s = mp.decode_statustext(payload)
        with self.lock:
            self.statustext = f"[{s['severity']}] {s['text']}"


class UdpRxThread(threading.Thread):
    def __init__(self, state: GcsState, port: int = UDP_PORT):
        super().__init__(daemon=True)
        self.state = state
        self.port = port
        self.stop_flag = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", self.port))
        self.sock.settimeout(0.5)
        self.parser = mp.Parser()

    def _on_frame(self, f: mp.Frame):
        if f.msgid == mp.MSG_HEARTBEAT:
            self.state.apply_heartbeat()
        elif f.msgid == mp.MSG_ATTITUDE:
            self.state.apply_attitude(f.payload)
        elif f.msgid == mp.MSG_STATUSTEXT:
            self.state.apply_statustext(f.payload)

    def run(self):
        while not self.stop_flag.is_set():
            try:
                data, _ = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            for b in data:
                self.parser.feed(b, on_frame=self._on_frame)

    def close(self):
        self.stop_flag.set()
        try:
            self.sock.close()
        except OSError:
            pass


class UdpTx:
    def __init__(self, host: str = "127.0.0.1", port: int = UDP_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (host, port)
        self.enc = mp.Encoder(sysid=255, compid=0)

    def send_rc(self, chans):
        buf = self.enc.rc_override(1, 1, chans)
        try:
            self.sock.sendto(buf, self.addr)
        except OSError:
            pass


# ---------- Tk UI --------------------------------------------------------------

class GcsUi:
    W = 640
    H = 480

    def __init__(self, state: GcsState, tx: UdpTx):
        self.state = state
        self.tx = tx
        self.root = tk.Tk()
        self.root.title("uav-flight-stack GCS")
        self.root.geometry(f"{self.W}x{self.H}")

        self.canvas = tk.Canvas(self.root, width=self.W, height=self.H, bg="#0a0f1e")
        self.canvas.pack(fill="both", expand=True)
        self.font = tkfont.Font(family="Consolas", size=10)

        for key in ("w", "s", "a", "d", "Up", "Down", "Left", "Right", "space"):
            self.root.bind(f"<KeyPress-{key}>", self._on_key_press)
            self.root.bind(f"<KeyRelease-{key}>", self._on_key_release)
        self._pressed = set()
        self._schedule_redraw()
        self._schedule_rc_tx()

    def _on_key_press(self, ev):
        self._pressed.add(ev.keysym.lower())

    def _on_key_release(self, ev):
        self._pressed.discard(ev.keysym.lower())
        if ev.keysym.lower() == "space":
            with self.state.lock:
                self.state.rc = [1500] * 8
                self.state.rc[2] = 1500
                self.state.rc_dirty = True

    def _update_rc_from_keys(self):
        delta = 30
        with self.state.lock:
            rc = list(self.state.rc)
            # W/S throttle (channel 2)
            if "w" in self._pressed: rc[2] = min(2000, rc[2] + delta)
            if "s" in self._pressed: rc[2] = max(1000, rc[2] - delta)
            # A/D yaw (channel 3)
            if "a" in self._pressed: rc[3] = max(1000, rc[3] - delta)
            if "d" in self._pressed: rc[3] = min(2000, rc[3] + delta)
            # Up/Down pitch (channel 1)
            if "up" in self._pressed:    rc[1] = min(2000, rc[1] + delta)
            if "down" in self._pressed:  rc[1] = max(1000, rc[1] - delta)
            # Left/Right roll (channel 0)
            if "left" in self._pressed:  rc[0] = max(1000, rc[0] - delta)
            if "right" in self._pressed: rc[0] = min(2000, rc[0] + delta)
            self.state.rc = rc

    def _schedule_rc_tx(self):
        self._update_rc_from_keys()
        with self.state.lock:
            rc = list(self.state.rc)
        self.tx.send_rc(rc)
        self.root.after(100, self._schedule_rc_tx)

    def _schedule_redraw(self):
        self._redraw()
        self.root.after(33, self._schedule_redraw)

    def _redraw(self):
        c = self.canvas
        c.delete("all")
        with self.state.lock:
            roll = self.state.roll
            pitch = self.state.pitch
            yaw = self.state.yaw
            alt = self.state.alt
            hb_t = self.state.heartbeat_time
            status = self.state.statustext
            rc = list(self.state.rc)

        cx, cy = self.W // 2, self.H // 2
        r = 150

        # Sky + ground tilted by -roll, shifted by pitch.
        pitch_px = max(-r, min(r, pitch * 150.0))
        cos_r = math.cos(roll)
        sin_r = math.sin(roll)

        # Draw horizon line + shading as a polygon (approximation).
        half_w = r
        # horizon midpoint offset downward by pitch*...
        def rot(x, y):
            return (cx + x * cos_r + y * sin_r,
                    cy + -x * sin_r + y * cos_r)

        # Sky polygon
        sky_pts = [rot(-half_w, -r),
                   rot( half_w, -r),
                   rot( half_w, pitch_px),
                   rot(-half_w, pitch_px)]
        c.create_polygon(*[coord for pt in sky_pts for coord in pt],
                         fill="#3a6faa", outline="")
        # Ground polygon
        gnd_pts = [rot(-half_w, pitch_px),
                   rot( half_w, pitch_px),
                   rot( half_w,  r),
                   rot(-half_w,  r)]
        c.create_polygon(*[coord for pt in gnd_pts for coord in pt],
                         fill="#8b5a2b", outline="")

        # Horizon line.
        hp1 = rot(-half_w, pitch_px)
        hp2 = rot( half_w, pitch_px)
        c.create_line(hp1[0], hp1[1], hp2[0], hp2[1], fill="white", width=2)

        # Center reticle.
        c.create_line(cx - 20, cy, cx + 20, cy, fill="yellow", width=2)
        c.create_line(cx, cy - 5, cx, cy + 5, fill="yellow", width=2)

        # Altitude tape (right side).
        x_tape = self.W - 70
        for d in range(-5, 6):
            alt_l = round(alt) + d
            y = cy - d * 20
            c.create_text(x_tape, y, text=f"{alt_l:>3d} m", fill="white",
                          font=self.font, anchor="w")

        # Text HUD.
        active = (time.time() - hb_t) < 2.0
        hb_color = "lime" if active else "red"
        c.create_text(10, 10, text=f"HB: {'OK' if active else 'LOST'}",
                      fill=hb_color, font=self.font, anchor="nw")
        c.create_text(10, 30,
                      text=f"Roll  {math.degrees(roll):+6.1f} deg",
                      fill="white", font=self.font, anchor="nw")
        c.create_text(10, 50,
                      text=f"Pitch {math.degrees(pitch):+6.1f} deg",
                      fill="white", font=self.font, anchor="nw")
        c.create_text(10, 70,
                      text=f"Yaw   {math.degrees(yaw):+6.1f} deg",
                      fill="white", font=self.font, anchor="nw")
        c.create_text(10, 90,
                      text=f"RC thr={rc[2]} yaw={rc[3]} pitch={rc[1]} roll={rc[0]}",
                      fill="cyan", font=self.font, anchor="nw")
        c.create_text(10, self.H - 30, text=status, fill="orange",
                      font=self.font, anchor="nw")

    def run(self):
        self.root.mainloop()


def _text_mode(state: GcsState):
    """Fallback when Tkinter is unavailable."""
    print("Tkinter unavailable; text mode active.")
    while True:
        with state.lock:
            r, p, y = math.degrees(state.roll), math.degrees(state.pitch), math.degrees(state.yaw)
            alt = state.alt
            hb = "OK" if (time.time() - state.heartbeat_time) < 2.0 else "LOST"
        print(f"\rHB={hb} roll={r:+6.1f} pitch={p:+6.1f} yaw={y:+6.1f} alt={alt:5.1f}", end="")
        sys.stdout.flush()
        time.sleep(0.1)


def main():
    state = GcsState()
    rx = UdpRxThread(state, UDP_PORT)
    rx.start()
    tx = UdpTx("127.0.0.1", UDP_PORT)

    if HAS_TK:
        try:
            ui = GcsUi(state, tx)
            ui.run()
        except Exception as e:  # pragma: no cover
            print(f"Tk UI failed: {e}; fallback to text mode", file=sys.stderr)
            _text_mode(state)
    else:
        _text_mode(state)
    rx.close()


if __name__ == "__main__":
    main()
