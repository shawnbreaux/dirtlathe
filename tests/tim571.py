"""A stand-in for a SICK TiM571: a TCP server that answers and sends scans as SICK's telegram listing lays them out.

It is made from the same descriptions as the program it tests (`dirtlathe/runtime/sicklidar.py`), so it cannot show
that either of them is right about a real one."""
import contextlib
import math
import socket
import threading
import time

BEAMS, STEP = 811, 3333                                          # 270 degrees, in steps of a third of one


def telegram(mm, counter=1, clock_us=0, status="0 0", start="FFF92230", step=f"{STEP:X}", encoder="0", scale="3F800000",
             rssi=False) -> bytes:
    """One scan, between STX and ETX."""
    clock = f"{clock_us % 2**32:X}"
    more = f" 1 RSSI1 3F800000 00000000 {start} {step} {len(mm):X} " + " ".join(["FE"] * len(mm)) if rssi else " 0"
    text = (f"sSN LMDscandata 1 1 E8AAA2 {status} {counter % 65536:X} {counter % 65536:X} {clock} {clock} 0 0 1 0 0 "
            f"5DC A2 {encoder} 1 DIST1 {scale} 00000000 {start} {step} {len(mm):X} " + " ".join(f"{d:X}" for d in mm)
            + more + " 0 1 5 HULLO 0 0")
    return b"\x02" + text.encode("ascii") + b"\x03"


class Tim571(threading.Thread):
    """The scanner. `things` are what it sees: (degrees clockwise from ahead, metres, width in metres); a list, or a
    function that gives one. `mode` is what is wrong with it: "" (nothing), "silent", "stuck", "fault", "dazzled",
    "narrower" (somebody has set it to look over less)."""

    def __init__(self, things=(), port: int = 0):
        """Start serving on a port of 127.0.0.1."""
        super().__init__(daemon=True)
        self.things, self.mode, self.running, self.heard, self.name = things, "", True, [], "TiM571"
        self.back = 0                                            # mm: walls all round; 0: open ground
        self.held = 0.0                                          # seconds by which its scans come late
        self.server = socket.create_server(("127.0.0.1", port))
        self.server.settimeout(0.05)
        self.port = self.server.getsockname()[1]
        self.start()

    def look(self) -> list[int]:
        """Millimetres, beam by beam."""
        mm = [self.back] * BEAMS
        for way, metres, width in (self.things() if callable(self.things) else self.things):
            half = math.degrees(math.atan2(width / 2, metres))
            for i in range(BEAMS):
                off = (90.0 + 45.0 - i * STEP / 1e4 - way + 180.0) % 360.0 - 180.0
                if abs(off) <= half and (not mm[i] or metres * 1000 < mm[i]):
                    mm[i] = round(metres * 1000)
        if self.mode == "dazzled":
            mm[100:200] = [1] * 100
        if self.mode == "narrower":
            del mm[-200:]
        return mm

    def run(self):
        """One client at a time."""
        n = clock = 0
        while self.running:
            try:
                sock, _ = self.server.accept()
            except (TimeoutError, OSError):
                continue
            with sock, contextlib.suppress(OSError):
                sock.settimeout(1.0 / 15)
                sending = False
                while self.running:
                    try:
                        got = sock.recv(1000)
                        if not got:
                            break
                        for t in got.split(b"\x03")[:-1]:
                            self.heard.append(t.strip(b"\x02").decode())
                            if t.endswith(b"sRI0"):
                                sock.sendall(b"\x02sRA 0 6 " + self.name.encode() + b" E V2.50\x03")
                            elif b"LMDscandata" in t:
                                sending = t.endswith(b"1")
                                sock.sendall(b"\x02sEA LMDscandata " + t[-1:] + b"\x03")
                        continue
                    except TimeoutError:
                        pass
                    if sending and self.mode != "silent":
                        n += self.mode != "stuck"
                        clock = max(clock + 1000, int((time.monotonic() - self.held) * 1e6))
                        sock.sendall(telegram(self.look(), n, clock, "0 1" if self.mode == "fault" else "0 0"))

    def end(self):
        """Stop, and hang up."""
        self.running = False
        self.join(5)
        self.server.close()
