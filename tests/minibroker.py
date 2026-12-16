"""A very small MQTT 3.1.1 broker for tests, so that the safety tests never skip for want of Mosquitto.

It does what dirtlathe's runtime uses and nothing more: QoS 0 and 1, retained messages, last wills, the `+` and `#`
wildcards and clean sessions. No TLS, no passwords, no persistence: **never use it on a site**. Where Mosquitto is
installed (as in CI) the tests use Mosquitto; see `mqtt_broker` in conftest.py.

`pause()` is what a real broker cannot do for a test: it holds every message back, as a stalled radio link does,
and `resume()` lets them all through at once.
"""
from __future__ import annotations

import contextlib
import socket
import struct
import threading

CONNECT, CONNACK, PUBLISH, PUBACK, SUBSCRIBE, SUBACK, PINGREQ, PINGRESP, DISCONNECT = 1, 2, 3, 4, 8, 9, 12, 13, 14


def matches(pattern: str, topic: str) -> bool:
    """Whether a subscription pattern covers a topic."""
    p, t = pattern.split("/"), topic.split("/")
    for i, part in enumerate(p):
        if part == "#":
            return True
        if i >= len(t) or part not in ("+", t[i]):
            return False
    return len(p) == len(t)


def packet(kind: int, flags: int, body: bytes) -> bytes:
    """One MQTT packet: the fixed header with its variable-length size, then the body."""
    out, n = bytearray([kind << 4 | flags]), len(body)
    while True:
        n, digit = divmod(n, 128)
        out.append(digit | (0x80 if n else 0))
        if not n:
            return bytes(out) + body


def text(b: bytes, at: int) -> tuple[bytes, int]:
    """A length-prefixed field of a packet and the position after it."""
    n = struct.unpack_from("!H", b, at)[0]
    return b[at + 2:at + 2 + n], at + 2 + n


class _Client:
    """One connected client: its socket, subscriptions and last will."""

    def __init__(self, sock: socket.socket):
        """A client that has connected at TCP level and not yet said CONNECT."""
        self.sock, self.lock = sock, threading.Lock()
        self.subs: list[str] = []
        self.will: tuple[str, bytes, bool] | None = None
        self.mid = 0

    def send(self, data: bytes) -> None:
        """Write to the client; one that has gone is dealt with by its reader."""
        with contextlib.suppress(OSError), self.lock:
            self.sock.sendall(data)

    def publish(self, topic: str, payload: bytes, retain: bool) -> None:
        """Deliver a message at QoS 1 (the acknowledgement is read and ignored)."""
        self.mid = self.mid % 65535 + 1
        t = topic.encode()
        self.send(packet(PUBLISH, 2 | retain, struct.pack("!H", len(t)) + t + struct.pack("!H", self.mid) + payload))


class MiniBroker:
    """The broker: `with MiniBroker() as b: ... b.address`."""

    def __init__(self, port: int = 0):
        """Listen on a port of this computer only (a free one by default)."""
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", port))
        self.server.listen(50)
        self.address = f"127.0.0.1:{self.server.getsockname()[1]}"
        self.lock = threading.RLock()
        self.clients: list[_Client] = []
        self.retained: dict[str, bytes] = {}
        self.held: list[tuple[str, bytes, bool]] | None = None      # messages kept back while paused
        self.threads: list[threading.Thread] = []
        self.running = True
        self._thread(self._accept)

    def __enter__(self) -> MiniBroker:
        """For `with`."""
        return self

    def __exit__(self, *exc: object) -> None:
        """For `with`: stop."""
        self.stop()

    def _thread(self, run, *args) -> None:
        """Start a thread that `stop` will wait for."""
        t = threading.Thread(target=run, args=args, name="minibroker", daemon=True)
        self.threads.append(t)
        t.start()

    def _accept(self) -> None:
        """Take in clients until the broker stops."""
        while self.running:
            try:
                sock, _ = self.server.accept()
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c = _Client(sock)
            with self.lock:
                self.clients.append(c)
            self._thread(self._serve, c)

    def _serve(self, c: _Client) -> None:
        """Read one client's packets until it leaves; publish its will if it left without saying so."""
        polite = False
        try:
            with c.sock.makefile("rb") as f:
                while head := f.read(1):
                    size, shift = 0, 0
                    while True:
                        d = f.read(1)[0]
                        size |= (d & 127) << shift
                        shift += 7
                        if not d & 128:
                            break
                    if not self._packet(c, head[0] >> 4, head[0] & 15, f.read(size)):
                        polite = True
                        break
        except (OSError, IndexError, struct.error, ValueError):
            pass
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
        c.sock.close()
        if not polite and c.will is not None and self.running:
            self.route(*c.will)

    def _packet(self, c: _Client, kind: int, flags: int, b: bytes) -> bool:
        """Act on one packet. False when the client says goodbye."""
        if kind == CONNECT:
            _, at = text(b, 0)                                       # the protocol name
            has = b[at + 1]
            _, at = text(b, at + 4)                                  # level, flags, keep-alive; then the client id
            if has & 4:
                topic, at = text(b, at)
                payload, at = text(b, at)
                c.will = (topic.decode(), payload, bool(has & 32))
            c.send(packet(CONNACK, 0, b"\0\0"))
        elif kind == PUBLISH:
            topic, at = text(b, 0)
            if flags & 6:
                c.send(packet(PUBACK, 0, b[at:at + 2]))
                at += 2
            self.route(topic.decode(), b[at:], bool(flags & 1))
        elif kind == SUBSCRIBE:
            at, codes = 2, bytearray()
            with self.lock:
                while at < len(b):
                    pattern, at = text(b, at)
                    at += 1
                    codes.append(1)
                    c.subs.append(pattern.decode())
                c.send(packet(SUBACK, 0, b[:2] + bytes(codes)))
                for topic, payload in self.retained.items():
                    if any(matches(p, topic) for p in c.subs[-len(codes):]):
                        c.publish(topic, payload, True)
        elif kind == PINGREQ:
            c.send(packet(PINGRESP, 0, b""))
        return kind != DISCONNECT

    def route(self, topic: str, payload: bytes, retain: bool) -> None:
        """Pass a message to everyone subscribed to its topic, and keep it if it is to be retained."""
        with self.lock:
            if self.held is not None:
                self.held.append((topic, payload, retain))
                return
            if retain:
                if payload:
                    self.retained[topic] = payload
                else:
                    self.retained.pop(topic, None)
            for c in list(self.clients):
                if any(matches(p, topic) for p in c.subs):
                    c.publish(topic, payload, False)

    def pause(self) -> None:
        """Hold every message back from now on."""
        with self.lock:
            self.held = self.held if self.held is not None else []

    def resume(self) -> None:
        """Let the messages held back through, in order."""
        with self.lock:
            held, self.held = self.held or [], None
            for m in held:
                self.route(*m)

    def stop(self) -> None:
        """Close every connection and wait for the threads."""
        self.running = False
        with contextlib.suppress(OSError):                           # wakes `accept` on Linux
            self.server.shutdown(socket.SHUT_RDWR)
        self.server.close()
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            with contextlib.suppress(OSError):
                c.sock.shutdown(socket.SHUT_RDWR)
        for t in list(self.threads):
            t.join(5)
