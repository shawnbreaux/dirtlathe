"""A small MQTT client and the shared simulation clock.

Messages are JSON. Callbacks run on paho's network thread, so every process
here pushes incoming messages onto a queue and handles them on its own thread.

The simulated site runs faster than real time. The world publishes a retained
clock message `sim/<site>/clock` = {"t0": wall seconds, "speed": factor,
"epoch": site epoch seconds}; every process converts wall time to site minutes
with it. A real site has no clock topic and runs at speed 1.

A broker address is "host:port", or a URL: `mqtt://host:1883` (plain) or
`mqtts://user@host:8883` (TLS). Secrets never go on the command line, where
every user of the computer could read them with `ps`; they come from the
environment:

    DIRTLATHE_BROKER_USER           user name (if the URL has none)
    DIRTLATHE_BROKER_PASSWORD       password, or
    DIRTLATHE_BROKER_PASSWORD_FILE  a file holding it (systemd credentials, Docker secrets)
    DIRTLATHE_BROKER_CA             CA certificate that signed the broker's (default: the system's)
    DIRTLATHE_BROKER_CERT, DIRTLATHE_BROKER_KEY   this client's certificate and key, for mutual TLS
"""
from __future__ import annotations

import contextlib
import json
import os
import queue
import socket
import ssl
import sys
import threading
import time
from collections.abc import Callable, Iterator, Mapping
from typing import Any, NamedTuple

try:
    import paho.mqtt.client as mqtt
except ImportError as e:  # pragma: no cover
    raise SystemExit("the dirtlathe runtime needs paho-mqtt: pip install paho-mqtt") from e


MAX_QUEUED = 2000            # QoS 1 messages kept for sending while the broker is unreachable
MAX_INBOX = 10_000           # messages kept for a program that is too busy to read them
NEVER_DROPPED = ("/estop", "/safety", "/instantAction")     # however many are waiting, a stop is kept

class Broker(NamedTuple):
    """Where the broker is and how to reach it: host, port, whether to use TLS, and the user name (or None)."""
    host: str
    port: int
    tls: bool
    user: str | None


def parse_broker(text: str) -> Broker:
    """A broker address as a `Broker`.

    Accepts "host:port", `mqtt://[user@]host[:port]` and `mqtts://[user@]host[:port]`. The host defaults to
    localhost; the port to 1883, or 8883 with TLS (the two standard MQTT ports). A password in the address is
    refused: command lines are visible to every user of the computer.
    """
    scheme, sep, rest = text.partition("://")
    if not sep:
        scheme, rest = "mqtt", text
    if scheme not in ("mqtt", "mqtts"):
        raise SystemExit(f"broker address {text!r}: use host:port, mqtt://host or mqtts://host")
    user, at, hostport = rest.rpartition("@")
    if ":" in user:
        raise SystemExit("put the broker password in DIRTLATHE_BROKER_PASSWORD or DIRTLATHE_BROKER_PASSWORD_FILE, "
                         "not in the address")
    host, _, port = hostport.rstrip("/").partition(":")
    tls = scheme == "mqtts"
    try:
        return Broker(host or "localhost", int(port or (8883 if tls else 1883)), tls, user if at else None)
    except ValueError:
        raise SystemExit(f"broker address {text!r}: the port must be a number") from None


def _password(env: Mapping[str, str]) -> str | None:
    """The broker password from the environment: DIRTLATHE_BROKER_PASSWORD, else the first line of the file named by
    DIRTLATHE_BROKER_PASSWORD_FILE.
    """
    if env.get("DIRTLATHE_BROKER_PASSWORD"):
        return env["DIRTLATHE_BROKER_PASSWORD"]
    path = env.get("DIRTLATHE_BROKER_PASSWORD_FILE")
    if not path:
        return None
    try:
        with open(path, encoding="utf-8") as f:
            return f.readline().rstrip("\r\n")
    except OSError as e:
        raise SystemExit(f"cannot read the broker password file: {e}") from e


class Bus:
    """One MQTT connection with a receive queue, JSON publishing and an optional last will."""

    def __init__(self, broker: str, client_id: str, will: tuple[str, dict] | None = None, raw: bool = False,
                 env: Mapping[str, str] | None = None, birth: Callable[[], tuple[str, dict]] | None = None):
        """Prepare a connection (it is opened by `start`).

        `client_id` must be unique on the broker. `will` is a (topic, message) pair the broker publishes for us,
        retained, if this client vanishes without saying goodbye: how a machine that loses its radio link gets
        reported. `birth` is the will's counterpart: it returns a (topic, message) pair that is published,
        retained, on every connect and reconnect, once the broker has confirmed every subscription: a client that
        cannot hear yet is not announced. After a radio drop the broker has told everyone the client is
        gone; without a birth message nobody would learn that it is back. With `raw`, payloads that are not JSON
        objects are delivered too, as text: other programs' status topics ("online", "offline") are like that.
        `env` supplies the credentials (see the module docstring); it defaults to the process environment.
        """
        if env is None:
            env = os.environ
        self.host, self.port, tls, user = parse_broker(broker)
        self.raw = raw
        self.birth = birth
        self.lost = 0                                 # messages dropped because the inbox was full
        self.connects = 0                             # connects so far; more than one means the link dropped
        self.refused: str | None = None               # why the broker turned us away, if it did
        self.denied: str | None = None                # the subscription it refused, if it did, and why
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=True)
        # While the broker cannot be reached, QoS 1 messages wait in memory to be sent later (QoS 0 ones are
        # dropped). Without a limit a client that keeps publishing through a long outage grows until it is killed.
        # Past the limit new messages are dropped; nothing depends on them, because everything that matters is
        # repeated or retained and so is put right after the reconnect.
        self.c.max_queued_messages_set(MAX_QUEUED)
        user = user or env.get("DIRTLATHE_BROKER_USER")
        if user:
            self.c.username_pw_set(user, _password(env))
        if tls:
            # Verify the broker's certificate and its host name; never fall back to an unverified connection.
            # TLS 1.2 is the oldest version accepted.
            try:
                ctx = ssl.create_default_context(cafile=env.get("DIRTLATHE_BROKER_CA") or None)
                ctx.minimum_version = ssl.TLSVersion.TLSv1_2
                if env.get("DIRTLATHE_BROKER_CERT"):
                    ctx.load_cert_chain(env["DIRTLATHE_BROKER_CERT"], env.get("DIRTLATHE_BROKER_KEY") or None)
            except (OSError, ssl.SSLError) as e:
                self._close_wakeup()
                raise SystemExit(f"cannot load the broker TLS certificates: {e}") from e
            self.c.tls_set_context(ctx)
        self.inbox: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.pushback: list[tuple[str, Any]] = []     # handed back by the consumer; drained first, in order
        self.subs: list[str] = []
        self.connected = threading.Event()
        self.subscribed = threading.Event()           # and every subscription is confirmed
        # Subscriptions the broker has not confirmed on this connection: the request's number and its topic. Replaced
        # on every connect, so never longer than `subs`. Written on paho's network thread only.
        self._waiting: dict[int | None, str] = {}
        if will:
            self.c.will_set(will[0], json.dumps(will[1]), qos=1, retain=True)
        self.c.on_message = self._on_message
        self.c.on_connect = self._on_connect
        self.c.on_subscribe = self._on_subscribe
        self.c.on_disconnect = lambda *a: self.connected.clear()
        self.c.reconnect_delay_set(1, 2)

    def _on_connect(self, client, userdata, flags, rc, props=None) -> None:
        """Runs on every connect and reconnect: subscribe again, since the broker forgets a clean session's
        subscriptions. A refusal is kept for `start` to report.
        """
        if getattr(rc, "is_failure", False):          # wrong password, not authorised, ...
            self.refused = str(rc)
            return
        self.subscribed.clear()
        # The answers come on this same thread, so none can arrive before its number is noted here. A request that could
        # not be sent (the link has gone again) has no answer coming: it stays in `_waiting` until the next connect.
        self._waiting = {client.subscribe(t, qos=1)[1]: t for t in self.subs}
        self.connects += 1
        self.connected.set()
        if not self.subs:
            self._listening()

    def _on_subscribe(self, client, userdata, mid, codes, props=None) -> None:
        """Runs when the broker has answered a subscription. Nothing here waits: this is paho's network thread.

        A refusal ends the connection for good, also after a reconnect: a program that hears its orders and not the
        e-stop is worse than one that is gone. `start` exits with the reason; a machine that was already running
        hears no more heartbeats and stops.
        """
        topic = self._waiting.pop(mid, None)
        if topic is None:
            return
        if any(c.is_failure for c in codes):
            self.denied = f"{topic} ({', '.join(str(c) for c in codes)})"
            print(f"dirtlathe: the MQTT broker at {self.host}:{self.port} refused the subscription to {self.denied}; "
                  "disconnected", file=sys.stderr, flush=True)
            client.disconnect()
        elif not self._waiting and self.denied is None:
            self._listening()

    def _listening(self) -> None:
        """Every subscription is confirmed: say that this client is here, and let `start` return."""
        if self.birth is not None:
            topic, payload = self.birth()
            self.c.publish(topic, json.dumps(payload, separators=(",", ":")), qos=1, retain=True)
        self.subscribed.set()

    def _on_message(self, client, userdata, msg) -> None:
        """Runs on paho's network thread: decode and queue the message for the owner's own thread.

        What cannot be read is dropped, except on the topics of `NEVER_DROPPED`: there it is passed on as
        {"malformed": how it began}, which every reader of those topics takes as a stop. Somebody wanted to say
        something about stopping, and what is unclear is a stop. Past `MAX_INBOX`, plain heartbeats on `/safety` are
        dropped too so a frozen program does not grow without limit; every stop, hold, resume and unreadable message on
        `NEVER_DROPPED` is still kept."""
        full = self.inbox.qsize() >= MAX_INBOX
        if full and not msg.topic.endswith(NEVER_DROPPED):
            self.lost += 1                            # bounded memory: the program is hung, or someone floods it
            return
        # Not ours: ignore malformed traffic. JSON nested thousands deep raises RecursionError; nothing a stranger
        # sends may end this thread, because every later stop would go unheard.
        payload: Any = None
        data = msg.payload or b""                     # paho gives bytes, empty ones for no payload
        with contextlib.suppress(ValueError, UnicodeDecodeError, RecursionError):
            try:
                payload = json.loads(data)
            except ValueError:
                if self.raw:
                    payload = data.decode("utf-8")
            # The controller's heartbeat comes five times a second on /safety, and a program that has frozen reads
            # none: the inbox grew without limit. Once it is full, what is certainly a plain heartbeat is dropped, and
            # nothing else on these topics: every stop, hold, resume and unreadable message is kept, in its order.
            # It is the newest that go, not the oldest. A program that wakes then finds only heartbeats from before it
            # froze, which a real machine does not count as fresh (`guard.Beat`), so it stops for want of one. Had the
            # newest been kept, it would have woken to a fresh one and driven on, with all it missed still unread.
            if (full and msg.topic.endswith("/safety") and isinstance(payload, dict)
                    and payload.get("command") == "heartbeat"):
                self.lost += 1
                return
            if self.raw:
                self.inbox.put((msg.topic, payload))
                return
        if isinstance(payload, dict):                               # every dirtlathe message is a JSON object
            # One the broker had kept (retained) is marked as such: it says what was so when it was sent, which may be
            # hours ago. An e-stop or a stop that was kept still holds; a "go on" that was kept is nobody saying so now.
            self.inbox.put((msg.topic, Kept(payload) if getattr(msg, "retain", False) else payload))
        elif msg.topic.endswith(NEVER_DROPPED) and not self.raw:
            self.inbox.put((msg.topic, {"malformed": bytes(data[:40]).decode("utf-8", "replace")}))

    def start(self, subs: list[str], timeout: float = 10.0) -> Bus:
        """Connect, start the network thread and subscribe to `subs`, and wait until the broker has confirmed every
        subscription. From then on nothing published to them is missed, and what the broker has retained is on its way.

        Exits the process with a clear message if the broker cannot be reached, refuses a subscription, or has not
        confirmed them all within `timeout` seconds: a program that may be deaf to a stop does not run.
        """
        self.subs = subs
        try:
            # Seconds. The broker gives a silent client up after 1.5 times this (7.5 s) and publishes its last will.
            self.c.connect(self.host, self.port, keepalive=5)
        except OSError as e:                          # refused, unreachable, unknown host, TLS handshake failed
            # paho does not close the socket when the TLS handshake fails; it is left to the garbage collector.
            # Close it now: the socket is a local variable of the frames the error passed through.
            tb = e.__traceback__
            while tb is not None:
                for v in list(tb.tb_frame.f_locals.values()):
                    if isinstance(v, socket.socket):
                        v.close()
                tb = tb.tb_next
            self._close_wakeup()
            raise SystemExit(f"cannot reach the MQTT broker at {self.host}:{self.port}: {e}") from e
        self.c.loop_start()
        end = time.monotonic() + timeout                 # not the time of day: that can be set while we wait
        while (not self.subscribed.wait(0.05) and self.refused is None and self.denied is None
               and time.monotonic() < end):
            pass
        if not self.subscribed.is_set():
            answered = self.connected.is_set()
            self.stop()                               # no network thread or sockets left behind
            at = f"the MQTT broker at {self.host}:{self.port}"
            if self.refused:
                raise SystemExit(f"{at} refused the connection: {self.refused}")
            if self.denied:
                raise SystemExit(f"{at} refused the subscription to {self.denied}")
            if answered:                              # the network thread has ended: `_waiting` is ours to read
                raise SystemExit(f"{at} did not confirm the subscription to {', '.join(self._waiting.values())}")
            raise SystemExit(f"cannot reach {at}: no answer")
        return self

    def pub(self, topic: str, payload: dict, retain: bool = False, qos: int = 0, wait: float = 0.0) -> bool:
        """Publish a message as compact JSON. With `wait`, returns whether the broker has it (else always True).

        `qos=0` is fire-and-forget, right for state that is repeated anyway; `qos=1` is delivered at least once,
        for orders and one-off events. `retain` makes the broker keep the message for clients that subscribe later.
        `wait` blocks up to that many seconds until the broker has the message: for a program that publishes
        and exits.
        """
        info = self.c.publish(topic, json.dumps(payload, separators=(",", ":")), qos=qos, retain=retain)
        if wait:
            with contextlib.suppress(RuntimeError, ValueError):     # not connected: there is nothing to wait for
                info.wait_for_publish(wait)
            return qos > 0 and info.is_published()
        return True

    def poke(self, topic: str) -> None:
        """Publish an empty message: how some programs are asked to report."""
        self.c.publish(topic, b"", qos=0)

    def clear(self, topic: str) -> None:
        """Delete a retained message."""
        self.c.publish(topic, b"", qos=1, retain=True)

    def drain(self, timeout: float = 0.0) -> list[tuple[str, Any]]:
        """Every message received so far, oldest first. With a `timeout`, wait up to that long for the first one, so a
        loop built on `drain` does not spin.
        """
        out, self.pushback = self.pushback, []
        if out:
            timeout = 0.0
        try:
            out.append(self.inbox.get(timeout=timeout) if timeout else self.inbox.get_nowait())
            while True:
                out.append(self.inbox.get_nowait())
        except queue.Empty:
            pass
        return out

    def stop(self) -> None:
        """Disconnect cleanly (no last will is sent) and release the network thread and sockets."""
        self.c.disconnect()                     # the network loop sends DISCONNECT, then exits
        self.c.loop_stop()
        sock = self.c.socket()                  # left open if paho was part-way through a reconnect
        if sock is not None:
            sock.close()
        self._close_wakeup()

    def _close_wakeup(self) -> None:
        """paho keeps a wake-up socket pair until the client is garbage-collected; close it now, so a
        process that reconnects many times (a machine on a flaky radio) does not accumulate descriptors."""
        reset = getattr(self.c, "_reset_sockets", None)
        if reset is not None:
            reset(sockpair_only=True)

    def sever(self) -> None:
        """Drop the connection without a clean disconnect, so the broker sends the last will."""
        self.c.loop_stop()
        sock = self.c.socket()
        if sock is not None:
            sock.close()
        self._close_wakeup()


@contextlib.contextmanager
def tolerant(topic: str) -> Iterator[None]:
    """Handle one message; a malformed one (missing or ill-typed fields) is reported and skipped, so
    nobody on the broker can crash a site process with a bad message."""
    try:
        yield
    except (KeyError, TypeError, ValueError, AttributeError, IndexError, ArithmeticError, RecursionError) as e:
        # Saying so must not do what the message could not: with the output going to a full disk, or to a pipe nobody
        # reads any more, the print itself fails, and that ended the program that had just survived the message.
        with contextlib.suppress(OSError, ValueError):
            print(f"dirtlathe: ignored a malformed message on {topic}: {e!r}", file=sys.stderr, flush=True)


class Kept(dict):
    """A message the broker had kept and handed over when this program subscribed, and not one sent just now. It is
    the message, and can be told from a fresh one with `isinstance`."""


class Clock:
    """The site clock: converts wall time to *site minutes* since the job started.

    A simulated site runs `speed` times faster than real time, and every process must agree on the time, so they
    all build their clock from the one message the world publishes. `epoch` is the calendar time of minute 0, used
    for message timestamps.
    """
    def __init__(self, t0: float | None = None, speed: float = 1.0, epoch: float | None = None):
        """By default: a real-time clock that starts now."""
        self.t0 = time.time() if t0 is None else t0
        self.speed = speed
        self.epoch = self.t0 if epoch is None else epoch

    @classmethod
    def from_msg(cls, m: dict) -> Clock:
        """The clock described by a `sim/<site>/clock` message."""
        return cls(m["t0"], m["speed"], m["epoch"])

    def msg(self) -> dict:
        """This clock as a message other processes can build theirs from."""
        return {"t0": self.t0, "speed": self.speed, "epoch": self.epoch}

    def minutes(self) -> float:
        """Site minutes since the job started."""
        return (time.time() - self.t0) * self.speed / 60.0

    def ts(self, minutes: float | None = None) -> float:
        """A site time (now, unless `minutes` is given) as seconds since 1970, for message timestamps."""
        return self.epoch + 60.0 * (self.minutes() if minutes is None else minutes)

    def wall(self, minutes: float) -> float:
        """Wall seconds for a span of site minutes."""
        return minutes * 60.0 / self.speed


def wait_clock(bus: Bus, site: str, timeout: float = 30.0) -> Clock:
    """Block until the retained clock message arrives (subscribe to sim/<site>/clock first)."""
    end, others = time.monotonic() + timeout, []
    clock: Clock | None = None
    try:
        while clock is None and time.monotonic() < end:
            for topic, msg in bus.drain(0.2):
                if topic == f"sim/{site}/clock" and clock is None:
                    clock = Clock.from_msg(msg)
                else:
                    others.append((topic, msg))
    finally:
        bus.pushback = others + bus.pushback   # hand everything else back, ahead of anything newer
    if clock is not None:
        return clock
    raise SystemExit(f"no clock on sim/{site}/clock; is `dirtlathe simulate-site` running?")
