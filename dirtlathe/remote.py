"""The one-page console on phones and other devices: encryption, pairing, and who is signed in.

`dirtlathe ui` serves its page to this computer only. With `--remote` it also listens on the site network, so a
phone, a tablet or another computer can open the same page in its browser. Nothing is installed on the phone: it is
a web page, and the phone's browser can add it to the home screen like an app.

Three things make that safe, and this module holds all three:

* **Encryption.** The remote listener speaks HTTPS only (`TLSServer`). Its certificate is made here once
  (`certificate`, with the `openssl` command, like `dirtlathe broker`) and kept, so a phone that has trusted it
  keeps trusting it. Being made here, no public authority vouches for it: the first time, the phone's browser
  warns that the connection is "not private", and the person compares the fingerprint the warning shows with the
  one this computer prints. A certificate a phone already trusts can be used instead (`--cert` and `--key`; for
  example `tailscale cert`, which also reaches the site from anywhere over Tailscale).
* **Pairing instead of passwords.** Someone at this computer asks for a pairing code; it is shown as a QR code.
  The phone's camera opens the link, the page sends the code back once, and the phone gets a session of its own
  (`Devices`). Codes work once and only for ten minutes. Nobody types anything, and there is no password to guess,
  reuse or forget.
* **Sessions you can take back.** Each paired device is listed with its name and when it was last seen, and can
  be removed from the page; a lost phone is cut off at once. Only a hash of each session's secret is stored, so
  the file that lists them (`devices.json`, readable by this user only) cannot be used to sign in.

A paired device can do everything the page can do here, e-stop included. The e-stop on a phone is the same software
stop as `dirtlathe estop`: it does not replace the hard-wired stop on each machine, and a phone that has lost the
network cannot stop anything (the page says so when it cannot reach this computer).
"""
from __future__ import annotations

import contextlib
import hashlib
import ipaddress
import json
import os
import re
import secrets
import socket
import ssl
import threading
import time
from typing import Any

from .httpcap import CappedServer

PAIR_TTL_S = 600             # a pairing code works for ten minutes, once
MAX_CODES = 5                # codes outstanding at once; asking for more drops the oldest
SESSION_S = 365 * 86400      # how long a phone stays paired without being used
SEEN_WRITE_S = 600           # "last seen" is written to disk at most this often per device (it changes per request)
FAILS_PER_MINUTE = 10        # wrong codes or sessions from one address before it is refused for the rest of the minute
MAX_DEVICES = 50             # paired devices at once; a site has a handful
COOKIE = "dirtlathe_session"


def lan_addresses() -> list[str]:
    """This computer's IPv4 addresses on its networks, the one it would reach the internet by first.

    The first comes from the routing table without sending anything (a UDP socket "connected" to a documentation
    address only picks the interface); the rest from the host name, which lists the others on most systems.
    """
    out: list[str] = []
    with contextlib.suppress(OSError), socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(("192.0.2.1", 9))                  # TEST-NET-1: never routed anywhere
        out.append(str(s.getsockname()[0]))
    with contextlib.suppress(OSError):
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            out.append(str(info[4][0]))
    # Keep each once, in order, and drop loopback: a phone cannot reach this computer at 127.0.0.1.
    return [a for i, a in enumerate(out) if a not in out[:i] and not ipaddress.ip_address(a).is_loopback]


def certificate(folder: str, names: list[str]) -> tuple[str, str, str]:
    """The remote listener's certificate and key, made once in `folder` and kept; returns (cert, key, fingerprint).

    `names` are the addresses and host names phones will use; they go into the certificate so the browser can match
    it (an address added later means a new certificate: delete the folder's `cert.pem` to have one made). The
    fingerprint is the SHA-256 of the certificate, as browsers show it, in pairs of hex digits.
    """
    from .broker import _name, _openssl
    os.makedirs(folder, mode=0o700, exist_ok=True)
    cert, key = os.path.join(folder, "cert.pem"), os.path.join(folder, "key.pem")
    if not (os.path.exists(cert) and os.path.exists(key)):
        alt = ",".join(_name(n) for n in dict.fromkeys(["localhost", *names]))
        # A P-256 key (small and fast on phones), self-signed, ten years. `-nodes`: the key is not encrypted, since
        # the server must start unattended; the folder and file are readable by this user only instead.
        _openssl("req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256", "-nodes",
                 "-keyout", key, "-out", cert, "-days", "3650", "-sha256", "-subj", "/CN=dirtlathe console",
                 "-addext", f"subjectAltName={alt}", cwd=folder)
        os.chmod(key, 0o600)
    return cert, key, fingerprint(cert)


def fingerprint(cert_pem: str) -> str:
    """SHA-256 of a PEM certificate, as browsers show it: upper-case hex in pairs, `AB:CD:...`."""
    with open(cert_pem, encoding="ascii") as f:
        digest = hashlib.sha256(ssl.PEM_cert_to_DER_cert(f.read())).hexdigest().upper()
    return ":".join(digest[i:i + 2] for i in range(0, 64, 2))


def tls_context(cert: str, key: str) -> ssl.SSLContext:
    """A server context for `cert` and `key`: TLS 1.2 or newer, Python's default (modern) ciphers."""
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(cert, key)
    return ctx


class TLSServer(CappedServer):
    """An HTTP server whose every connection is TLS.

    The handshake is done in each connection's own thread (`finish_request`), not in the thread that accepts
    connections: a phone on a weak signal, or anyone who connects and says nothing, must not hold up everyone else.
    """

    def __init__(self, address: tuple[str, int], handler: type, context: ssl.SSLContext):
        """Listen on `address`; wrap each accepted connection with `context`."""
        self.context = context
        super().__init__(address, handler)

    def finish_request(self, request: Any, client_address: Any) -> None:
        """Do the handshake (10 s at most), then answer; drop the connection if the handshake fails."""
        request.settimeout(10)
        try:
            tls = self.context.wrap_socket(request, server_side=True)
        except (ssl.SSLError, OSError):            # not TLS, a refused certificate, or gone: nothing to answer
            return
        tls.settimeout(60)                         # for the request; the handler then sets its own (`ui.STALLED_S`)
        try:
            super().finish_request(tls, client_address)
        finally:
            with contextlib.suppress(OSError):
                tls.close()


class Limiter:
    """Counts failed sign-ins per address and shuts out one that fails too often, for the rest of the minute.

    Pairing codes and sessions are long random strings, so guessing cannot work; this keeps a misbehaving device from
    filling the log or spending this computer's time on it.
    """

    def __init__(self) -> None:
        """No failures yet."""
        self.fails: dict[str, list[float]] = {}
        self.lock = threading.Lock()

    def blocked(self, address: str) -> bool:
        """Whether `address` has failed `FAILS_PER_MINUTE` times in the last minute."""
        now = time.time()
        with self.lock:
            recent = [t for t in self.fails.get(address, ()) if now - t < 60]
            if recent:
                self.fails[address] = recent
            else:
                self.fails.pop(address, None)
            return len(recent) >= FAILS_PER_MINUTE

    def fail(self, address: str) -> None:
        """Count one failure. The table is bounded: past 1,000 addresses the oldest half are forgotten."""
        with self.lock:
            self.fails.setdefault(address, []).append(time.time())
            if len(self.fails) > 1000:
                for a in sorted(self.fails, key=lambda k: self.fails[k][-1])[:500]:
                    del self.fails[a]


def _hash(secret: str) -> str:
    """What is stored for a session: its SHA-256. The secret itself is 256 random bits, so no salt or slow hash is
    needed (those protect short, guessable passwords)."""
    return hashlib.sha256(secret.encode()).hexdigest()


def _whole(d: Any) -> bool:
    """Whether a device's entry has all that is used of it, each of the right kind."""
    return (isinstance(d, dict) and isinstance(d.get("hash"), str) and isinstance(d.get("name"), str)
            and all(isinstance(d.get(k, 0), (int, float)) for k in ("paired", "seen")) and "paired" in d)


class Devices:
    """The paired devices and the pairing codes outstanding. Every method is thread-safe.

    On disk (`path`, JSON, this user only): `{"devices": {id: {"hash", "name", "paired", "seen"}}}`. Codes live in
    memory only: a restart cancels them, which is what anyone would expect of a code on the screen.
    """

    def __init__(self, path: str):
        """Load the devices paired before, dropping any unused for `SESSION_S` and any entry that is damaged (that phone
        pairs again; one such entry kept the whole console, its e-stop included, from starting)."""
        self.path = path
        self.lock = threading.Lock()
        self.codes: dict[str, float] = {}           # code: when it stops working
        self.devices: dict[str, dict[str, Any]] = {}
        # No file yet, or one that cannot be read: start with no devices (they pair again) rather than not start.
        with contextlib.suppress(OSError, ValueError, TypeError, AttributeError), open(path, encoding="utf-8") as f:
            self.devices = {i: d for i, d in json.load(f)["devices"].items() if _whole(d)}
        self.by_hash = {d["hash"]: i for i, d in self.devices.items()}
        self.written: dict[str, float] = {}         # device id: when its "seen" was last written
        self._expire(time.time())

    def _save(self) -> None:
        """Write the device list atomically (a crash mid-write leaves the old file), readable by this user only."""
        tmp = self.path + ".tmp"
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({"devices": self.devices}, f, indent=1)
        os.replace(tmp, self.path)

    def _expire(self, now: float) -> None:
        """Forget codes past their ten minutes and devices unused for a year. Call with the lock held."""
        self.codes = {c: t for c, t in self.codes.items() if t > now}
        old = [i for i, d in self.devices.items() if now - d.get("seen", d.get("paired", 0)) > SESSION_S]
        for i in old:
            self.by_hash.pop(self.devices.pop(i)["hash"], None)
            self.written.pop(i, None)                 # with the device, what was kept about it

    def new_code(self) -> str:
        """A pairing code for one device, good once for `PAIR_TTL_S` seconds."""
        code = secrets.token_urlsafe(16)            # 128 random bits: far beyond guessing in ten minutes
        with self.lock:
            now = time.time()
            self._expire(now)
            while len(self.codes) >= MAX_CODES:     # bounded: drop the code that expires first
                del self.codes[min(self.codes, key=self.codes.__getitem__)]
            self.codes[code] = now + PAIR_TTL_S
        return code

    def redeem(self, code: str, name: str) -> str | None:
        """Pair a device with a code: returns the new session's secret (for its cookie), or None if the code is not
        one outstanding. A code works once: it is used up as soon as it is matched."""
        with self.lock:
            now = time.time()
            self._expire(now)
            if not isinstance(code, str) or self.codes.pop(code, None) is None:
                return None
            if len(self.devices) >= MAX_DEVICES:      # bounded: replace the device unused the longest
                stale = min(self.devices, key=lambda i: self.devices[i].get("seen", 0))
                self.by_hash.pop(self.devices.pop(stale)["hash"], None)
                self.written.pop(stale, None)
            secret = secrets.token_urlsafe(32)
            dev_id = secrets.token_hex(4)
            self.devices[dev_id] = {"hash": _hash(secret), "name": name[:60], "paired": now, "seen": now}
            self.by_hash[self.devices[dev_id]["hash"]] = dev_id
            self._save()
            return secret

    def who(self, cookie_header: str | None) -> str | None:
        """The paired device a request comes from, by its session cookie, or None.

        The lookup is by the secret's hash, so it takes the same time whatever the secret: there is no
        character-by-character comparison for timing to reveal.
        """
        secret = session_from(cookie_header)
        if not secret:
            return None
        with self.lock:
            dev_id = self.by_hash.get(_hash(secret))
            if dev_id is None:
                return None
            now = time.time()
            # Looked at here too, and not only when the console starts or a phone is paired: it may run for years.
            self._expire(now)
            if dev_id not in self.devices:
                return None
            self.devices[dev_id]["seen"] = now
            if now - self.written.get(dev_id, 0) > SEEN_WRITE_S:      # not a disk write per request
                self.written[dev_id] = now
                with contextlib.suppress(OSError):
                    self._save()
            return dev_id

    def remove(self, dev_id: str) -> bool:
        """Unpair a device: its session stops working at once. Returns whether it was paired."""
        with self.lock:
            d = self.devices.pop(dev_id, None)
            if d is None:
                return False
            self.by_hash.pop(d["hash"], None)
            self.written.pop(dev_id, None)
            self._save()
            return True

    def listing(self) -> list[dict[str, Any]]:
        """The paired devices for the page, newest first: id, name, when paired and last seen (Unix seconds)."""
        with self.lock:
            return sorted(({"id": i, "name": d["name"], "paired": d["paired"], "seen": d.get("seen")}
                           for i, d in self.devices.items()), key=lambda d: -d["paired"])


def session_from(cookie_header: str | None) -> str | None:
    """The session secret in a Cookie header, or None. Parsed by hand: `http.cookies` is lenient in ways that have
    caused trouble, and there is exactly one cookie to find."""
    for part in (cookie_header or "").split(";"):
        k, _, v = part.strip().partition("=")
        if k == COOKIE and re.fullmatch(r"[A-Za-z0-9_-]{20,100}", v):
            return v
    return None


def session_cookie(secret: str) -> str:
    """The Set-Cookie value for a new session.

    `Secure`: sent over HTTPS only. `HttpOnly`: page scripts cannot read it, so a bug in the page cannot leak it.
    `SameSite=Strict`: no other web site can make the phone send it, which stops another site from pressing a
    button here (cross-site request forgery).
    """
    return f"{COOKIE}={secret}; Max-Age={SESSION_S}; Path=/; Secure; HttpOnly; SameSite=Strict"


def device_name(user_agent: str) -> str:
    """A short name for a device from its browser's User-Agent, such as "Android phone (Chrome)", for the list of
    paired devices. Only a label: nothing depends on it, and a browser can claim anything."""
    ua = user_agent or ""
    kind = ("iPhone" if "iPhone" in ua else "iPad" if "iPad" in ua else
            "Android phone" if "Android" in ua and "Mobile" in ua else "Android tablet" if "Android" in ua else
            "Mac" if "Macintosh" in ua else "Windows computer" if "Windows" in ua else
            "Linux computer" if "Linux" in ua else "device")
    browser = ("Edge" if "Edg/" in ua else "Firefox" if "Firefox/" in ua or "FxiOS" in ua else
               "Chrome" if "Chrome/" in ua or "CriOS" in ua else "Safari" if "Safari/" in ua else "")
    return f"{kind} ({browser})" if browser else kind


def qr(link: str) -> tuple[str | None, str | None]:
    """A pairing link as a QR code: (SVG for the page, text for the terminal), or (None, None) without the optional
    `segno` package (BSD; `pip install "dirtlathe[remote]"`). Without it the link itself can be sent to the phone."""
    try:
        import segno
    except ImportError:
        return None, None
    import io
    code = segno.make(link, error="m")              # level M: still reads with 15 % of the code damaged or glared
    svg, text = io.BytesIO(), io.StringIO()
    code.save(svg, kind="svg", scale=6, border=2, xmldecl=False, svgns=True)
    code.terminal(out=text, compact=True, border=2)
    return svg.getvalue().decode(), text.getvalue()


# The page a pairing link opens. The code travels in the link's fragment (after "#"): browsers never send the
# fragment to a server, so it stays out of every log and proxy on the way, and only this script hands it over once.
PAIR_PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>dirtlathe: pair this device</title>
<style>body{font:17px/1.5 system-ui,sans-serif;margin:0;padding:40px 24px;text-align:center;
background:#FCF8EE;color:#5A4E4A}
@media(prefers-color-scheme:dark){body{background:#15110F;color:#F4EFE6}}
b{display:block;font-size:22px;margin-bottom:8px}</style></head>
<body><b id="t">Pairing this device…</b><span id="m"></span>
<script>
"use strict";
const code = decodeURIComponent(location.hash.slice(1));
history.replaceState(null, "", "/pair");          // the code leaves the address bar and the history at once
fetch("/api/pair", {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify({code})})
  .then((r) => r.json().then((j) => {
    if (!r.ok) throw new Error(j.error || r.status);
    document.getElementById("t").textContent = "Paired";
    location.replace("/");
  }))
  .catch((e) => {
    document.getElementById("t").textContent = "Not paired";
    document.getElementById("m").textContent =
      e.message + ". Ask for a new code on the site computer and scan it again.";
  });
</script></body></html>
"""

# Shown to a device that is not paired (or no longer is) when it opens the console.
NOT_PAIRED_PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>dirtlathe</title><style>body{font:17px/1.5 system-ui,sans-serif;padding:40px 24px;text-align:center;
background:#FCF8EE;color:#5A4E4A}
@media(prefers-color-scheme:dark){body{background:#15110F;color:#F4EFE6}}</style>
</head><body><b>This device is not paired with the site.</b><br>On the site computer, open the console, press
<i>Pair a phone</i>, and scan the code with this device's camera.</body></html>
"""

# What lets a phone add the console to its home screen and open it full screen, like an app.
MANIFEST = json.dumps({"name": "dirtlathe", "short_name": "dirtlathe", "start_url": "/", "display": "standalone",
                       "background_color": "#FCF8EE", "theme_color": "#5A4E4A",
                       "icons": [{"src": "/icon.svg", "sizes": "any", "type": "image/svg+xml"}]}).encode()
# The logo's icon: a blade, the soil it pushes, and flat ground behind it (docs/logo/dirtlathe-icon.svg).
ICON = (b'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100"><rect width="100" height="100" rx="19" '
        b'fill="#5A4E4A"/><g transform="translate(16 17.7) scale(.68)">'
        b'<path fill="#FCF8EE" d="M24 2H49C39 20 39 45 58 69H33C19 49 16 23 24 2Z"/>'
        b'<path fill="#ECC35A" d="M59 46C67 36 81 37 88 52C92 60 95 66 100 69H71C66 63 61 55 59 46Z"/>'
        b'<rect fill="#FCF8EE" y="79" width="100" height="14" rx="2"/></g></svg>')
