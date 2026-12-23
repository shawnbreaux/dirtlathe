"""The console on phones and other devices (`dirtlathe ui --remote`): pairing codes, sessions, the certificate, and
the HTTPS listener end to end, talked to the way a phone's browser does. The live map is passed through the console
from a stand-in monitor, and in a real browser the pairing page signs the device in."""
from __future__ import annotations

import contextlib
import hashlib
import http.client
import json
import os
import re
import socket
import ssl
import stat
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from dirtlathe import remote as rm
from dirtlathe import ui


def free_port() -> int:
    """A TCP port nothing listens on just now."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


# -- pieces ---------------------------------------------------------------------------------------------------------
def test_a_code_pairs_one_device_once_and_the_session_can_be_taken_back(tmp_path):
    """A code works once; its session is found by its cookie; only the secret's hash is on disk, in a file only this
    user can read; a restart keeps the device; removing it ends the session at once."""
    path = str(tmp_path / "devices.json")
    d = rm.Devices(path)
    code = d.new_code()
    secret = d.redeem(code, "Android phone (Chrome)")
    assert secret and d.redeem(code, "again") is None and d.redeem("made-up", "x") is None
    dev = d.who(f"other=1; {rm.COOKIE}={secret}")
    assert dev and d.listing()[0]["name"] == "Android phone (Chrome)"
    with open(path, encoding="utf-8") as f:
        raw = f.read()
    assert secret not in raw and hashlib.sha256(secret.encode()).hexdigest() in raw
    assert stat.S_IMODE(os.stat(path).st_mode) == 0o600
    again = rm.Devices(path)
    assert again.who(f"{rm.COOKIE}={secret}") == dev
    assert again.remove(dev) and again.who(f"{rm.COOKIE}={secret}") is None and not again.remove(dev)
    assert rm.Devices(path).listing() == []


def test_codes_expire_and_are_bounded(tmp_path, monkeypatch):
    """A code older than ten minutes no longer works, and at most five are outstanding (the oldest goes)."""
    d = rm.Devices(str(tmp_path / "devices.json"))
    codes = [d.new_code() for _ in range(rm.MAX_CODES + 2)]
    assert len(d.codes) == rm.MAX_CODES and d.redeem(codes[0], "x") is None
    now = time.time()
    monkeypatch.setattr(rm.time, "time", lambda: now + rm.PAIR_TTL_S + 1)
    assert d.redeem(codes[-1], "late") is None


def test_cookies_are_read_strictly_and_set_with_every_protection():
    """Only our cookie, with a secret of the right shape, is taken; the cookie set is Secure, HttpOnly and
    SameSite=Strict, so no other site can make a phone send it and no page script can read it."""
    s = "a" * 43
    assert rm.session_from(f"x=1; {rm.COOKIE}={s}; y=2") == s
    for bad in (None, "", f"{rm.COOKIE}=", f"{rm.COOKIE}=short", f"x{rm.COOKIE}={s}", f"{rm.COOKIE}=<script>{s}"):
        assert rm.session_from(bad) is None, bad
    c = rm.session_cookie(s)
    assert all(p in c for p in ("Secure", "HttpOnly", "SameSite=Strict", "Path=/", f"{rm.COOKIE}={s}"))


def test_device_names_come_from_the_browser():
    """A label for the list of devices, from the User-Agent."""
    assert rm.device_name("Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 Chrome/131.0 Mobile "
                          "Safari/537.36") == "Android phone (Chrome)"
    assert rm.device_name("Mozilla/5.0 (iPhone; CPU iPhone OS 18_1 like Mac OS X) AppleWebKit/605.1.15 Version/18.1 "
                          "Mobile/15E148 Safari/604.1") == "iPhone (Safari)"
    assert rm.device_name("") == "device"


def test_the_certificate_is_made_once_names_the_address_and_is_private(tmp_path):
    """One certificate, kept; the address phones use is in it; the key is readable by this user only; the
    fingerprint is in the form browsers show."""
    cert, key, fp = rm.certificate(str(tmp_path / "r"), ["192.168.1.20"])
    assert rm.certificate(str(tmp_path / "r"), ["10.0.0.9"])[2] == fp
    assert stat.S_IMODE(os.stat(key).st_mode) == 0o600
    assert re.fullmatch(r"([0-9A-F]{2}:){31}[0-9A-F]{2}", fp)
    info = ssl._ssl._test_decode_cert(cert)                  # type: ignore[attr-defined]
    assert ("IP Address", "192.168.1.20") in info["subjectAltName"]


def test_an_address_that_keeps_failing_is_shut_out_for_a_minute(monkeypatch):
    """Ten failures in a minute block the address; others are not affected; a minute later it may try again."""
    lim = rm.Limiter()
    for _ in range(rm.FAILS_PER_MINUTE):
        assert not lim.blocked("10.0.0.5")
        lim.fail("10.0.0.5")
    assert lim.blocked("10.0.0.5") and not lim.blocked("10.0.0.6")
    now = time.time()
    monkeypatch.setattr(rm.time, "time", lambda: now + 61)
    assert not lim.blocked("10.0.0.5") and "10.0.0.5" not in lim.fails


# -- the listener, end to end --------------------------------------------------------------------------------------
class Phone:
    """A phone's browser, as far as the console can tell: HTTPS to the remote listener, the certificate checked by
    its fingerprint (as a person does when the browser warns the first time), and a cookie jar of one cookie."""

    def __init__(self, url: str, fp: str):
        """`url` is the console's remote address; `fp` the fingerprint it printed."""
        u = urllib.parse.urlsplit(url)
        self.host, self.port, self.fp = u.hostname, u.port, fp
        self.ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        self.ctx.check_hostname = False
        self.ctx.verify_mode = ssl.CERT_NONE
        self.cookie: str | None = None

    def conn(self) -> http.client.HTTPSConnection:
        """A connection to the console whose certificate has the expected fingerprint."""
        c = http.client.HTTPSConnection(self.host, self.port, context=self.ctx, timeout=15)
        c.connect()
        got = hashlib.sha256(c.sock.getpeercert(binary_form=True)).hexdigest().upper()
        assert ":".join(got[i:i + 2] for i in range(0, 64, 2)) == self.fp
        return c

    def get(self, path: str) -> tuple[int, bytes, http.client.HTTPResponse]:
        """GET with the session cookie, if any: (status, body, response)."""
        c = self.conn()
        try:
            c.request("GET", path, headers={"Cookie": self.cookie} if self.cookie else {})
            r = c.getresponse()
            return r.status, r.read(), r
        finally:
            c.close()

    def post(self, path: str, body: dict, token: str | None = None) -> tuple[int, dict, http.client.HTTPResponse]:
        """POST JSON with the cookie and, if given, the page's token; keeps a cookie the console sets."""
        h = {"Content-Type": "application/json", "User-Agent": "Mozilla/5.0 (Linux; Android 14) Chrome/131 Mobile"}
        if self.cookie:
            h["Cookie"] = self.cookie
        if token:
            h["X-dirtlathe-Token"] = token
        c = self.conn()
        try:
            c.request("POST", path, body=json.dumps(body), headers=h)
            r = c.getresponse()
            raw = r.read()
            if r.getheader("Set-Cookie"):
                self.cookie = r.getheader("Set-Cookie").split(";", 1)[0]
            return r.status, (json.loads(raw) if raw.startswith(b"{") else {}), r
        finally:
            c.close()


class FakeMonitor(BaseHTTPRequestHandler):
    """Stands in for `dirtlathe monitor`: a page at / and a stream at /events that sends three frames."""

    def log_message(self, *a) -> None:
        """Say nothing."""

    def do_GET(self) -> None:
        """The page, or three frames a tenth of a second apart, or 404."""
        if self.path == "/":
            body = b"<!DOCTYPE html><title>live map</title>"
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.end_headers()
            for i in range(3):
                self.wfile.write(f"data: {{\"n\": {i}}}\n\n".encode())
                self.wfile.flush()
                time.sleep(0.1)
        else:
            self.send_error(404)


@pytest.fixture
def console(tmp_path):
    """The console with its remote listener on 127.0.0.1, a stand-in monitor on its map port; yields (local Page,
    Phone, workspace, remote settings)."""
    from test_ui import Page
    mon_port = free_port()
    mon = ThreadingHTTPServer(("127.0.0.1", mon_port), FakeMonitor)
    mon.daemon_threads = True
    threading.Thread(target=mon.serve_forever, daemon=True).start()
    root = str(tmp_path / "sites")
    os.makedirs(root)
    remote = ui.remote_setup(root, free_port(), address="127.0.0.1", host="127.0.0.1")
    try:
        with ui.serving(root, f"localhost:{free_port()}", 0, mon_port, remote) as (url, ws):
            yield Page(url), Phone(remote["url"], remote["fingerprint"]), ws, remote
    finally:
        mon.shutdown()
        mon.server_close()


def test_an_unpaired_device_sees_nothing_and_can_do_nothing(console):
    """Before pairing, the remote listener shows only the "not paired" page; the state, the map and every action
    are refused, with or without the page's token; plain HTTP gets no answer at all."""
    page, phone, _, remote = console
    code, body, _ = phone.get("/")
    assert code == 403 and b"not paired" in body and page.token.encode() not in body
    for path in ("/api/state", "/map/", "/map/events", "/files/x.csv"):
        assert phone.get(path)[0] == 403, path
    assert phone.post("/api/estop", {}, page.token)[0] == 403
    assert phone.get("/manifest.json")[0] == 200 and phone.get("/pair")[0] == 200
    with socket.create_connection(("127.0.0.1", remote["port"]), timeout=5) as s:
        s.sendall(b"GET / HTTP/1.0\r\n\r\n")
        with contextlib.suppress(ConnectionResetError):              # dropped outright is a refusal too
            assert not s.recv(100).startswith(b"HTTP")              # a TLS alert or nothing, never a page


def test_pairing_by_code_then_the_phone_uses_the_whole_page(console):
    """Someone at the computer gets a code; the phone redeems it once and is signed in; it sees the page, the state
    (with itself named), the live map passed through, and can act with the page's token, but cannot hand out codes;
    removing it signs it out at once."""
    page, phone, _, _ = console
    code, link = page.post("/api/pair-code")
    assert code == 200 and link["link"].startswith("https://127.0.0.1:") and "/pair#" in link["link"]
    assert link["svg"] is None or link["svg"].lstrip().startswith("<svg")
    secret = link["link"].split("#", 1)[1]
    status, _, r = phone.post("/api/pair", {"code": secret})
    assert status == 200 and "HttpOnly" in r.getheader("Set-Cookie") and "Secure" in r.getheader("Set-Cookie")
    assert phone.post("/api/pair", {"code": secret})[0] == 403          # once only
    status, html, r = phone.get("/")
    assert status == 200 and page.token.encode() in html
    assert "frame-ancestors 'none'" in r.getheader("Content-Security-Policy")
    st = json.loads(phone.get("/api/state")[1])
    me = st["you"]
    assert st["remote"]["devices"][0]["id"] == me and st["remote"]["devices"][0]["name"] == "Android phone (Chrome)"
    assert page.state()["you"] == "here"
    status, body, r = phone.get("/map/")
    assert status == 200 and b"live map" in body and r.getheader("X-Frame-Options") == "SAMEORIGIN"
    status, body, _ = phone.get("/map/events")
    assert status == 200 and body.count(b"data: ") == 3
    assert phone.post("/api/select", {"site": "nope"})[0] == 403                     # no token: refused
    assert phone.post("/api/select", {"site": "nope"}, page.token)[0] == 400         # token: an ordinary error
    assert phone.post("/api/pair-code", {}, page.token)[0] == 403                    # a phone cannot invite
    assert phone.post("/api/unpair", {"id": me}, page.token)[0] == 200
    assert phone.get("/api/state")[0] == 403 and page.state()["remote"]["devices"] == []


def test_a_device_that_keeps_guessing_is_shut_out(console):
    """Ten wrong sessions in a minute and that address is refused even with a right one, for the rest of the
    minute; a wrong pairing code counts too."""
    page, phone, _, _ = console
    secret = page.post("/api/pair-code")[1]["link"].split("#", 1)[1]
    phone.post("/api/pair", {"code": secret})
    good = phone.cookie
    phone.cookie = f"{rm.COOKIE}={'x' * 43}"
    for _ in range(rm.FAILS_PER_MINUTE):
        assert phone.get("/api/state")[0] == 403
    phone.cookie = good
    assert phone.get("/api/state")[0] == 403
    assert phone.post("/api/pair", {"code": "whatever"})[0] == 429


def test_the_map_is_reported_down_when_no_monitor_runs(tmp_path):
    """With nothing on the map's port, /map/ answers 502 rather than hanging."""
    from test_ui import Page
    with ui.serving(str(tmp_path / "s"), f"localhost:{free_port()}", 0, free_port()) as (url, _):
        p = Page(url)
        req = urllib.request.Request(url + "map/")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=10)
        assert e.value.code == 502
        e.value.close()
        assert p.state()["remote"] is None


def test_in_a_real_browser_the_pairing_link_signs_the_phone_in(console):
    """A phone-sized Chromium opens the pairing link (accepting the certificate, as the person does after checking
    the fingerprint), lands on the console signed in, with no script errors; the code has left the address bar."""
    sync = pytest.importorskip("playwright.sync_api")
    page, _, _, _ = console
    link = page.post("/api/pair-code")[1]["link"]
    with sync.sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except Exception as e:                       # no browser installed for Playwright
            pytest.skip(f"no browser: {e}")
        try:
            ctx = b.new_context(ignore_https_errors=True, viewport={"width": 390, "height": 844}, is_mobile=True,
                                has_touch=True)
            tab = ctx.new_page()
            errors: list[str] = []
            tab.on("pageerror", lambda e: errors.append(str(e)))
            tab.goto(link)
            tab.wait_for_url(re.compile(r"/$"), timeout=10000)
            tab.wait_for_selector("#phoneCard", state="visible", timeout=10000)
            assert "This device is not paired" not in tab.content() and "#" not in tab.url
            assert tab.locator("#devices").inner_text().count("(this one)") == 1
            assert not tab.locator("#pair").is_visible()                  # only the computer hands out codes
            assert errors == []
        finally:
            b.close()



def test_nothing_is_kept_about_a_device_that_is_gone(tmp_path):
    """When a device's "last seen" was written is kept per device, and stayed when the device was unpaired, pushed out
    by a newer one, or expired."""
    d = rm.Devices(str(tmp_path / "devices.json"))
    secret = d.redeem(d.new_code(), "phone")
    assert d.who(f"{rm.COOKIE}={secret}") is not None and len(d.written) == 1
    assert d.remove(d.listing()[0]["id"]) and d.written == {}
    # And a list on disk with a device in it that has not been used for over a year is read, not tripped over.
    d.redeem(d.new_code(), "old phone")
    doc = json.loads((tmp_path / "devices.json").read_text())
    for dev in doc["devices"].values():
        dev["seen"] = dev["paired"] = time.time() - rm.SESSION_S - 60
    (tmp_path / "devices.json").write_text(json.dumps(doc))
    assert rm.Devices(str(tmp_path / "devices.json")).listing() == []
