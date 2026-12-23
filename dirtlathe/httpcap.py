"""A web server that takes only so many connections at a time.

The live map (`dirtlathe monitor`) and the console (`dirtlathe ui`) answer each connection in a thread of its own.
With no limit, anybody who could reach the port could hold a thread, a socket and their memory for each connection
opened and left open: 200 viewers that stalled held 200 threads until they went away. The count is kept here, and
what comes past it is told so at once and closed. How long one connection may say or take nothing is the handler's
own `timeout` (see `monitor.serve` and `ui.make_server`).
"""
from __future__ import annotations

import contextlib
import threading
from http.server import ThreadingHTTPServer
from typing import Any

MAX_CONNECTIONS = 64      # at a time, on one listener: a site has a handful of screens and phones, not hundreds
REFUSE_S = 1.0            # how long the refusal may take to send, before the connection is closed anyway
BUSY = (b"HTTP/1.1 503 Service Unavailable\r\nContent-Type: text/plain\r\nContent-Length: 21\r\nRetry-After: 5\r\n"
        b"Connection: close\r\n\r\ntoo many connections\n")


class CappedServer(ThreadingHTTPServer):
    """A threading HTTP server with at most `limit` connections being answered at a time."""

    daemon_threads = True                         # a stuck connection never keeps the program from quitting
    limit = MAX_CONNECTIONS

    def __init__(self, *a: Any, **k: Any):
        """As `ThreadingHTTPServer`."""
        self.open_now = 0                         # connections being answered
        self.refused = 0                          # connections turned away since the start
        self.counting = threading.Lock()
        super().__init__(*a, **k)

    def process_request(self, request: Any, client_address: Any) -> None:
        """Answer the connection in a thread of its own, or, with `limit` of them open, refuse it here and now.

        This runs on the one thread that accepts connections, so the refusal must not wait for anybody: it is a few
        bytes into the socket's buffer, given `REFUSE_S` at most, and the connection is closed whether they went or
        not. (On the console's encrypted listener they are not what the phone expects, and it sees a failed
        connection: that listener cannot say more without a handshake, which would be a thread again.)"""
        with self.counting:
            full = self.open_now >= self.limit
            self.open_now += not full
            self.refused += full
        if not full:
            try:
                super().process_request(request, client_address)
            except BaseException:                 # no thread could be started: the place is given back
                with self.counting:
                    self.open_now -= 1
                raise
            return
        with contextlib.suppress(OSError):
            request.settimeout(REFUSE_S)
            request.sendall(BUSY)
        self.shutdown_request(request)

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        """Answer one connection, and give its place back however that ends."""
        try:
            super().process_request_thread(request, client_address)
        finally:
            with self.counting:
                self.open_now -= 1

    def handle_error(self, request: Any, client_address: Any) -> None:
        """A connection that broke or stalled (any `OSError`, a timeout among them) is nothing to report: the default
        prints a traceback for each. Anything else is a fault of ours, and is printed as before."""
        import sys
        if not isinstance(sys.exc_info()[1], OSError):
            super().handle_error(request, client_address)
