"""The console over HTTP: the page, a JSON snapshot and a Server-Sent Events stream.

Stdlib asyncio only and no external assets: the Pi may have no internet and a judge's laptop
may be offline. Only GET is served; anything else gets a clear 4xx. Routes:

    GET /             the page
    GET /app.css      its styles
    GET /app.js       its script
    GET /api/state    one JSON snapshot
    GET /api/stream   the same snapshot as Server-Sent Events, about 10 per second
"""

from __future__ import annotations

import asyncio
import contextlib
import json
from collections.abc import Callable
from http import HTTPStatus
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

STATIC_DIR = Path(__file__).resolve().parent / "static"
STATIC_ROUTES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.css": ("app.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
}
JSON_TYPE = "application/json"
SSE_TYPE = "text/event-stream"
TEXT_TYPE = "text/plain; charset=utf-8"
MAX_REQUEST_BYTES = 8192
REQUEST_TIMEOUT_S = 5.0
STREAM_INTERVAL_S = 0.1
STREAM_DRAIN_TIMEOUT_S = 2.0
STREAM_RETRY_MS = 1000
MAX_STREAMS = 16
SECURITY_HEADERS = (
    ("X-Content-Type-Options", "nosniff"),
    ("Referrer-Policy", "no-referrer"),
    (
        "Content-Security-Policy",
        "default-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
    ),
)
NO_STORE = (("Cache-Control", "no-store"),)

Snapshot = Callable[[], dict[str, Any]]


class RequestError(Exception):
    """A request the console cannot parse."""


def response(
    status: HTTPStatus,
    body: bytes,
    content_type: str,
    extra: tuple[tuple[str, str], ...] = (),
) -> bytes:
    """A complete HTTP/1.1 response that closes the connection."""
    lines = [
        f"HTTP/1.1 {status.value} {status.phrase}",
        f"Content-Type: {content_type}",
        f"Content-Length: {len(body)}",
        "Connection: close",
    ]
    lines += [f"{name}: {value}" for name, value in SECURITY_HEADERS + extra]
    return ("\r\n".join(lines) + "\r\n\r\n").encode("ascii") + body


def stream_head() -> bytes:
    """Headers that open a Server-Sent Events stream."""
    lines = [
        "HTTP/1.1 200 OK",
        f"Content-Type: {SSE_TYPE}",
        "Cache-Control: no-store",
        "Connection: close",
        "X-Accel-Buffering: no",
    ]
    lines += [f"{name}: {value}" for name, value in SECURITY_HEADERS]
    return ("\r\n".join(lines) + "\r\n\r\n").encode("ascii")


def sse_event(payload: dict[str, Any]) -> bytes:
    """One SSE ``data:`` event carrying compact JSON (JSON has no raw newlines)."""
    return f"data: {_json(payload)}\n\n".encode()


def _json(payload: dict[str, Any]) -> str:
    return json.dumps(payload, separators=(",", ":"), ensure_ascii=False)


async def read_request(reader: asyncio.StreamReader) -> tuple[str, str]:
    """The method and path of one request; raises RequestError when it is malformed."""
    try:
        head = await reader.readuntil(b"\r\n\r\n")
    except asyncio.IncompleteReadError as err:
        raise RequestError("the request ended before its headers did") from err
    except asyncio.LimitOverrunError as err:
        raise RequestError("the request headers are too large") from err
    if len(head) > MAX_REQUEST_BYTES:
        raise RequestError("the request headers are too large")
    request_line = head.split(b"\r\n", 1)[0].decode("latin-1")
    parts = request_line.split(" ")
    if len(parts) != 3 or not parts[2].startswith("HTTP/"):
        raise RequestError(f"bad request line {request_line[:80]!r}")
    return parts[0], urlsplit(parts[1]).path


class Dashboard:
    """Serves the console page and its live data."""

    def __init__(
        self,
        snapshot: Snapshot,
        static_dir: Path = STATIC_DIR,
        interval_s: float = STREAM_INTERVAL_S,
        max_streams: int = MAX_STREAMS,
    ) -> None:
        self._snapshot = snapshot
        self._interval_s = interval_s
        self._max_streams = max_streams
        self._streams = 0
        self._static = {
            route: ((static_dir / name).read_bytes(), content_type)
            for route, (name, content_type) in STATIC_ROUTES.items()
        }

    @property
    def open_streams(self) -> int:
        return self._streams

    async def handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            with contextlib.suppress(ConnectionError, asyncio.TimeoutError):
                await self._respond(reader, writer)
        finally:
            writer.close()
            with contextlib.suppress(OSError, asyncio.CancelledError):
                await writer.wait_closed()

    async def _respond(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            method, path = await asyncio.wait_for(read_request(reader), REQUEST_TIMEOUT_S)
        except RequestError as err:
            writer.write(response(HTTPStatus.BAD_REQUEST, f"{err}\n".encode(), TEXT_TYPE))
            await writer.drain()
            return
        if method != "GET":
            body = b"Only GET is served here.\n"
            allow = (("Allow", "GET"),)
            writer.write(response(HTTPStatus.METHOD_NOT_ALLOWED, body, TEXT_TYPE, allow))
        elif path == "/api/stream":
            await self._stream(writer)
            return
        elif path == "/api/state":
            body = _json(self._snapshot()).encode()
            writer.write(response(HTTPStatus.OK, body, JSON_TYPE, NO_STORE))
        elif path in self._static:
            body, content_type = self._static[path]
            writer.write(response(HTTPStatus.OK, body, content_type, NO_STORE))
        else:
            body = f"No page at {path}. Try / or /api/state.\n".encode()
            writer.write(response(HTTPStatus.NOT_FOUND, body, TEXT_TYPE))
        await writer.drain()

    async def _stream(self, writer: asyncio.StreamWriter) -> None:
        if self._streams >= self._max_streams:
            body = b"Too many open consoles; close one and reload.\n"
            retry = (("Retry-After", "5"),)
            writer.write(response(HTTPStatus.SERVICE_UNAVAILABLE, body, TEXT_TYPE, retry))
            await writer.drain()
            return
        self._streams += 1
        try:
            writer.write(stream_head() + f"retry: {STREAM_RETRY_MS}\n\n".encode())
            while not writer.is_closing():
                writer.write(sse_event(self._snapshot()))
                await asyncio.wait_for(writer.drain(), STREAM_DRAIN_TIMEOUT_S)
                await asyncio.sleep(self._interval_s)
        finally:
            self._streams -= 1
