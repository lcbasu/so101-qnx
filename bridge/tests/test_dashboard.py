"""The console's HTTP handler over a socketpair: headers, JSON, SSE and errors."""

import asyncio
import json
import socket

from so101_bridge.dashboard import STATIC_DIR, Dashboard, sse_event

TIMEOUT_S = 2.0
SVG_NAMESPACE = "http://www.w3.org/2000/svg"
SNAPSHOT = {"screen": "live", "tag": {"tone": "ok", "text": "Live · 500 Hz"}}


async def exchange(dashboard, request, limit=None):
    """Send one raw request; return (head lines, body) of the response."""
    server_sock, client_sock = socket.socketpair()
    reader, writer = await asyncio.open_connection(sock=server_sock)
    handler = asyncio.ensure_future(dashboard.handle(reader, writer))
    client_reader, client_writer = await asyncio.open_connection(sock=client_sock)
    client_writer.write(request)
    await client_writer.drain()
    if limit is None:
        raw = await asyncio.wait_for(client_reader.read(), TIMEOUT_S)
        await asyncio.wait_for(handler, TIMEOUT_S)
    else:
        raw = await asyncio.wait_for(client_reader.readuntil(limit), TIMEOUT_S)
        client_writer.close()
        await asyncio.wait_for(handler, TIMEOUT_S)
    head, _, body = raw.partition(b"\r\n\r\n")
    return head.decode("ascii").split("\r\n"), body


def run(request, snapshot=SNAPSHOT, limit=None, **kwargs):
    dashboard = Dashboard(lambda: snapshot, **kwargs)
    return asyncio.run(exchange(dashboard, request, limit))


def header(lines, name):
    prefix = f"{name.lower()}: "
    for line in lines[1:]:
        if line.lower().startswith(prefix):
            return line[len(prefix) :]
    return None


def test_state_returns_the_snapshot_as_json():
    lines, body = run(b"GET /api/state HTTP/1.1\r\nHost: qnx-pi5.local:8101\r\n\r\n")
    assert lines[0] == "HTTP/1.1 200 OK"
    assert header(lines, "Content-Type") == "application/json"
    assert header(lines, "Cache-Control") == "no-store"
    assert header(lines, "X-Content-Type-Options") == "nosniff"
    assert int(header(lines, "Content-Length")) == len(body)
    assert json.loads(body) == SNAPSHOT


def test_stream_sends_sse_headers_and_events():
    request = b"GET /api/stream HTTP/1.1\r\nAccept: text/event-stream\r\n\r\n"
    lines, body = run(request, limit=b"}}\n\n", interval_s=0.01)
    assert lines[0] == "HTTP/1.1 200 OK"
    assert header(lines, "Content-Type") == "text/event-stream"
    assert header(lines, "Cache-Control") == "no-store"
    assert header(lines, "Content-Length") is None
    retry, _, event = body.partition(b"\n\n")
    assert retry == b"retry: 1000"
    assert event.startswith(b"data: ")
    assert json.loads(event[len(b"data: ") : -2]) == SNAPSHOT


def test_stream_slot_is_released_when_the_client_leaves():
    dashboard = Dashboard(lambda: SNAPSHOT, interval_s=0.01)
    request = b"GET /api/stream HTTP/1.1\r\n\r\n"
    asyncio.run(exchange(dashboard, request, limit=b"}}\n\n"))
    assert dashboard.open_streams == 0


def test_too_many_streams_get_503():
    lines, _ = run(b"GET /api/stream HTTP/1.1\r\n\r\n", max_streams=0)
    assert lines[0] == "HTTP/1.1 503 Service Unavailable"
    assert header(lines, "Retry-After") == "5"


def test_page_and_assets_are_served_with_their_types():
    expected = {
        b"/": "text/html; charset=utf-8",
        b"/app.css": "text/css; charset=utf-8",
        b"/app.js": "text/javascript; charset=utf-8",
    }
    for path, content_type in expected.items():
        lines, body = run(b"GET " + path + b" HTTP/1.1\r\n\r\n")
        assert lines[0] == "HTTP/1.1 200 OK", path
        assert header(lines, "Content-Type") == content_type
        name = "index.html" if path == b"/" else path.decode().lstrip("/")
        assert body == (STATIC_DIR / name).read_bytes()


def test_page_loads_nothing_from_the_network():
    for name in ("index.html", "app.css", "app.js"):
        text = (STATIC_DIR / name).read_text(encoding="utf-8").replace(SVG_NAMESPACE, "")
        assert "http://" not in text and "https://" not in text, name


def test_query_strings_are_ignored_for_routing():
    lines, _ = run(b"GET /api/state?x=1 HTTP/1.1\r\n\r\n")
    assert lines[0] == "HTTP/1.1 200 OK"


def test_unknown_path_is_404_with_a_hint():
    lines, body = run(b"GET /secrets HTTP/1.1\r\n\r\n")
    assert lines[0] == "HTTP/1.1 404 Not Found"
    assert body == b"No page at /secrets. Try / or /api/state.\n"


def test_other_methods_are_405():
    lines, _ = run(b"POST /api/state HTTP/1.1\r\nContent-Length: 0\r\n\r\n")
    assert lines[0] == "HTTP/1.1 405 Method Not Allowed"
    assert header(lines, "Allow") == "GET"


def test_garbage_request_is_400():
    lines, body = run(b"HELLO\r\n\r\n")
    assert lines[0] == "HTTP/1.1 400 Bad Request"
    assert body.startswith(b"bad request line")


def test_sse_event_is_one_compact_data_line():
    event = sse_event({"a": "x\ny", "b": [1, 2]})
    assert event == b'data: {"a":"x\\ny","b":[1,2]}\n\n'
