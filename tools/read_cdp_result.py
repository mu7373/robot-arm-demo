#!/usr/bin/env python3
"""Read acceptance_test.html results from a local Chrome DevTools endpoint.

This helper deliberately uses only the Python standard library. It is useful on
machines where Playwright/Selenium are not installed. Start Chrome with a local
remote-debugging port, then run:

    python tools/read_cdp_result.py http://127.0.0.1:9222
"""

from __future__ import annotations

import base64
import json
import os
import socket
import struct
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path


def _read_exact(sock: socket.socket, count: int) -> bytes:
    chunks: list[bytes] = []
    remaining = count
    while remaining:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("WebSocket closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _connect(websocket_url: str) -> socket.socket:
    parsed = urllib.parse.urlparse(websocket_url)
    sock = socket.create_connection((parsed.hostname, parsed.port), timeout=10)
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    request = (
        f"GET {parsed.path} HTTP/1.1\r\n"
        f"Host: {parsed.hostname}:{parsed.port}\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n"
    )
    sock.sendall(request.encode("ascii"))
    response = b""
    while b"\r\n\r\n" not in response:
        response += sock.recv(4096)
    if not response.startswith(b"HTTP/1.1 101"):
        raise ConnectionError(response.decode("utf-8", errors="replace"))
    return sock


def _send_frame(sock: socket.socket, payload: bytes, opcode: int = 1) -> None:
    mask = os.urandom(4)
    length = len(payload)
    header = bytearray([0x80 | opcode])
    if length < 126:
        header.append(0x80 | length)
    elif length <= 0xFFFF:
        header.append(0x80 | 126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(0x80 | 127)
        header.extend(struct.pack("!Q", length))
    header.extend(mask)
    masked = bytes(byte ^ mask[i % 4] for i, byte in enumerate(payload))
    sock.sendall(bytes(header) + masked)


def _receive_text(sock: socket.socket) -> str | None:
    first, second = _read_exact(sock, 2)
    opcode = first & 0x0F
    length = second & 0x7F
    if length == 126:
        length = struct.unpack("!H", _read_exact(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", _read_exact(sock, 8))[0]
    mask = _read_exact(sock, 4) if second & 0x80 else None
    payload = _read_exact(sock, length)
    if mask:
        payload = bytes(byte ^ mask[i % 4] for i, byte in enumerate(payload))
    if opcode == 8:
        raise ConnectionError("WebSocket closed")
    if opcode == 9:
        _send_frame(sock, payload, opcode=10)
        return None
    if opcode != 1:
        return None
    return payload.decode("utf-8")


def _evaluate(sock: socket.socket, request_id: int) -> dict:
    expression = "({acceptance:window.__acceptance,runtimeErrors:window.__acceptanceRuntimeErrors})"
    message = {
        "id": request_id,
        "method": "Runtime.evaluate",
        "params": {"expression": expression, "returnByValue": True},
    }
    _send_frame(sock, json.dumps(message).encode("utf-8"))
    while True:
        text = _receive_text(sock)
        if text is None:
            continue
        response = json.loads(text)
        if response.get("id") == request_id:
            if "error" in response:
                raise RuntimeError(response["error"])
            return response["result"]["result"].get("value", {})


def _command(sock: socket.socket, request_id: int, method: str, params: dict | None = None) -> dict:
    message = {"id": request_id, "method": method, "params": params or {}}
    _send_frame(sock, json.dumps(message).encode("utf-8"))
    while True:
        text = _receive_text(sock)
        if text is None:
            continue
        response = json.loads(text)
        if response.get("id") == request_id:
            if "error" in response:
                raise RuntimeError(response["error"])
            return response.get("result", {})


def main() -> int:
    endpoint = (sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:9222").rstrip("/")
    pages = json.load(urllib.request.urlopen(endpoint + "/json/list", timeout=10))
    page = next((item for item in pages if item.get("url", "").endswith("/acceptance_test.html")), None)
    if not page:
        raise RuntimeError("acceptance_test.html tab not found")
    sock = _connect(page["webSocketDebuggerUrl"])
    try:
        if "--reload" in sys.argv[2:]:
            _send_frame(sock, json.dumps({"id": 1, "method": "Page.reload", "params": {"ignoreCache": True}}).encode("utf-8"))
            print("Reload requested")
            return 0
        deadline = time.monotonic() + 90
        request_id = 1
        result: dict = {}
        while time.monotonic() < deadline:
            result = _evaluate(sock, request_id)
            request_id += 1
            if result.get("acceptance", {}).get("done"):
                if "--output" in sys.argv[2:]:
                    flag_index = sys.argv.index("--output")
                    output_json = Path(sys.argv[flag_index + 1])
                    output_json.parent.mkdir(parents=True, exist_ok=True)
                    output_json.write_text(
                        json.dumps(result["acceptance"], ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8"
                    )
                if "--screenshot" in sys.argv[2:]:
                    flag_index = sys.argv.index("--screenshot")
                    output = Path(sys.argv[flag_index + 1])
                    metrics = _command(sock, request_id, "Page.getLayoutMetrics")
                    request_id += 1
                    size = metrics["cssContentSize"]
                    shot = _command(sock, request_id, "Page.captureScreenshot", {
                        "format": "png",
                        "fromSurface": True,
                        "captureBeyondViewport": True,
                        "clip": {
                            "x": 0, "y": 0,
                            "width": size["width"], "height": size["height"],
                            "scale": 1
                        }
                    })
                    output.parent.mkdir(parents=True, exist_ok=True)
                    output.write_bytes(base64.b64decode(shot["data"]))
                print(json.dumps(result, ensure_ascii=False, indent=2))
                return 0 if result["acceptance"].get("ok") else 1
            time.sleep(0.5)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        raise TimeoutError("acceptance tests did not finish within 90 seconds")
    finally:
        sock.close()


if __name__ == "__main__":
    raise SystemExit(main())
