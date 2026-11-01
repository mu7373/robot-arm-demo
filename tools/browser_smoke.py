#!/usr/bin/env python3
"""Smoke-test the three WebGL entry pages through Chrome DevTools Protocol.

Chrome must already be listening on a local DevTools endpoint. The script uses
only the Python standard library, captures page exceptions/console errors,
reloads the main page once, and writes PNG/JSON evidence.
"""

from __future__ import annotations

import base64
import json
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

from read_cdp_result import _connect, _receive_text, _send_frame


class CDP:
    def __init__(self, websocket_url: str):
        self.sock = _connect(websocket_url)
        self.next_id = 1
        self.errors: list[str] = []

    def close(self) -> None:
        self.sock.close()

    def _event(self, message: dict) -> None:
        method = message.get("method")
        params = message.get("params", {})
        if method == "Runtime.exceptionThrown":
            details = params.get("exceptionDetails", {})
            error = details.get("exception", {}).get("description") or details.get("text") or "Runtime exception"
            self.errors.append(error)
        elif method == "Runtime.consoleAPICalled" and params.get("type") == "error":
            values = [str(arg.get("value") or arg.get("description") or "") for arg in params.get("args", [])]
            self.errors.append("console.error: " + " ".join(values))
        elif method == "Log.entryAdded" and params.get("entry", {}).get("level") == "error":
            entry = params["entry"]
            # Browser-internal GPU/platform logs are not page console errors. Log.entryAdded
            # for the page carries a URL or source such as javascript/network.
            if entry.get("source") in {"javascript", "network", "console-api"}:
                self.errors.append(f"{entry.get('source')}: {entry.get('text', '')}")

    def command(self, method: str, params: dict | None = None) -> dict:
        request_id = self.next_id
        self.next_id += 1
        payload = {"id": request_id, "method": method, "params": params or {}}
        _send_frame(self.sock, json.dumps(payload).encode("utf-8"))
        while True:
            text = _receive_text(self.sock)
            if text is None:
                continue
            message = json.loads(text)
            if message.get("id") == request_id:
                if "error" in message:
                    raise RuntimeError(message["error"])
                return message.get("result", {})
            self._event(message)

    def evaluate(self, expression: str):
        result = self.command("Runtime.evaluate", {
            "expression": expression,
            "returnByValue": True,
            "awaitPromise": True,
        })["result"]
        if result.get("subtype") == "error":
            raise RuntimeError(result.get("description", "evaluation failed"))
        return result.get("value")


def new_page(endpoint: str) -> dict:
    request = urllib.request.Request(endpoint + "/json/new?about%3Ablank", method="PUT")
    return json.load(urllib.request.urlopen(request, timeout=10))


def wait_for(session: CDP, expression: str, timeout: float = 30) -> object:
    deadline = time.monotonic() + timeout
    value = None
    while time.monotonic() < deadline:
        value = session.evaluate(expression)
        if value:
            return value
        time.sleep(0.25)
    raise TimeoutError(f"readiness expression timed out; last value={value!r}")


def capture(session: CDP, output: Path) -> None:
    shot = session.command("Page.captureScreenshot", {
        "format": "png", "fromSurface": True, "captureBeyondViewport": False
    })
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(base64.b64decode(shot["data"]))


def run_page(endpoint: str, base_url: str, config: dict, evidence_dir: Path) -> dict:
    page = new_page(endpoint)
    session = CDP(page["webSocketDebuggerUrl"])
    started = time.monotonic()
    try:
        session.command("Page.enable")
        session.command("Runtime.enable")
        session.command("Log.enable")
        session.command("Emulation.setDeviceMetricsOverride", {
            "width": 1920, "height": 1080, "deviceScaleFactor": 1, "mobile": False
        })
        url = base_url.rstrip("/") + "/" + config["path"]
        session.command("Page.navigate", {"url": url})
        wait_for(session, config["ready"])
        if config.get("action"):
            session.evaluate(config["action"])
            wait_for(session, config["after_action"])
        if config.get("reload"):
            session.command("Page.reload", {"ignoreCache": True})
            wait_for(session, config["ready"])
        # Flush queued page events before deciding whether the console was clean.
        time.sleep(0.5)
        state = session.evaluate(config["state"])
        capture(session, evidence_dir / config["screenshot"])
        if session.errors:
            raise RuntimeError("\n".join(session.errors))
        return {
            "name": config["name"], "url": url, "status": "PASS",
            "state": state, "consoleErrors": [],
            "elapsedMs": round((time.monotonic() - started) * 1000, 1),
            "screenshot": config["screenshot"],
        }
    except Exception as error:  # keep the remaining page checks running
        return {
            "name": config["name"], "url": base_url.rstrip("/") + "/" + config["path"],
            "status": "FAIL", "error": str(error), "consoleErrors": session.errors,
            "elapsedMs": round((time.monotonic() - started) * 1000, 1),
        }
    finally:
        try:
            session.command("Page.close")
        except Exception:
            pass
        session.close()


def main() -> int:
    endpoint = (sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:9223").rstrip("/")
    base_url = sys.argv[2] if len(sys.argv) > 2 else "http://127.0.0.1:8123"
    evidence_dir = Path(sys.argv[3] if len(sys.argv) > 3 else "report/evidence")
    configs = [
        {
            "name": "主示教器", "path": "index.html", "screenshot": "A01_pendant.png", "reload": True,
            "ready": "window.robotController && document.querySelector('#status')?.textContent.startsWith('模型已加载')",
            "state": "({status:document.querySelector('#status').textContent,joints:window.robotController.joints.length,canvas:document.querySelectorAll('#stage canvas').length,panel:!!window.pendant})",
        },
        {
            "name": "分析工作台", "path": "analysis_test.html", "screenshot": "C01_analysis_workbench.png",
            "ready": "document.readyState === 'complete' && !!document.querySelector('#btnLoad') && !!document.querySelector('#view canvas')",
            "action": "document.querySelector('#btnLoad').click()",
            "after_action": "document.querySelector('#kJoints')?.textContent.includes('5') && !document.querySelector('#btnLoad').disabled",
            "state": "({joints:document.querySelector('#kJoints').textContent,tcp:document.querySelector('#kTCP').textContent,axis:document.querySelector('#kAxis').textContent,canvas:document.querySelectorAll('canvas').length})",
        },
        {
            "name": "标定工作台", "path": "calibration_test.html", "screenshot": "A02_calibration.png",
            "ready": "!!window.calibration && !!window.view && !!document.querySelector('#panel .pd-root') && !!document.querySelector('#cal .cp-root')",
            "state": "({joints:window.view.joints.length,rigOk:window.view.checkRig().every(row=>row['正常']),pendant:!!window.pendant,calibration:!!window.calibration,canvas:document.querySelectorAll('#stage canvas').length})",
        },
    ]
    report = {
        "title": "页面加载与控制台冒烟测试",
        "generatedAt": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "pages": [run_page(endpoint, base_url, config, evidence_dir) for config in configs],
    }
    report["pass"] = sum(page["status"] == "PASS" for page in report["pages"])
    report["fail"] = sum(page["status"] == "FAIL" for page in report["pages"])
    report["ok"] = report["fail"] == 0
    evidence_dir.mkdir(parents=True, exist_ok=True)
    (evidence_dir / "browser-smoke-results.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
