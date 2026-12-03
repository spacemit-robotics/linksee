# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Read-only browser view of the current Linksee camera and grasp plan."""

from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from urllib.parse import urlsplit


PAGE = """<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Linksee 相机监看</title>
<style>
  :root { color-scheme: dark; font-family: system-ui, "Noto Sans CJK SC", sans-serif;
          background: #101512; color: #f0f4f1; }
  * { box-sizing: border-box; }
  body { margin: 0; }
  main { width: min(100% - 32px, 1140px); margin: 0 auto; padding: 30px 0 48px; }
  header, .row { display: flex; align-items: baseline; justify-content: space-between;
                 gap: 12px; flex-wrap: wrap; }
  header { border-bottom: 1px solid #334039; margin-bottom: 24px; }
  h1 { font-size: clamp(1.4rem, 4vw, 2rem); margin: 0 0 14px; }
  h2 { font-size: 1rem; margin: 0; }
  .state { font-size: .9rem; color: #b3c3b9; font-variant-numeric: tabular-nums; }
  .state[data-live="true"] { color: #88deb1; }
  section { margin-bottom: 24px; }
  .row { margin: 0 0 8px; }
  figure { margin: 0; background: #171e1a; border: 1px solid #334039;
           border-radius: 10px; overflow: hidden; }
  img { width: 100%; display: block; }
  [hidden] { display: none; }
  .empty { margin: 0; min-height: 76px; display: grid; place-items: center;
           padding: 18px; color: #b3c3b9; text-align: center; }
  .empty[hidden] { display: none; }
</style>
<body><main>
  <header>
    <h1>Linksee 相机监看</h1>
    <span id="status" class="state" role="status">等待相机</span>
  </header>
  <section aria-labelledby="live-title">
    <div class="row"><h2 id="live-title">实时画面</h2><span class="state">彩色 · 对齐深度</span></div>
    <figure>
      <p class="empty" id="live-empty">等待第一组 RGB-D 帧</p>
      <img id="live" alt="彩色和对齐深度的实时画面" hidden>
    </figure>
  </section>
  <section aria-labelledby="plan-title">
    <div class="row"><h2 id="plan-title">最近一次抓取规划</h2>
      <span class="state">蓝线为长轴，红线为排除截面，绿线为选中截面，十字为固定爪落点</span></div>
    <figure>
      <p class="empty" id="plan-empty">抓取程序生成规划后显示</p>
      <img id="plan" alt="规划时刻的彩色、深度与抓取点" hidden>
    </figure>
  </section>
</main>
<script>
  const status = document.getElementById("status");
  const live = document.getElementById("live");
  const plan = document.getElementById("plan");
  let connected = false;
  let planVersion = "";
  live.onload = () => {
    live.hidden = false;
    document.getElementById("live-empty").hidden = true;
  };
  live.onerror = () => { connected = false; live.removeAttribute("src"); };
  plan.onload = () => {
    plan.hidden = false;
    document.getElementById("plan-empty").hidden = true;
  };
  async function refresh() {
    try {
      const response = await fetch("/status", {cache: "no-store", signal: AbortSignal.timeout(3000)});
      const info = await response.json();
      status.dataset.live = info.fresh;
      status.textContent = info.fresh ? "直播中" : info.has_frame ? "画面暂停" : "等待相机";
      if (!info.fresh) connected = false;
      if (!connected && info.fresh) {
        connected = true;
        live.src = "/stream?t=" + Date.now();
      }
      if (info.plan_version && info.plan_version !== planVersion) {
        planVersion = info.plan_version;
        plan.src = "/plan.jpg?v=" + planVersion;
      } else if (!info.plan_version && planVersion) {
        planVersion = "";
        plan.hidden = true;
        plan.removeAttribute("src");
        document.getElementById("plan-empty").hidden = false;
      }
    } catch {
      status.dataset.live = false;
      status.textContent = "连接中断";
      connected = false;
    } finally {
      window.setTimeout(refresh, 1000);
    }
  }
  refresh();
</script>
</body></html>
"""


class CameraViewServer(ThreadingHTTPServer):
    def __init__(self, address, directory):
        super().__init__(address, CameraViewHandler)
        self.directory = directory
        self.finished = threading.Event()
        self.clients = threading.BoundedSemaphore(12)
        self.streams = threading.BoundedSemaphore(4)

    def process_request(self, request, address):
        if not self.clients.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, address)
        except BaseException:
            self.clients.release()
            raise

    def process_request_thread(self, request, address):
        try:
            request.settimeout(2)
            super().process_request_thread(request, address)
        finally:
            self.clients.release()


class CameraViewHandler(BaseHTTPRequestHandler):
    def log_message(self, *_args):
        pass

    def do_GET(self):
        route = urlsplit(self.path).path
        directory = self.server.directory
        if route == "/":
            self.respond("text/html; charset=utf-8", PAGE.encode())
        elif route == "/status":
            live = directory.joinpath("live.jpg")
            plan = directory.joinpath("plan.jpg")
            last_frame = file_timestamp(live)
            self.respond("application/json", json.dumps({
                "has_frame": last_frame != 0,
                "fresh": last_frame != 0 and time.time_ns() - last_frame < 2_500_000_000,
                "plan_version": str(file_timestamp(plan) or ""),
            }).encode())
        elif route == "/plan.jpg":
            try:
                jpeg = directory.joinpath("plan.jpg").read_bytes()
            except FileNotFoundError:
                self.send_error(404)
            else:
                self.respond("image/jpeg", jpeg)
        elif route == "/stream":
            if not self.server.streams.acquire(blocking=False):
                self.send_error(503)
                return
            try:
                self.stream(directory / "live.jpg")
            except (ConnectionError, TimeoutError):
                pass
            finally:
                self.server.streams.release()
        else:
            self.send_error(404)

    def headers_for(self, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")

    def respond(self, content_type, body):
        self.headers_for(content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def stream(self, path):
        self.headers_for("multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        previous = 0
        last_write = time.monotonic()
        while not self.server.finished.is_set() and time.monotonic() - last_write < 15:
            version = file_timestamp(path)
            if version and version != previous:
                with path.open("rb") as image:
                    version = os.fstat(image.fileno()).st_mtime_ns
                    frame = image.read()
                part = (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                        str(len(frame)).encode() + b"\r\n\r\n")
                self.wfile.write(part + frame + b"\r\n")
                previous = version
                last_write = time.monotonic()
            self.server.finished.wait(0.04)


def file_timestamp(path):
    try:
        return path.stat().st_mtime_ns
    except FileNotFoundError:
        return 0


@contextmanager
def serve_camera_view(host, port):
    shared_memory = "/dev/shm" if os.access("/dev/shm", os.W_OK) else None
    with tempfile.TemporaryDirectory(prefix="linksee-view-", dir=shared_memory) as directory:
        with CameraViewServer((host, port), Path(directory)) as server:
            service = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1})
            service.start()
            try:
                yield directory, server.server_port
            finally:
                server.finished.set()
                server.shutdown()
                service.join()
