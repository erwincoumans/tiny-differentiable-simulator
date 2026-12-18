#!/usr/bin/env python3
"""Lightweight local dev server for the TDS WebGPU Path Tracer (zero dependencies).

Serves static files from src/visualizer/webgpu/ and provides a tiny /proxy?url=...
endpoint so local development can fetch original casual-effects.com archives
(which lack Access-Control-Allow-Origin headers) directly into the browser's
pure-JS ZIP/OBJ/MTL/glTF/EXR loaders and IndexedDB cache.
"""

import argparse
import hashlib
import http.server
import os
import socketserver
import sys
import urllib.parse
import urllib.request

WEBGPU_DIR = os.path.dirname(os.path.abspath(__file__))
ALLOWED_HOSTS = {"casual-effects.com", "boksajak.github.io"}
DL_CACHE_DIR = os.path.join(os.path.expanduser("~"), ".cache", "tinyopengl3", "webgpu-urls")


def fetch_upstream(url):
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme != "https" or parsed.hostname not in ALLOWED_HOSTS:
        raise ValueError(f"Host not allowed: {parsed.hostname}")

    os.makedirs(DL_CACHE_DIR, exist_ok=True)
    key = hashlib.sha256(url.encode("utf-8")).hexdigest()[:16] + "_" + os.path.basename(parsed.path)
    cached = os.path.join(DL_CACHE_DIR, key)
    if os.path.isfile(cached):
        return cached

    # Also reuse ~/.cache/tinyopengl3/casual-effects/cornell2026/* if already downloaded by pathtracer_demo.py
    demo_cache = os.path.join(os.path.expanduser("~"), ".cache", "tinyopengl3", "casual-effects")
    if parsed.hostname == "boksajak.github.io":
        local_hit = os.path.join(demo_cache, "cornell2026", os.path.basename(parsed.path))
        if os.path.isfile(local_hit):
            return local_hit

    req = urllib.request.Request(url, headers={"User-Agent": "tinyopengl3-webgpu", "Accept": "*/*"})
    tmp = cached + ".part"
    with urllib.request.urlopen(req) as resp, open(tmp, "wb") as out:
        while True:
            chunk = resp.read(1 << 18)
            if not chunk:
                break
            out.write(chunk)
    os.replace(tmp, cached)
    return cached


class DevProxyHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=WEBGPU_DIR, **kwargs)

    def log_message(self, fmt, *args):
        sys.stderr.write(f"[webgpu] {self.address_string()} - {fmt % args}\n")

    def do_GET(self):
        parsed = urllib.parse.urlsplit(self.path)
        if parsed.path == "/proxy":
            qs = urllib.parse.parse_qs(parsed.query)
            url = qs.get("url", [""])[0]
            try:
                local_file = fetch_upstream(url)
            except Exception as exc:
                self.send_error(502, f"Proxy fetch failed: {exc}")
                return
            size = os.path.getsize(local_file)
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(size))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            try:
                with open(local_file, "rb") as f:
                    while True:
                        chunk = f.read(1 << 18)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return

        super().do_GET()


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description="Local dev server + CORS proxy for TDS WebGPU Path Tracer.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    httpd = ThreadingHTTPServer((args.host, args.port), DevProxyHandler)
    print(f"TDS WebGPU Path Tracer serving at http://{args.host}:{args.port}/", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
