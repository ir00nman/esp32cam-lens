#!/usr/bin/env python3
"""Simple local HTTP server for ESP32 Lens PWA.

Use with Android Chrome via USB port forwarding:
  adb reverse tcp:8080 tcp:8080
Then open http://localhost:8080 in Chrome on your phone (secure context for Web Bluetooth).
Or deploy the `web/` folder to GitHub Pages / Cloudflare Pages for permanent HTTPS access.
"""

import http.server
import os
import socketserver
import sys

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=WEB_DIR, **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()


if __name__ == "__main__":
    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer(("127.0.0.1", PORT), Handler) as httpd:
        print(f"ESP32 Lens PWA -> http://localhost:{PORT}")
        print(f"Android USB:      adb reverse tcp:{PORT} tcp:{PORT}")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
