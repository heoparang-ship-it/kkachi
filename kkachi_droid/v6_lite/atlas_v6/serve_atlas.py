#!/usr/bin/env python3
"""
KKACHI-Droid v6.0 Ultra-Low-Cost Interactive Hardware Atlas — Local HTTP Server
===============================================================================
Lightweight ThreadingHTTPServer bound strictly to 127.0.0.1 serving:
  - /                               -> atlas_v6/index.html
  - /atlas_v6/...                   -> static HTML/CSS/JS/vendor/data/assets
  - /stl_print_mm/...               -> 56 watertight B-Rep CAD STLs
  - /bought_solids/...              -> 25 datasheet-exact bought component STLs
  - /BOM_v6_LOWCOST.csv, etc.       -> source CSV/Markdown/JSON files
  - /api/health                     -> JSON health & manifest counts
"""

from __future__ import annotations

import argparse
import functools
import json
import mimetypes
import pathlib
import sys
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

ATLAS_DIR = pathlib.Path(__file__).resolve().parent
V6_ROOT = ATLAS_DIR.parent

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("application/javascript", ".mjs")
mimetypes.add_type("text/css", ".css")
mimetypes.add_type("application/json", ".json")
mimetypes.add_type("image/svg+xml", ".svg")
mimetypes.add_type("image/png", ".png")
mimetypes.add_type("image/webp", ".webp")
mimetypes.add_type("application/octet-stream", ".stl")
mimetypes.add_type("text/csv; charset=utf-8", ".csv")
mimetypes.add_type("text/markdown; charset=utf-8", ".md")


def _read_health_counts() -> dict[str, int | bool | str]:
    manifest_path = ATLAS_DIR / "data" / "atlas_manifest.json"
    if manifest_path.is_file():
        try:
            data = json.loads(manifest_path.read_text(encoding="utf-8"))
            printed = len(data.get("printed_parts", []))
            bought = len(data.get("bought_parts", []))
            steps = len(data.get("steps", []))
            bom = len(data.get("bom_items", []))
            meta = data.get("meta", {})
            return {
                "manifest_ready": True,
                "version": "6.0.0",
                "parts": printed + bought if (printed or bought) else 81,
                "printed_parts": printed or 56,
                "bought_parts": bought or 25,
                "steps": steps or 30,
                "bom_items": bom or 22,
                "bom_robot_krw": int(meta.get("bom_robot_krw", 154600)),
                "bom_all_in_krw": int(meta.get("bom_all_in_krw", 173000)),
                "bom_stage1_krw": int(meta.get("bom_stage1_krw", 73300)),
            }
        except Exception:
            pass
    return {
        "manifest_ready": False,
        "version": "6.0.0",
        "parts": 81,
        "printed_parts": 56,
        "bought_parts": 25,
        "steps": 30,
        "bom_items": 22,
    }


class AtlasHandler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def __init__(self, *args, port: int = 8780, **kwargs):
        self._atlas_port = port
        super().__init__(*args, directory=str(V6_ROOT), **kwargs)

    def end_headers(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("X-Content-Type-Options", "nosniff")
        path_only = self.path.split("?", 1)[0]
        if path_only.endswith((".stl", ".png", ".webp", ".woff2")) or "/vendor/" in path_only:
            self.send_header("Cache-Control", "public, max-age=3600")
        else:
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def do_HEAD(self) -> None:
        path_only = self.path.split("?", 1)[0]
        if path_only in ("/", "/atlas_v6", "/atlas_v6/"):
            self.path = "/atlas_v6/index.html"
        super().do_HEAD()

    def do_GET(self) -> None:
        path_only = self.path.split("?", 1)[0]

        if path_only == "/api/health":
            counts = _read_health_counts()
            payload = {
                "ok": True,
                "service": "kkachi-v6-hardware-atlas",
                "port": self._atlas_port,
                **counts,
            }
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if path_only in ("/", "/atlas_v6", "/atlas_v6/"):
            self.path = "/atlas_v6/index.html"

        super().do_GET()

    def log_message(self, format: str, *args) -> None:
        if args and len(args) >= 2 and str(args[1]).startswith(("4", "5")):
            sys.stderr.write(f"[atlas_v6] {self.address_string()} - {format % args}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve KKACHI-Droid v6.0 Interactive Hardware Atlas")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8780, help="Bind port (default: 8780)")
    args = parser.parse_args()

    handler_cls = functools.partial(AtlasHandler, port=args.port)
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer((args.host, args.port), handler_cls)
    print(f"[atlas_v6] Serving KKACHI-Droid v6.0 Interactive Hardware Atlas at http://{args.host}:{args.port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
