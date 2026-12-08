#!/usr/bin/env python3
"""
Upload a .gcode file to an Elegoo Centauri Carbon 2 (CC2) via single-shot PUT /upload.

Workaround for chunked uploads hitting the CC2 firmware's strict PUT /upload HTTP 429
rate limit (~3 requests / 5 s) on files larger than ~3 MB.

Reads printer host and LAN Access Code from CLI flags, CC2_HOST / CC2_TOKEN env vars,
an optional local .env file, or interactive prompt (never stored in this repository).
Does NOT auto-start the print — start from the CC2 touchscreen or MQTT Method 1020.
"""

from __future__ import annotations

import argparse
import getpass
import hashlib
import os
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent


def load_env_file(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    if not path.is_file():
        return out
    for raw in path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        k, v = s.split("=", 1)
        out[k.strip()] = v.strip().strip('"').strip("'")
    return out


def upload_file(gcode_path: Path, host: str, token: str) -> None:
    data = gcode_path.read_bytes()
    size = len(data)
    digest = hashlib.md5(data).hexdigest()
    filename = gcode_path.name

    req = urllib.request.Request(
        f"http://{host}/upload",
        data=data,
        headers={
            "Content-Type": "application/octet-stream",
            "Content-Length": str(size),
            "Content-Range": f"bytes 0-{size - 1}/{size}",
            "X-File-Name": filename,
            "X-File-MD5": digest,
            "X-Token": token,
        },
        method="PUT",
    )
    t0 = time.monotonic()
    with urllib.request.urlopen(req, timeout=60) as resp:
        body = resp.read().decode("utf-8", errors="ignore").strip()
        elapsed = (time.monotonic() - t0) * 1000
        print(f"Uploaded {filename} ({size / (1024 * 1024):.2f} MB) to {host} in {elapsed:.0f} ms -> HTTP {resp.status}: {body}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Upload G-code to Elegoo Centauri Carbon 2 via single-shot HTTP PUT.")
    parser.add_argument("gcode", type=Path, help="Path to .gcode file")
    parser.add_argument("--host", default=None, help="CC2 IPv4 address (or set CC2_HOST)")
    parser.add_argument("--env-file", type=Path, default=ROOT_DIR / ".env", help="Optional .env file")
    args = parser.parse_args()

    if not args.gcode.is_file():
        print(f"File not found: {args.gcode}", file=sys.stderr)
        return 1

    env = load_env_file(args.env_file)
    host = args.host or os.environ.get("CC2_HOST") or env.get("CC2_HOST")
    if not host:
        print("Error: CC2 host IP required (pass --host or set CC2_HOST).", file=sys.stderr)
        return 2
    token = os.environ.get("CC2_TOKEN") or env.get("CC2_TOKEN") or getpass.getpass(f"CC2 LAN Access Code for {host}: ")

    try:
        upload_file(args.gcode, host, token)
        return 0
    except urllib.error.HTTPError as e:
        print(f"Upload failed: HTTP {e.code} {e.read().decode('utf-8', errors='ignore').strip()}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
