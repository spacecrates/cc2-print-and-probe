#!/usr/bin/env python3
"""
Optional Seamless Calibration Pin Slicer via PancakeSlicer HTTP API.

Slices `models/cc2_pin_r25.stl` (or `--stl <path>`) against a running PancakeSlicer
instance (`--url http://127.0.0.1:6868`) with metrology-grade seam-elimination overrides:
  - Contour scarf joint (`seam_slope_type = "external"`, `seam_position = "random"`)
  - `precise_outer_wall = "1"`, `precise_z_height = "1"`
  - `layer_height = "0.12"`, `wall_loops = "6"`, `sparse_infill_density = "100%"` (with `--solid-pin`)

Note: You can also slice `models/cc2_pin_r25.stl` directly in OrcaSlicer, ElegooSlicer, or
the PancakeSlicer Web UI using the settings documented in README.md — this script is purely
an optional headless automation helper.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import secrets
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
MODELS_DIR = ROOT_DIR / "models"
GCODE_DIR = ROOT_DIR / "gcode"

DEFAULT_PROCESS_OVERRIDES = {
    "bottom_shell_layers": "4",
    "brim_type": "no_brim",
    "enable_support": "0",
    "layer_height": "0.12",
    "nonplanar_mode": "off",
    "outer_wall_speed": "60",
    "precise_outer_wall": "1",
    "precise_z_height": "1",
    "seam_gap": "12%",
    "seam_position": "random",
    "seam_slope_conditional": "0",
    "seam_slope_inner_walls": "1",
    "seam_slope_min_length": "8",
    "seam_slope_start_height": "10%",
    "seam_slope_steps": "10",
    "seam_slope_type": "external",
    "skirt_loops": "0",
    "sparse_infill_density": "35%",
    "sparse_infill_pattern": "cubic",
    "top_shell_layers": "7",
    "wall_loops": "4",
    "wave_overhangs": "0",
    "wipe_inward": "1",
    "wipe_inward_distance": "50%",
    "wipe_on_loops": "1",
}


def _multipart_form(fields: dict[str, str]) -> tuple[bytes, str]:
    boundary = f"----cc2PinBoundary{secrets.token_hex(12)}"
    chunks = []
    for k, v in fields.items():
        chunks.append(f"--{boundary}\r\nContent-Disposition: form-data; name=\"{k}\"\r\n\r\n{v}\r\n".encode("utf-8"))
    chunks.append(f"--{boundary}--\r\n".encode("utf-8"))
    return b"".join(chunks), f"multipart/form-data; boundary={boundary}"


def slice_stl(
    stl_path: Path,
    out_gcode: Path,
    base_url: str,
    bearer_token: str,
    printer_id: str,
    filament_id: str,
    slot_id: str,
    print_id: str,
    nozzle_temp: int | None = 210,
    solid_pin: bool = True,
) -> None:
    parsed = urllib.parse.urlparse(base_url)
    if parsed.scheme not in ("http", "https"):
        raise ValueError(f"Unsupported PancakeSlicer URL scheme: {parsed.scheme!r} (expected http or https)")
    if parsed.scheme == "http" and bearer_token and parsed.hostname not in ("127.0.0.1", "localhost", "::1"):
        print(f"Warning: sending bearer token over unencrypted http:// to {parsed.hostname}", file=sys.stderr)
    base = base_url.rstrip("/")
    auth = {"Authorization": f"Bearer {bearer_token}"} if bearer_token else {}
    stl_bytes = stl_path.read_bytes()
    sha = hashlib.sha256(stl_bytes).hexdigest()

    # 1. Upload STL blob
    req_blob = urllib.request.Request(
        f"{base}/api/blobs/{sha}",
        data=stl_bytes,
        headers={**auth, "Content-Type": "application/octet-stream"},
        method="PUT",
    )
    with urllib.request.urlopen(req_blob, timeout=30) as r:
        if r.status not in (200, 201, 204):
            raise RuntimeError(f"PUT /api/blobs failed: HTTP {r.status}")

    # 2. Submit slice job
    proc_overrides = dict(DEFAULT_PROCESS_OVERRIDES)
    if solid_pin:
        proc_overrides.update({
            "wall_loops": "6",
            "sparse_infill_density": "100%",
            "sparse_infill_pattern": "rectilinear",
            "outer_wall_speed": "45",
            "inner_wall_speed": "60",
        })
    project_cfg: dict = {"process": proc_overrides}
    if nozzle_temp is not None:
        t_str = str(int(nozzle_temp))
        project_cfg["filament"] = {
            "nozzle_temperature": [t_str],
            "nozzle_temperature_initial_layer": [t_str],
        }

    library_payload = {
        "printer": printer_id,
        "filaments": [filament_id],
        "slots": [slot_id],
        "print": print_id,
        "layerHeight": 0,
        "project": project_cfg,
        "usedSlots": [1],
    }
    body, content_type = _multipart_form({
        "files": json.dumps([{"name": stl_path.name, "sha256": sha}]),
        "library": json.dumps(library_payload),
    })
    req_job = urllib.request.Request(
        f"{base}/api/jobs",
        data=body,
        headers={**auth, "Content-Type": content_type},
        method="POST",
    )
    with urllib.request.urlopen(req_job, timeout=30) as r:
        job = json.loads(r.read().decode("utf-8"))
    job_id = job["id"]
    print(f"Submitted PancakeSlicer job: {job_id}", file=sys.stderr)

    # 3. Poll until done & download G-code
    for _ in range(120):
        time.sleep(0.5)
        req_st = urllib.request.Request(f"{base}/api/jobs/{job_id}", headers=auth)
        with urllib.request.urlopen(req_st, timeout=15) as r:
            st = json.loads(r.read().decode("utf-8"))
        state = st.get("state") or st.get("lifecycle_state")
        if state == "done":
            req_dl = urllib.request.Request(f"{base}/api/jobs/{job_id}/download", headers=auth)
            with urllib.request.urlopen(req_dl, timeout=60) as r:
                gcode_text = r.read().decode("utf-8", errors="ignore")
            if nozzle_temp is not None:
                t_int = int(nozzle_temp)
                gcode_text = re.sub(
                    r"(?m)^((?:M104|M109)\s+S)(?:1[89]\d|2\d\d)(\b.*)$",
                    lambda m: f"{m.group(1)}{t_int}{m.group(2)}",
                    gcode_text,
                )
                gcode_text = re.sub(
                    r"(?m)^(M6211\b[^\n]*)",
                    lambda m: re.sub(r"([QRS])(?:1[89]\d|2\d\d)\b", rf"\g<1>{t_int}", m.group(1)),
                    gcode_text,
                )
            out_gcode.parent.mkdir(parents=True, exist_ok=True)
            out_gcode.write_text(gcode_text, encoding="utf-8")
            print(f"Sliced stylus: {out_gcode} ({out_gcode.stat().st_size / 1024:.1f} KB, nozzle_temp={nozzle_temp} C)")
            return
        if state in ("error", "failed"):
            raise RuntimeError(f"PancakeSlicer job failed: {st}")
    raise TimeoutError("Timed out waiting for PancakeSlicer slice job.")


def main() -> int:
    parser = argparse.ArgumentParser(description="Slice CC2 calibration stylus via PancakeSlicer HTTP API.")
    parser.add_argument("--stl", type=Path, default=MODELS_DIR / "cc2_pin_r25.stl", help="Input STL path")
    parser.add_argument("--out", type=Path, default=GCODE_DIR / "cc2_pin_r25_base.gcode", help="Output G-code path")
    parser.add_argument("--url", default=os.environ.get("PANCAKESLICER_URL", "http://127.0.0.1:6868"), help="PancakeSlicer base URL")
    parser.add_argument("--printer-id", required=True, help="PancakeSlicer printer profile ID")
    parser.add_argument("--filament-id", required=True, help="PancakeSlicer filament profile ID")
    parser.add_argument("--slot-id", required=True, help="PancakeSlicer filament slot ID")
    parser.add_argument("--print-id", required=True, help="PancakeSlicer print process profile ID")
    parser.add_argument("--nozzle-temp", type=int, default=210, help="Active PLA nozzle temperature in C (default 210)")
    parser.add_argument("--solid-pin", action="store_true", help="Use 6 walls + 100%% infill for straight pin")
    args = parser.parse_args()

    token = os.environ.get("ORCA_WEB_BEARER_TOKEN", "")
    slice_stl(
        args.stl,
        args.out,
        base_url=args.url,
        bearer_token=token,
        printer_id=args.printer_id,
        filament_id=args.filament_id,
        slot_id=args.slot_id,
        print_id=args.print_id,
        nozzle_temp=args.nozzle_temp,
        solid_pin=args.solid_pin,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
