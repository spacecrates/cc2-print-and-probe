#!/usr/bin/env python3
"""
Step 3a: Read-Only Live MQTT Probe Capture Listener for CC2 Print-and-Probe Profiler.

Subscribes to `elegoo/<serial>/api_status` (strictly read-only — never publishes commands)
while a Step 2 `cc2_print_and_probe_<mode>.gcode` job runs on the Elegoo Centauri Carbon 2.

How it matches each probe point cleanly:
  1. Ignores all Phase 1 stylus-printing moves (Z <= 22 mm while nozzle target > 0).
  2. Arms Phase 3 capture once it observes Phase 2 lift (Z >= safe_z - 1.0 and nozzle_target == 0).
  3. Steps sequentially through `plan["points"]`: when the toolhead visits the next expected
     (bed_x, bed_y) within +/-0.6 mm and descends below `start_z - 0.5 mm`, it tracks all
     low-Z readings at that spot and commits the final settled Z_hit once the head lifts back
     above `start_z + 1.0 mm` (or moves to the next point / parks at Z >= 50 mm).
  4. Writes the capture JSON incrementally after every single point so zero data is lost
     even if interrupted mid-scan.

Credentials:
  - Reads `CC2_HOST` / `CC2_TOKEN` / `CC2_SERIAL` from CLI flags, environment variables,
    an optional `.env` file (`--env-file`, never committed), or an optional OrcaSlicer
    machine preset JSON (`--orca-preset`).

Dependencies:
  - `aiomqtt` (`pip install aiomqtt`).
"""

from __future__ import annotations

import argparse
import asyncio
import datetime as dt
import getpass
import json
import math
import os
import secrets
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT_DIR / "data"

XY_MATCH_TOL_MM = 0.65


def load_env_file(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    if not path.is_file():
        return out
    for raw in path.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        k, v = s.split("=", 1)
        v = v.strip()
        if len(v) >= 2 and v[0] == v[-1] and v[0] in ("'", '"'):
            v = v[1:-1]
        out[k.strip()] = v
    return out


def read_orca_preset(preset_path: Path | None) -> tuple[str | None, str | None]:
    if not preset_path or not preset_path.is_file():
        return None, None
    try:
        cfg = json.loads(preset_path.read_text(encoding="utf-8"))
        return cfg.get("print_host"), cfg.get("printhost_apikey")
    except Exception:
        return None, None


def fetch_serial(host: str, token: str) -> str:
    url = f"http://{host}/system/info?" + urllib.parse.urlencode({"X-Token": token})
    try:
        with urllib.request.urlopen(url, timeout=8.0) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except urllib.error.URLError as e:
        # Scrub URL/query string so X-Token can never appear in tracebacks or logs
        code = getattr(e, "code", None)
        reason = getattr(e, "reason", "connection error")
        raise RuntimeError(f"Failed to query http://{host}/system/info ({code or reason})") from None
    sn = str((data.get("system_info") or {}).get("sn", "")).strip()
    if not sn:
        raise RuntimeError(f"Could not read CC2 serial from {host}/system/info")
    return sn


class ProbeStreamMatcher:
    """Stateful sequential matcher turning delta MQTT api_status packets into probe hits."""

    def __init__(self, plan_doc: dict, out_path: Path, already_armed: bool = False):
        self.plan_doc = plan_doc
        self.points = plan_doc["points"]
        self.out_path = out_path
        self.safe_z = float(plan_doc["probe_settings"]["safe_travel_z_mm"])

        self.armed = already_armed
        self.seen_print_top = already_armed
        self.idx = 0
        self.pos = {"x": None, "y": None, "z": None}
        self.nozzle_temp: float | None = None
        self.nozzle_target: float | None = None
        self.bed_temp: float | None = None
        self.bed_target: float | None = None
        self.status: int | None = None
        self.print_state: str | None = None

        self.active_contact_zs: list[float] = []
        self.active_contact_temps: list[float] = []
        self.active_contact_xy: tuple[float, float] | None = None
        self.captured: list[dict] = []
        self.started_at = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
        self.t0 = time.monotonic()

    def _save_progress(self) -> None:
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        doc = {
            "schema": "cc2.print_and_probe_capture.v1",
            "captured_at": self.started_at,
            "mode": self.plan_doc["mode"],
            "stylus": self.plan_doc["stylus"],
            "probe_settings": self.plan_doc["probe_settings"],
            "expected_points": len(self.points),
            "captured_points": len(self.captured),
            "complete": len(self.captured) == len(self.points),
            "readings": self.captured,
        }
        tmp = self.out_path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, self.out_path)

    def _commit_active(self, now_s: float) -> None:
        if not self.active_contact_zs or self.idx >= len(self.points):
            return
        pt = self.points[self.idx]
        z_hit = self.active_contact_zs[-1]
        rec = {
            **pt,
            "t_s": round(now_s, 2),
            "actual_x": round(self.active_contact_xy[0], 4) if self.active_contact_xy else None,
            "actual_y": round(self.active_contact_xy[1], 4) if self.active_contact_xy else None,
            "z_hit": round(z_hit, 5),
            "z_samples_seen": [round(z, 5) for z in self.active_contact_zs],
            "nozzle_temp_c": self.active_contact_temps[-1] if self.active_contact_temps else self.nozzle_temp,
            "bed_temp_c": self.bed_temp,
        }
        self.captured.append(rec)
        self.idx += 1
        self.active_contact_zs = []
        self.active_contact_temps = []
        self.active_contact_xy = None
        self._save_progress()
        print(
            f"[{len(self.captured):3d}/{len(self.points)}] {pt['id']:14s} "
            f"bed=({pt['bed_x']:6.2f},{pt['bed_y']:6.2f}) -> Z_hit={z_hit:7.4f} mm "
            f"(T_noz={rec['nozzle_temp_c']} C, T_bed={rec['bed_temp_c']} C)",
            flush=True,
        )

    def feed(self, payload: dict) -> bool:
        """Process one decoded `api_status` JSON message. Returns True when job finishes."""
        res = payload.get("result")
        if not isinstance(res, dict):
            return False

        now_s = time.monotonic() - self.t0
        ms = res.get("machine_status") or {}
        ps = res.get("print_status") or {}
        gm = res.get("gcode_move") or {}
        ext = res.get("extruder") or {}
        bed = res.get("heater_bed") or {}

        if "status" in ms:
            self.status = ms["status"]
        if isinstance(ps, dict) and "state" in ps:
            self.print_state = ps["state"]
        if "temperature" in ext:
            self.nozzle_temp = ext["temperature"]
        if "target" in ext:
            self.nozzle_target = ext["target"]
        if "temperature" in bed:
            self.bed_temp = bed["temperature"]
        if "target" in bed:
            self.bed_target = bed["target"]

        for k in ("x", "y", "z"):
            v = gm.get(k)
            if isinstance(v, (int, float)) and math.isfinite(v):
                self.pos[k] = float(v)

        x, y, z = self.pos["x"], self.pos["y"], self.pos["z"]

        # Track completion of Phase 1 stylus print (near Z >= 18 mm while printing hot)
        # so startup high-Z park (Z=50..80 before G28) can NEVER falsely arm Phase 3!
        if not self.seen_print_top:
            if z is not None and 18.0 <= z <= 25.0 and (self.nozzle_target or 0) >= 180:
                self.seen_print_top = True
                print(f"PHASE 1 TOP DETECTED at t={now_s:.1f}s (Z={z:.2f}, T_noz={self.nozzle_temp}/{self.nozzle_target})", flush=True)

        # Arm Phase 3 once Phase 1 finished and Phase 2 lifts to SAFE_TRAVEL_Z with nozzle heater off
        if not self.armed:
            if self.seen_print_top and z is not None and z >= self.safe_z - 1.0 and self.nozzle_target == 0:
                self.armed = True
                print(
                    f"ARMED Phase 3 capture at t={now_s:.1f}s (Z={z:.2f}, T_noz={self.nozzle_temp}/{self.nozzle_target})",
                    flush=True,
                )
            return False

        if self.idx < len(self.points) and x is not None and y is not None and z is not None:
            pt = self.points[self.idx]
            dx = abs(x - pt["bed_x"])
            dy = abs(y - pt["bed_y"])
            at_target = dx <= XY_MATCH_TOL_MM and dy <= XY_MATCH_TOL_MM
            start_z = float(pt["start_z"])

            if not at_target and not self.active_contact_zs and pt.get("kind") != "bed_ref":
                # Look ahead up to 4 points in case a fast single probe slipped between 1 Hz MQTT ticks
                # (Never skip past a bed_ref gate point — e.g. Phase 5 sentinel after high-speed sweep!)
                for look_i in range(self.idx + 1, min(self.idx + 5, len(self.points))):
                    if self.points[look_i - 1].get("kind") == "bed_ref":
                        break
                    lpt = self.points[look_i]
                    if (
                        abs(x - lpt["bed_x"]) <= XY_MATCH_TOL_MM
                        and abs(y - lpt["bed_y"]) <= XY_MATCH_TOL_MM
                        and z < float(lpt["start_z"]) - 0.5
                    ):
                        skipped = [self.points[k]["id"] for k in range(self.idx, look_i)]
                        print(f"WARN: missed 1 Hz frame for {skipped}, advancing to {lpt['id']}", flush=True)
                        self.idx = look_i
                        pt = lpt
                        at_target = True
                        start_z = float(pt["start_z"])
                        break

            if at_target and z < start_z - 0.5:
                # Filter out mid-air fan-spindown false triggers near start_z (only accept < start_z - 0.5)
                self.active_contact_zs.append(z)
                self.active_contact_xy = (x, y)
                if self.nozzle_temp is not None:
                    self.active_contact_temps.append(self.nozzle_temp)
            elif self.active_contact_zs and (z >= start_z + 1.0 or not at_target):
                # Head lifted back up to SAFE_TRAVEL_Z or moved away -> commit settled hit
                self._commit_active(now_s)

        # Finalize if job finished cleanly
        if self.armed and (self.print_state in ("complete", "stopped", "canceled") or (self.status == 1 and len(self.captured) > 0)):
            if self.active_contact_zs:
                self._commit_active(now_s)
            self._save_progress()
            return True

        return False


async def run_capture_aiomqtt(host: str, token: str, sn: str, matcher: ProbeStreamMatcher, timeout_s: float) -> None:
    import aiomqtt

    cid = "cc2-profiler-cap-" + secrets.token_hex(4)
    topic = f"elegoo/{sn}/api_status"
    print(f"Listening (read-only) on mqtt://{host}:1883 topic={topic} -> {matcher.out_path}", flush=True)
    async with aiomqtt.Client(
        hostname=host,
        port=1883,
        username="elegoo",
        password=token,
        identifier=cid,
        clean_session=True,
        timeout=15.0,
    ) as mqtt:
        await mqtt.subscribe(topic)
        async with asyncio.timeout(timeout_s):
            async for msg in mqtt.messages:
                try:
                    payload = json.loads(msg.payload.decode("utf-8", errors="ignore"))
                except Exception:
                    continue
                if matcher.feed(payload):
                    print(
                        f"Capture finished: {len(matcher.captured)}/{len(matcher.points)} points saved to {matcher.out_path}",
                        flush=True,
                    )
                    break


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only MQTT probe capture for CC2 Print-and-Probe profiler.")
    parser.add_argument("--plan", type=Path, required=True, help="Path to *_plan.json from build_cc2_profiler_gcode.py")
    parser.add_argument("--out", type=Path, default=None, help="Output capture JSON path")
    parser.add_argument("--env-file", type=Path, default=ROOT_DIR / ".env", help="Optional .env file with CC2_HOST/CC2_TOKEN")
    parser.add_argument("--orca-preset", type=Path, default=None, help="Optional OrcaSlicer user machine preset JSON")
    parser.add_argument("--host", default=None, help="CC2 IPv4 address (or set CC2_HOST)")
    parser.add_argument("--serial", default=None, help="CC2 serial number (auto-discovered if omitted)")
    parser.add_argument("--already-armed", action="store_true", help="Arm immediately (skip waiting for Phase 1 print)")
    parser.add_argument("--timeout", type=float, default=3600.0, help="Max capture timeout in seconds")
    args = parser.parse_args()

    plan_doc = json.loads(args.plan.read_text(encoding="utf-8"))
    env = load_env_file(args.env_file)
    orca_host, orca_token = read_orca_preset(args.orca_preset)

    host = args.host or os.environ.get("CC2_HOST") or env.get("CC2_HOST") or orca_host
    if not host:
        print("Error: CC2 host IP required (pass --host or set CC2_HOST).", file=sys.stderr)
        return 1
    token = os.environ.get("CC2_TOKEN") or env.get("CC2_TOKEN") or orca_token
    if not token and sys.stdin.isatty():
        token = getpass.getpass(f"CC2 LAN Access Code for {host}: ")
    if not token:
        print("Error: CC2 LAN Access Code required (set CC2_TOKEN or use --env-file).", file=sys.stderr)
        return 1
    sn = args.serial or os.environ.get("CC2_SERIAL") or env.get("CC2_SERIAL") or fetch_serial(host, token)

    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out_path = args.out or (DATA_DIR / f"cc2_probe_capture_{plan_doc['mode']}_{stamp}.json")
    matcher = ProbeStreamMatcher(plan_doc, out_path, already_armed=args.already_armed)

    try:
        asyncio.run(run_capture_aiomqtt(host, token, sn, matcher, args.timeout))
    except TimeoutError:
        print(f"Timed out after {args.timeout}s with {len(matcher.captured)}/{len(matcher.points)} points.", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print(f"Interrupted with {len(matcher.captured)}/{len(matcher.points)} points saved to {out_path}.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
