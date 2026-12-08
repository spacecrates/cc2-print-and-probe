#!/usr/bin/env python3
"""
Progressive Canary Margin Ladder & Empirical Clearance Profile Calibrator for Elegoo CC2.

Runs the 4-axis high-speed contour-following canary sweep MULTIPLE TIMES on the exact same
printed stylus (`--reuse-stylus`) at progressively tighter vertical margins (e.g.
+0.60 -> +0.40 -> +0.25 -> +0.15 -> +0.05 -> -0.05 -> -0.15 mm) relative to the raw
zero-flex-margin measured head profile:
  1. Exports raw zero-flex baseline profile (`flex_margin=0.0, z_quant=0.05`) from scan capture(s).
  2. Runs each margin rung sequentially (Rung 1 cools the 55 C bed for 4 min to breakaway mode;
     Rungs 2+ use a quick 60 s nozzle fan cool-down since the bed is already cold).
  3. After EVERY rung, compares both single-rung shift (`after(k) - before(k)`) and cumulative
     shift (`after(k) - before(1)`) via the 5-point 3D apex + dome-slope probes.
  4. STOPS IMMEDIATELY on the first rung where the stylus moves or tips (`dxy > 0.30 mm`,
     `|dz| > 0.25 mm`, or `still_standing == False`).
  5. Uses the empirical contact threshold `(last_pass_margin, first_fail_margin)` to compute
     the final calibrated `flex_margin` and regenerate `profiles/elegoo-centauri-carbon-2.json`.

Live mode talks directly to your CC2 over local LAN HTTP + MQTT using `CC2_HOST` / `CC2_TOKEN`
(or `--host`, `--token`, `--env-file`). Use `--dry-run` to build and 3D-collision-validate all
rung G-code files offline without touching a printer.
"""

from __future__ import annotations

import argparse
import asyncio
import datetime as dt
import getpass
import json
import os
import secrets
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = ROOT_DIR / "scripts"
DATA_DIR = ROOT_DIR / "data"
GCODE_DIR = ROOT_DIR / "gcode"
PROFILES_DIR = ROOT_DIR / "profiles"

sys.path.insert(0, str(SCRIPTS_DIR))
import build_cc2_verify_test as canary
import capture_cc2_profiler_mqtt as cap_mod
import process_cc2_head_profile as proc
import send_to_cc2


TRAY_TO_ID = {"A1": 0, "A2": 1, "A3": 2, "A4": 3}


def compute_empirical_flex_margin(
    last_pass_margin: float | None,
    first_fail_margin: float | None,
    target_safety_buffer_mm: float = 0.30,
    min_above_last_pass_mm: float = 0.15,
    allow_negative: bool = False,
) -> dict:
    """
    Compute final calibrated flex_margin from ladder pass/fail threshold.
    - `first_fail_margin + target_safety_buffer_mm` places the final profile `target_safety_buffer_mm`
      conservatively below the exact empirical first-contact margin.
    - Also guarantees at least `last_pass_margin + min_above_last_pass_mm` if a pass existed.
    - Floored at 0.0 mm by default so final profile is never more optimistic than raw measured points.
    """
    candidates = []
    if first_fail_margin is not None:
        candidates.append(first_fail_margin + target_safety_buffer_mm)
    if last_pass_margin is not None:
        candidates.append(last_pass_margin + min_above_last_pass_mm)
    if not candidates:
        raise ValueError("Need at least one rung result (last_pass_margin or first_fail_margin).")

    raw_flex = max(candidates)
    final_flex = raw_flex if allow_negative else max(0.0, raw_flex)
    return {
        "last_pass_margin_mm": last_pass_margin,
        "first_fail_margin_mm": first_fail_margin,
        "target_safety_buffer_mm": target_safety_buffer_mm,
        "min_above_last_pass_mm": min_above_last_pass_mm,
        "raw_calibrated_flex_mm": round(raw_flex, 3),
        "final_flex_margin_mm": round(final_flex, 3),
        "clamped_at_zero": (not allow_negative) and raw_flex < 0.0,
    }


def export_profile_from_captures(
    captures: list[Path],
    out_profile: Path,
    flex_margin_mm: float,
    z_quant_mm: float,
    exclusion_cone_deg: float = 0.0,
    report_out: Path | None = None,
) -> tuple[dict, dict]:
    cap_docs = [json.loads(p.read_text(encoding="utf-8")) for p in captures]
    cap_doc = proc.merge_captures(cap_docs)
    cc1_head = proc.find_cc1_head(None)
    head_profile, report = proc.process_capture(
        cap_doc,
        cc1_head,
        flex_margin_mm=flex_margin_mm,
        grid_step_mm=2.0,
        exclusion_cone_deg=exclusion_cone_deg,
        enforce_integrity=True,
        trim_to_perimeter=True,
        local_outer_fill=True,
        z_quant_mm=z_quant_mm,
    )
    out_profile.parent.mkdir(parents=True, exist_ok=True)
    out_profile.write_text(json.dumps(head_profile, indent=2) + "\n", encoding="utf-8")
    if report_out:
        report_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return head_profile, report


async def run_live_rung_mqtt(
    host: str,
    token: str,
    sn: str,
    gcode_path: Path,
    plan_doc: dict,
    out_cap_path: Path,
    tray: str,
    timeout_s: float = 1500.0,
) -> dict:
    """Upload rung G-code, start via MQTT Method 1020, and capture probe hits locally."""
    import aiomqtt

    send_to_cc2.upload_file(gcode_path, host, token)
    await asyncio.sleep(5.0)  # Let CC2 finish indexing uploaded G-code

    cid = "cc2-canary-ladder-" + secrets.token_hex(4)
    rid = secrets.token_hex(8)
    cmd_id = secrets.randbelow(899999) + 100000
    status_topic = f"elegoo/{sn}/api_status"
    reg_topic = f"elegoo/{sn}/{rid}/register_response"
    resp_topic = f"elegoo/{sn}/{cid}/api_response"

    matcher = cap_mod.ProbeStreamMatcher(plan_doc, out_cap_path, already_armed=True)

    config: dict = {"printer_check": False, "delay_video": False}
    if tray in TRAY_TO_ID:
        config["slot_map"] = [{"t": 0, "canvas_id": 0, "tray_id": TRAY_TO_ID[tray]}]

    async with aiomqtt.Client(
        hostname=host,
        port=1883,
        username="elegoo",
        password=token,
        identifier=cid,
        clean_session=True,
        timeout=15.0,
    ) as mqtt:
        await mqtt.subscribe(status_topic)
        await mqtt.subscribe(reg_topic)
        await mqtt.subscribe(resp_topic)

        await mqtt.publish(f"elegoo/{sn}/api_register", json.dumps({"client_id": cid, "request_id": rid}))
        async with asyncio.timeout(6.0):
            async for msg in mqtt.messages:
                if str(msg.topic) == reg_topic:
                    reg = json.loads(msg.payload.decode("utf-8"))
                    if reg.get("error") != "ok":
                        raise RuntimeError(f"MQTT registration failed: {reg}")
                    break

        await mqtt.publish(
            f"elegoo/{sn}/{cid}/api_request",
            json.dumps({
                "id": cmd_id,
                "method": 1020,
                "params": {
                    "storage_media": "local",
                    "filename": gcode_path.name,
                    "config": config,
                },
            }),
        )
        print(f"  Started {gcode_path.name} via MQTT Method 1020 (tray={tray})", flush=True)

        async with asyncio.timeout(timeout_s):
            async for msg in mqtt.messages:
                t = str(msg.topic)
                if t == resp_topic:
                    print(f"  API response: {msg.payload.decode('utf-8', errors='ignore')}", flush=True)
                    continue
                if t != status_topic:
                    continue
                try:
                    payload = json.loads(msg.payload.decode("utf-8", errors="ignore"))
                except Exception:
                    continue
                if matcher.feed(payload):
                    break

    return json.loads(out_cap_path.read_text(encoding="utf-8"))


def main() -> int:
    ap = argparse.ArgumentParser(description="Progressive Canary Margin Ladder & Empirical CC2 Profile Calibrator.")
    ap.add_argument("--capture", type=Path, action="append", required=True, help="Scan capture JSON(s) (repeat for multi-part scans)")
    ap.add_argument(
        "--margins",
        default="0.60,0.40,0.25,0.15,0.05,-0.05,-0.15,-0.25,-0.35",
        help="Comma-separated vertical margins (mm) from safest to tightest",
    )
    ap.add_argument("--lateral-margin", type=float, default=0.35, help="Lateral shaft clearance margin (mm, default 0.35)")
    ap.add_argument("--line-step", type=float, default=3.0, help="Sweep pass spacing in mm (default 3.0)")
    ap.add_argument("--prior-pass", type=float, default=None, help="Optional already-verified passing margin (mm)")
    ap.add_argument("--target-safety-buffer", type=float, default=0.30, help="Desired vertical safety buffer above first touch (mm, default 0.30)")
    ap.add_argument("--min-above-last-pass", type=float, default=0.15, help="Minimum buffer above last passing margin (mm, default 0.15)")
    ap.add_argument("--allow-negative-flex", action="store_true", help="Allow final flex_margin < 0 if ladder proves raw scan is overly conservative")
    ap.add_argument("--max-xy-shift", type=float, default=0.30, help="Max XY shift (mm) before declaring stylus moved (default 0.30)")
    ap.add_argument("--max-z-shift", type=float, default=0.25, help="Max Z shift (mm) before declaring stylus moved (default 0.25)")
    ap.add_argument("--cool-first", type=int, default=240, help="Cold-bed cool-down seconds on Rung 1 (default 240)")
    ap.add_argument("--cool-next", type=int, default=60, help="Nozzle-only cool-down seconds on Rungs 2+ (default 60)")
    ap.add_argument("--stylus-x", type=float, default=128.0)
    ap.add_argument("--stylus-y", type=float, default=126.5)
    ap.add_argument("--stylus-radius", type=float, default=2.5)
    ap.add_argument("--stylus-fillet", type=float, default=4.5)
    ap.add_argument("--stylus-foot-radius", type=float, default=13.0)
    ap.add_argument("--stylus-foot-z", type=float, default=1.8)
    ap.add_argument("--tray", default="Automatic", choices=["Automatic", "A1", "A2", "A3", "A4"])
    ap.add_argument("--host", default=None, help="CC2 IPv4 address (or set CC2_HOST)")
    ap.add_argument("--serial", default=None, help="CC2 serial number (auto-discovered if omitted)")
    ap.add_argument("--env-file", type=Path, default=ROOT_DIR / ".env", help="Optional .env file with CC2_HOST/CC2_TOKEN")
    ap.add_argument("--out-profile", type=Path, default=PROFILES_DIR / "elegoo-centauri-carbon-2.json")
    ap.add_argument("--report-out", type=Path, default=DATA_DIR / "cc2_canary_ladder_report.json")
    ap.add_argument("--live", action="store_true", help="Upload and execute rungs live on the CC2 (default is offline dry-run)")
    ap.add_argument("--yes", action="store_true", help="Skip interactive confirmation prompt in --live mode")
    ap.add_argument("--dry-run", action="store_true", help="Build raw baseline + verify all rung G-codes offline (default when --live is not set)")
    args = ap.parse_args()
    is_dry_run = args.dry_run or (not args.live)

    margins = [float(x.strip()) for x in args.margins.split(",") if x.strip()]
    margins.sort(reverse=True)
    if not margins:
        raise SystemExit("No margins provided.")

    host = token = sn = None
    if not is_dry_run:
        env = cap_mod.load_env_file(args.env_file)
        host = args.host or os.environ.get("CC2_HOST") or env.get("CC2_HOST")
        if not host:
            raise SystemExit("Live mode requires --host or CC2_HOST (or omit --live for offline dry-run).")
        token = os.environ.get("CC2_TOKEN") or env.get("CC2_TOKEN")
        if not token and sys.stdin.isatty():
            token = getpass.getpass(f"CC2 LAN Access Code for {host}: ")
        if not token:
            raise SystemExit("Live mode requires CC2_TOKEN env var or --env-file.")
        if not args.yes:
            ans = input(f"Confirm LIVE high-speed canary sweep on CC2 at {host} (type 'yes' to start): ").strip().lower()
            if ans != "yes":
                raise SystemExit("Aborted by user.")
        sn = args.serial or os.environ.get("CC2_SERIAL") or env.get("CC2_SERIAL") or cap_mod.fetch_serial(host, token)

    # 1. Build raw zero-flex-margin baseline head profile
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    GCODE_DIR.mkdir(parents=True, exist_ok=True)
    raw_profile_path = DATA_DIR / "cc2_head_raw_zero_margin.json"
    if all(p.is_file() for p in args.capture):
        print(f"Building raw zero-flex baseline profile from {len(args.capture)} capture(s) -> {raw_profile_path}", flush=True)
        export_profile_from_captures(
            args.capture,
            raw_profile_path,
            flex_margin_mm=0.0,
            z_quant_mm=0.05,
            exclusion_cone_deg=0.0,
        )
    else:
        raise SystemExit(f"Capture file(s) not found: {[str(p) for p in args.capture if not p.is_file()]}")

    rung_results = []
    baseline_open_readings: dict[str, dict] | None = None
    last_pass_margin: float | None = args.prior_pass
    first_fail_margin: float | None = None

    for idx, margin in enumerate(margins, start=1):
        tag = f"r{idx:02d}_{'p' if margin >= 0 else 'm'}{abs(margin):.2f}".replace(".", "")
        gcode_path = GCODE_DIR / f"cc2_canary_ladder_{tag}.gcode"
        plan_path = gcode_path.with_name(gcode_path.stem + "_plan.json")
        cool_s = args.cool_first if idx == 1 else args.cool_next

        print(f"\n=== RUNG {idx}/{len(margins)}: vertical margin = {margin:+.2f} mm (lateral={args.lateral_margin:.2f} mm, cool={cool_s}s) ===", flush=True)
        probe_plan, sweep_stats, full_gcode, probe_stats = canary.build_canary_plan_and_gcode(
            None,
            raw_profile_path,
            test_margin_mm=margin,
            lateral_margin_mm=args.lateral_margin,
            cool_seconds=cool_s,
            line_step_mm=args.line_step,
            reuse_stylus=True,
            stylus_x=args.stylus_x,
            stylus_y=args.stylus_y,
            canary_radius_mm=args.stylus_radius,
            foot_radius_mm=args.stylus_foot_radius,
            foot_top_z_mm=args.stylus_foot_z,
            fillet_radius_mm=args.stylus_fillet,
        )
        gcode_path.write_text(full_gcode, encoding="utf-8")
        plan_doc = {
            "schema": "cc2.canary_verify_plan.v2",
            "mode": f"canary_ladder_{tag}",
            "gcode_file": gcode_path.name,
            "reuse_stylus": True,
            "stylus": {
                "center_x_mm": args.stylus_x,
                "center_y_mm": args.stylus_y,
                "nominal_height_mm": canary.CANARY_HEIGHT_MM,
                "dome_radius_mm": args.stylus_radius,
                "base_radius_mm": args.stylus_foot_radius,
            },
            "canary": {
                "height_mm": canary.CANARY_HEIGHT_MM,
                "radius_mm": args.stylus_radius,
                "fillet_radius_mm": args.stylus_fillet,
                "foot_radius_mm": args.stylus_foot_radius,
                "foot_top_z_mm": args.stylus_foot_z,
            },
            "probe_settings": {
                "trigger_force_g": canary.gen.PROBE_TRIGGER_G,
                "samples": canary.gen.PROBE_SAMPLES,
                "probe_speed_mm_s": canary.gen.PROBE_SPEED_MM_S,
                "safe_travel_z_mm": canary.gen.SAFE_TRAVEL_Z,
            },
            "test_margin_mm": margin,
            "lateral_margin_mm": args.lateral_margin,
            "sweep_stats": sweep_stats,
            "safety_validation": probe_stats,
            "points": probe_plan,
        }
        plan_path.write_text(json.dumps(plan_doc, indent=2) + "\n", encoding="utf-8")
        print(f"  Built {gcode_path.name}: {sweep_stats['passes']} passes, min_verified_clr={sweep_stats['min_verified_clearance_mm']:+.3f} mm", flush=True)

        if is_dry_run:
            rung_results.append({"rung": idx, "margin_mm": margin, "gcode": gcode_path.name, "dry_run_ok": True, "sweep_stats": sweep_stats})
            continue

        local_cap = DATA_DIR / f"cc2_canary_ladder_{tag}_capture.json"
        cap_doc = asyncio.run(run_live_rung_mqtt(host, token, sn, gcode_path, plan_doc, local_cap, args.tray))

        if baseline_open_readings is None:
            baseline_open_readings = {r["id"]: r for r in cap_doc.get("readings", [])}

        ev = canary.evaluate_canary_capture(
            cap_doc,
            max_z_shift_mm=args.max_z_shift,
            max_xy_shift_mm=args.max_xy_shift,
            dome_radius_mm=args.stylus_radius,
            baseline_open_readings=baseline_open_readings,
        )
        rung_results.append({
            "rung": idx,
            "margin_mm": margin,
            "gcode": gcode_path.name,
            "capture": f"data/{local_cap.name}",
            "evaluation": ev,
        })
        status_str = "PASS" if ev["passed"] else "FAIL (STYLUS MOVED)"
        print(
            f"  => RUNG {idx} ({margin:+.2f} mm): {status_str} | "
            f"dxy={ev['dxy_mm']:.3f} mm (cum={ev['cum_dxy_mm']:.3f}), dz={ev['dz_mm']:+.3f} mm (cum={ev['cum_dz_mm']:+.3f}), "
            f"standing={ev['still_standing']}",
            flush=True,
        )
        if ev["passed"]:
            last_pass_margin = margin
        else:
            first_fail_margin = margin
            print("  Stopping ladder immediately — empirical contact threshold found!", flush=True)
            break

    if is_dry_run:
        print(f"\nDRY-RUN PASS: Built & verified {len(rung_results)}/{len(margins)} ladder rungs.")
        return 0

    cal = compute_empirical_flex_margin(
        last_pass_margin=last_pass_margin,
        first_fail_margin=first_fail_margin,
        target_safety_buffer_mm=args.target_safety_buffer,
        min_above_last_pass_mm=args.min_above_last_pass,
        allow_negative=args.allow_negative_flex,
    )
    print("\n=== EMPIRICAL CALIBRATION RESULT ===", flush=True)
    print(json.dumps(cal, indent=2), flush=True)

    final_prof, final_rep = export_profile_from_captures(
        args.capture,
        args.out_profile,
        flex_margin_mm=cal["final_flex_margin_mm"],
        z_quant_mm=0.25,
        exclusion_cone_deg=0.0,
        report_out=DATA_DIR / "cc2_final_calibrated_report.json",
    )
    final_prof.setdefault("metadata", {})["canary_ladder_calibration"] = {
        "timestamp": dt.datetime.now(dt.timezone.utc).isoformat(),
        "rungs_run": len(rung_results),
        **cal,
    }
    args.out_profile.write_text(json.dumps(final_prof, indent=2) + "\n", encoding="utf-8")

    ladder_report = {
        "schema": "cc2.canary_ladder_report.v1",
        "timestamp": dt.datetime.now(dt.timezone.utc).isoformat(),
        "captures": [p.name for p in args.capture],
        "margins_planned_mm": margins,
        "calibration": cal,
        "final_profile": f"profiles/{args.out_profile.name}",
        "final_profile_boxes": final_rep["output_boxes_total"],
        "rungs": rung_results,
    }
    args.report_out.write_text(json.dumps(ladder_report, indent=2) + "\n", encoding="utf-8")
    print(f"Exported final empirically calibrated head profile: {args.out_profile} ({final_rep['output_boxes_total']} boxes)", flush=True)
    print(f"Saved ladder report: {args.report_out}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
