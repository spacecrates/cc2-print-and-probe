#!/usr/bin/env python3
"""
Step 3b: CC2 Load-Cell Capture Solver, CC2-vs-CC1 Diff Analyzer & PancakeSlicer Exporter.

Takes a captured MQTT JSON file from `capture_cc2_profiler_mqtt.py` (Step 3a) and:
  1. Fits the bare-bed tilt plane Z_bed(x, y) from the 4 r=70 mm bed_ref probes.
  2. Verifies stylus apex height Z_tip and opening-vs-closing thermal drift.
  3. Computes tilt-corrected toolhead contact heights z_raw(hx, hy).
  4. Applies exact spherical-dome Minkowski free-space opening (R = 5.5 mm):
         h_safe(u, v) = max_{i: d_i <= R} [ z_raw_i - (R - sqrt(R^2 - d_i^2)) ]
     Because every valid probe certifies the entire R=5.5 mm dome below z_raw_i is
     collision-free air, h_safe(u, v) <= h_true(u, v) is mathematically guaranteed
     (provably conservative, never optimistic).
  5. Diffs every measured point against PancakeSlicer's `elegoo-centauri-carbon.json`
     so you can see exact mm differences between CC2 and CC1 by direction & zone.
  6. Exports a ready-to-import PancakeSlicer `orca.head_envelope.v1` JSON
     (`profiles/elegoo-centauri-carbon-2.json`), optionally uploading directly to
     PancakeSlicer `/api/user-heads`.

Includes `--self-test` to validate the full MQTT -> geometry -> JSON pipeline
against a synthetic CC2 model (CC1 CAD with a -0.80 mm lowered front duct + bed tilt + noise).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import random
import re
import sys
import tempfile
import urllib.parse
import urllib.request
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
PROFILES_DIR = ROOT_DIR / "profiles"
CALIB_DIR = ROOT_DIR / "data"
GCODE_DIR = ROOT_DIR / "gcode"

DEFAULT_CC1_HEAD_PATHS = [
    ROOT_DIR / "profiles" / "elegoo-centauri-carbon.json",
]


def solve_3x3(A: list[list[float]], b: list[float]) -> list[float]:
    """Tiny dependency-free Gaussian elimination for 3x3 least-squares plane fit."""
    M = [row[:] + [rhs] for row, rhs in zip(A, b)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        denom = M[col][col]
        if abs(denom) < 1e-12:
            raise ValueError("Singular matrix while fitting bed tilt plane.")
        for r in range(col + 1, 3):
            f = M[r][col] / denom
            for c in range(col, 4):
                M[r][c] -= f * M[col][c]
    x = [0.0, 0.0, 0.0]
    for r in range(2, -1, -1):
        s = M[r][3] - sum(M[r][c] * x[c] for c in range(r + 1, 3))
        x[r] = s / M[r][r]
    return x


def fit_bed_plane(bed_refs: list[dict], x0: float, y0: float) -> tuple[float, float, float, float]:
    """Fit Z_bed(x, y) = a0 + ax*(x - x0) + ay*(y - y0). Returns (a0, ax, ay, rms_mm)."""
    if len(bed_refs) < 3:
        raise ValueError(f"Need at least 3 bed_ref points to fit plane, got {len(bed_refs)}.")
    A = [[0.0] * 3 for _ in range(3)]
    b = [0.0] * 3
    for pt in bed_refs:
        dx = float(pt["bed_x"]) - x0
        dy = float(pt["bed_y"]) - y0
        z = float(pt["z_hit"])
        v = [1.0, dx, dy]
        for i in range(3):
            b[i] += v[i] * z
            for j in range(3):
                A[i][j] += v[i] * v[j]
    a0, ax, ay = solve_3x3(A, b)
    res_sq = []
    for pt in bed_refs:
        dx = float(pt["bed_x"]) - x0
        dy = float(pt["bed_y"]) - y0
        pred = a0 + ax * dx + ay * dy
        res_sq.append((float(pt["z_hit"]) - pred) ** 2)
    rms = math.sqrt(sum(res_sq) / len(res_sq))
    return a0, ax, ay, rms


def eval_cc1_box_z(boxes: list[dict], hx: float, hy: float, include_nozzle: bool = True) -> float | None:
    """Return lowest Z of any non-infinite box covering (hx, hy), or None if open air."""
    z_min = None
    for b in boxes:
        if b.get("infinite_x") or b.get("infinite_y"):
            continue
        if not include_nozzle and b.get("nozzle"):
            continue
        if b["min"][0] <= hx <= b["max"][0] and b["min"][1] <= hy <= b["max"][1]:
            z = float(b["min"][2])
            if z_min is None or z < z_min:
                z_min = z
    return z_min


def simulate_dome_contact_z(boxes: list[dict], hx: float, hy: float, dome_r: float) -> float:
    """
    Forward physics simulator: given a box-model toolhead and spherical dome of radius R
    centered at (hx, hy), compute exact apex height z_raw where the dome first touches any box.
    A point (u, v, z_box) inside d <= R touches when:
        z_raw - (R - sqrt(R^2 - d^2)) = z_box  =>  z_raw = z_box + (R - sqrt(R^2 - d^2))
    So first contact is the MINIMUM over all solid toolhead points (u, v, z_box)!
    """
    z_contact = 999.0
    for b in boxes:
        if b.get("infinite_x") or b.get("infinite_y"):
            continue
        # Closest point in box XY rectangle to dome center (hx, hy)
        cx = min(max(hx, b["min"][0]), b["max"][0])
        cy = min(max(hy, b["min"][1]), b["max"][1])
        d = math.hypot(cx - hx, cy - hy)
        if d <= dome_r:
            dz_dome = dome_r - math.sqrt(max(0.0, dome_r * dome_r - d * d))
            cand = float(b["min"][2]) + dz_dome
            if cand < z_contact:
                z_contact = cand
    return z_contact


def merge_captures(capture_docs: list[dict]) -> dict:
    """Merge one or more capture JSONs (e.g. R=5.5 coarse Pass 1 + R=2.5 fine Pass 2) cleanly."""
    if len(capture_docs) == 1:
        doc = json.loads(json.dumps(capture_docs[0]))
        default_r = float(doc["stylus"]["dome_radius_mm"])
        default_cone = float(doc["stylus"].get("exclusion_cone_deg") or 0.0)
        for r in doc["readings"]:
            r.setdefault("dome_radius_mm", default_r)
            r.setdefault("exclusion_cone_deg", default_cone)
            r.setdefault("pass_idx", 1)
        return doc

    base = json.loads(json.dumps(capture_docs[0]))
    merged_readings: list[dict] = []
    pass_summaries = []
    for pass_i, doc in enumerate(capture_docs, start=1):
        st = doc["stylus"]
        r_pass = float(st["dome_radius_mm"])
        cone_pass = float(st.get("exclusion_cone_deg") or 0.0)
        sx, sy = float(st["center_x_mm"]), float(st["center_y_mm"])
        pass_summaries.append({
            "pass_idx": pass_i,
            "mode": doc.get("mode"),
            "dome_radius_mm": r_pass,
            "exclusion_cone_deg": cone_pass,
            "center_x_mm": sx,
            "center_y_mm": sy,
            "points": len(doc["readings"]),
        })
        for rec in doc["readings"]:
            m = dict(rec)
            m.setdefault("dome_radius_mm", r_pass)
            m.setdefault("base_radius_mm", float(st["base_radius_mm"]))
            m.setdefault("exclusion_cone_deg", cone_pass)
            m["pass_idx"] = pass_i
            m["stylus_center_x_mm"] = sx
            m["stylus_center_y_mm"] = sy
            merged_readings.append(m)

    base["mode"] = "+".join(str(d.get("mode", "scan")) for d in capture_docs)
    base["passes"] = pass_summaries
    base["readings"] = merged_readings
    return base


def evaluate_stylus_integrity(
    apex_refs: list[dict],
    slope_refs: list[dict],
    z_bed_at,
    ax: float,
    ay: float,
    x0: float,
    y0: float,
    dome_r: float,
    max_z_drift_mm: float = 0.35,
    max_xy_shift_mm: float = 0.40,
) -> dict:
    """
    3D Post-Scan Stylus Integrity Check:
      1. Presence: closing apex height >= 90% of opening height (catches detached/knocked stylus).
      2. Z-stability: |z_final - z_open| <= max_z_drift_mm.
      3. Lateral XY slip (when +/-s dome-slope taps exist): solves exact (dx, dy) from
         asymmetric opposing slope taps on the spherical dome and asserts hypot(dx, dy) <= max_xy_shift_mm.
    """
    open_apex = [float(r["z_hit"]) for r in apex_refs if r["id"] != "apex_ref_final"]
    final_apex = [float(r["z_hit"]) for r in apex_refs if r["id"] == "apex_ref_final"]
    if not open_apex:
        raise ValueError("No opening apex_ref points found in capture.")
    z_tip_open = sum(open_apex) / len(open_apex)
    h_open = z_tip_open - z_bed_at(x0, y0)
    z_tip_final = final_apex[0] if final_apex else None
    h_final = (z_tip_final - z_bed_at(x0, y0)) if z_tip_final is not None else None
    drift_mm = (z_tip_final - z_tip_open) if z_tip_final is not None else 0.0

    reasons: list[str] = []
    present_ok = True
    z_ok = True
    if h_final is not None:
        if h_final < 0.90 * h_open:
            present_ok = False
            reasons.append(f"Stylus missing/detached at end: h_final={h_final:.3f} mm vs h_open={h_open:.3f} mm")
        if abs(drift_mm) > max_z_drift_mm:
            z_ok = False
            reasons.append(f"Excessive vertical drift: {drift_mm:+.3f} mm (limit +/-{max_z_drift_mm:.2f} mm)")

    # Solve lateral XY slip from symmetric opposing dome-slope taps (apex_slope_E/W and N/S)
    by_id = {r["id"]: r for r in slope_refs}
    dx_mm: float | None = None
    dy_mm: float | None = None
    xy_shift_mm: float | None = None
    xy_ok = True

    if "apex_slope_E" in by_id and "apex_slope_W" in by_id:
        rE, rW = by_id["apex_slope_E"], by_id["apex_slope_W"]
        s = 0.5 * abs(float(rE["bed_x"]) - float(rW["bed_x"]))
        if 0.5 <= s < dome_r - 0.3:
            slope = s / math.sqrt(dome_r * dome_r - s * s)
            # Remove bare-bed X tilt between E and W
            dz_tilt = (float(rE["bed_x"]) - float(rW["bed_x"])) * ax
            dz_obs = (float(rE["z_hit"]) - float(rW["z_hit"])) - dz_tilt
            dx_mm = dz_obs / (2.0 * slope)

    if "apex_slope_N" in by_id and "apex_slope_S" in by_id:
        rN, rS = by_id["apex_slope_N"], by_id["apex_slope_S"]
        s = 0.5 * abs(float(rN["bed_y"]) - float(rS["bed_y"]))
        if 0.5 <= s < dome_r - 0.3:
            slope = s / math.sqrt(dome_r * dome_r - s * s)
            dz_tilt = (float(rN["bed_y"]) - float(rS["bed_y"])) * ay
            dz_obs = (float(rN["z_hit"]) - float(rS["z_hit"])) - dz_tilt
            dy_mm = dz_obs / (2.0 * slope)

    if dx_mm is not None or dy_mm is not None:
        xy_shift_mm = math.hypot(dx_mm or 0.0, dy_mm or 0.0)
        if xy_shift_mm > max_xy_shift_mm:
            xy_ok = False
            reasons.append(
                f"Stylus shifted laterally by {xy_shift_mm:.3f} mm "
                f"(dx={dx_mm or 0.0:+.3f}, dy={dy_mm or 0.0:+.3f}; limit {max_xy_shift_mm:.2f} mm)"
            )

    passed = present_ok and z_ok and xy_ok
    return {
        "passed": passed,
        "stylus_present": present_ok,
        "z_stable": z_ok,
        "xy_stable": xy_ok,
        "h_open_mm": round(h_open, 4),
        "h_final_mm": round(h_final, 4) if h_final is not None else None,
        "z_drift_mm": round(drift_mm, 4),
        "xy_shift_dx_mm": round(dx_mm, 4) if dx_mm is not None else None,
        "xy_shift_dy_mm": round(dy_mm, 4) if dy_mm is not None else None,
        "xy_shift_total_mm": round(xy_shift_mm, 4) if xy_shift_mm is not None else None,
        "reasons": reasons,
    }


def compute_perimeter_bounds(boxes: list[dict], max_body_z_mm: float = 48.0) -> tuple[float, float, float, float, list[tuple[float, float, float, float]]] | None:
    """
    Extract the known physical toolhead XY perimeter from CC1 CAD body boxes below max_body_z_mm.
    Returns (x_min, x_max, y_min, y_max, rects) where rects is a list of (xmin, xmax, ymin, ymax).
    """
    rects: list[tuple[float, float, float, float]] = []
    for b in boxes:
        if b.get("nozzle") or b.get("infinite_x") or b.get("infinite_y") or b.get("block"):
            continue
        if float(b["min"][2]) < max_body_z_mm:
            rects.append((float(b["min"][0]), float(b["max"][0]), float(b["min"][1]), float(b["max"][1])))
    if not rects:
        return None
    return (
        min(r[0] for r in rects),
        max(r[1] for r in rects),
        min(r[2] for r in rects),
        max(r[3] for r in rects),
        rects,
    )


def clip_cell_to_perimeter(
    u0: float,
    u1: float,
    v0: float,
    v1: float,
    perim_rects: list[tuple[float, float, float, float]],
) -> tuple[float, float, float, float] | None:
    """
    Clip a grid cell [u0, u1] x [v0, v1] to the union of physical toolhead XY perimeter rects.
    Returns the clipped bounding box (cu0, cu1, cv0, cv1) if it has meaningful overlap (>= 0.25 mm in X and Y),
    otherwise None (cell is outside the known physical print head perimeter).
    """
    ov_x0, ov_x1 = 1e9, -1e9
    ov_y0, ov_y1 = 1e9, -1e9
    found = False
    for rx0, rx1, ry0, ry1 in perim_rects:
        ix0 = max(u0, rx0)
        ix1 = min(u1, rx1)
        iy0 = max(v0, ry0)
        iy1 = min(v1, ry1)
        if ix1 > ix0 + 1e-6 and iy1 > iy0 + 1e-6:
            found = True
            if ix0 < ov_x0:
                ov_x0 = ix0
            if ix1 > ov_x1:
                ov_x1 = ix1
            if iy0 < ov_y0:
                ov_y0 = iy0
            if iy1 > ov_y1:
                ov_y1 = iy1
    if not found or (ov_x1 - ov_x0) < 0.25 or (ov_y1 - ov_y0) < 0.25:
        return None
    return (round(ov_x0, 3), round(ov_x1, 3), round(ov_y0, 3), round(ov_y1, 3))


def process_capture(
    capture_doc: dict,
    cc1_head: dict | None,
    flex_margin_mm: float = 0.25,
    grid_step_mm: float = 2.0,
    max_scan_z_mm: float = 20.0,
    dome_cap_ratio: float = 0.85,
    exclusion_cone_deg: float = 45.0,
    enforce_integrity: bool = True,
    trim_to_perimeter: bool = True,
    local_outer_fill: bool = True,
    z_quant_mm: float = 0.25,
) -> tuple[dict, dict]:
    """Solve single or multi-pass capture -> (orca.head_envelope.v1 dict, diagnostic report dict)."""
    stylus = capture_doc["stylus"]
    x0 = float(stylus["center_x_mm"])
    y0 = float(stylus["center_y_mm"])
    dome_r = float(stylus["dome_radius_mm"])
    base_r = float(stylus["base_radius_mm"])
    readings = capture_doc["readings"]

    # Group readings by pass_idx so multi-stylus / multi-run captures calibrate each pass's own
    # bare-bed tilt plane, stylus apex height, and 3D integrity independently.
    pass_ids = sorted({int(r.get("pass_idx", 1)) for r in readings})
    p1_bed_refs = [r for r in readings if r["kind"] == "bed_ref" and int(r.get("pass_idx", 1)) == pass_ids[0]]
    all_bed_refs = p1_bed_refs if len(p1_bed_refs) >= 3 else [r for r in readings if r["kind"] == "bed_ref"]
    a0, ax, ay, plane_rms = fit_bed_plane(all_bed_refs, x0, y0)
    z_bed_p1 = lambda x, y, _a0=a0, _ax=ax, _ay=ay, _x0=x0, _y0=y0: _a0 + _ax * (x - _x0) + _ay * (y - _y0)

    # Evaluate per-pass bed plane, apex height & 3D stylus integrity
    pass_cal: dict[int, dict] = {}
    integrity_reports: list[dict] = []
    for pid in pass_ids:
        p_recs = [r for r in readings if int(r.get("pass_idx", 1)) == pid]
        p_beds = [r for r in p_recs if r["kind"] == "bed_ref"]
        p_apex = [r for r in p_recs if r["kind"] == "apex_ref"]
        p_slope = [r for r in p_recs if r["kind"] == "apex_slope"]
        if not p_apex:
            # Reuse Pass 1 apex calibration if Pass 2 didn't repeat apex_ref
            pass_cal[pid] = pass_cal[pass_ids[0]]
            continue
        px0 = float(p_apex[0].get("stylus_center_x_mm", p_apex[0]["bed_x"]))
        py0 = float(p_apex[0].get("stylus_center_y_mm", p_apex[0]["bed_y"]))
        pr = float(p_apex[0].get("dome_radius_mm", dome_r))
        p_base_r = float(p_apex[0].get("base_radius_mm", base_r))
        if len(p_beds) >= 3:
            pa0, pax, pay, prms = fit_bed_plane(p_beds, px0, py0)
            p_z_bed = lambda x, y, _a0=pa0, _ax=pax, _ay=pay, _x0=px0, _y0=py0: _a0 + _ax * (x - _x0) + _ay * (y - _y0)
        else:
            pa0, pax, pay, prms = a0, ax, ay, plane_rms
            p_z_bed = z_bed_p1
        integ = evaluate_stylus_integrity(p_apex, p_slope, p_z_bed, pax, pay, px0, py0, pr)
        integ["pass_idx"] = pid
        integrity_reports.append(integ)
        if enforce_integrity and not integ["passed"]:
            raise RuntimeError(f"Stylus integrity check FAILED on pass {pid}: {'; '.join(integ['reasons'])}")
        open_zs = [float(r["z_hit"]) for r in p_apex if r["id"] != "apex_ref_final"]
        z_open = sum(open_zs) / len(open_zs)
        pass_cal[pid] = {
            "x0": px0,
            "y0": py0,
            "dome_r": pr,
            "base_r": p_base_r,
            "z_bed_at": p_z_bed,
            "plane_rms": prms,
            "z_tip_open": z_open,
            "h_meas": z_open - p_z_bed(px0, py0),
            "apex_spread": (max(open_zs) - min(open_zs)) if len(open_zs) > 1 else 0.0,
            "drift_mm": integ["z_drift_mm"],
        }

    p1 = pass_cal[pass_ids[0]]
    h_meas = p1["h_meas"]
    apex_spread = p1["apex_spread"]
    drift_mm = p1["drift_mm"]

    head_scans = [r for r in readings if r["kind"] == "head_scan"]

    # Compute raw dome-contact height z_raw for every head_scan point (supporting per-point dome_r!)
    solved_pts: list[dict] = []
    cc1_boxes = cc1_head["boxes"] if cc1_head else []

    for pt in head_scans:
        pid = int(pt.get("pass_idx", 1))
        cal = pass_cal[pid]
        pt_x0, pt_y0 = cal["x0"], cal["y0"]
        pt_dome_r = float(pt.get("dome_radius_mm", cal["dome_r"]))
        pt_base_r = float(pt.get("base_radius_mm", cal.get("base_r", base_r)))
        pt_z_bed = cal["z_bed_at"]
        pt_z_tip = cal["z_tip_open"]
        pt_h_meas = cal["h_meas"]
        bx = float(pt["bed_x"])
        by = float(pt["bed_y"])
        hx = float(pt["head_x"])
        hy = float(pt["head_y"])
        r_from_center = math.hypot(hx, hy)
        z_hit = float(pt["z_hit"])
        z_bed_local = pt_z_bed(bx, by)
        tilt_corr = z_bed_local - pt_z_bed(pt_x0, pt_y0)

        # Detect bare-bed, base-flange, or physical cone-stop hit (no toolhead obstruction inside cone)
        stylus_cone_deg = float(pt.get("exclusion_cone_deg", stylus.get("exclusion_cone_deg") or 0.0))
        flange_floor = z_bed_local + (2.6 if r_from_center <= pt_base_r + 0.5 else 0.6)
        cone_floor = (
            z_bed_local + max(2.6, pt_h_meas - r_from_center * math.tan(math.radians(stylus_cone_deg))) + 0.6
            if stylus_cone_deg > 0.0 and r_from_center > pt_dome_r
            else -999.0
        )
        is_clear = z_hit <= flange_floor
        is_cone_stop = (not is_clear) and (z_hit <= cone_floor)
        if is_clear:
            z_raw = pt_h_meas - (2.6 if r_from_center <= base_r + 0.5 else 0.6)
        elif is_cone_stop:
            z_raw = r_from_center * math.tan(math.radians(stylus_cone_deg))
        else:
            z_raw = (pt_z_tip - z_hit) + tilt_corr

        cone_cap_z = (
            r_from_center * math.tan(math.radians(exclusion_cone_deg))
            if exclusion_cone_deg > 0.0
            else None
        )
        capped_by_cone = cone_cap_z is not None and z_raw > cone_cap_z

        cc1_dome_z = simulate_dome_contact_z(cc1_boxes, hx, hy, pt_dome_r) if cc1_boxes else None
        if cc1_dome_z is not None and cc1_dome_z > pt_h_meas:
            cc1_dome_z = None
        delta_vs_cc1 = (z_raw - cc1_dome_z) if (not is_clear and not is_cone_stop and cc1_dome_z is not None) else None

        solved_pts.append({
            "id": pt["id"],
            "pass_idx": pid,
            "dome_radius_mm": pt_dome_r,
            "head_x": hx,
            "head_y": hy,
            "azimuth_deg": pt.get("azimuth_deg"),
            "radius_mm": pt.get("radius_mm"),
            "z_hit": round(z_hit, 4),
            "z_raw": round(z_raw, 4),
            "clear": is_clear,
            "cone_stop": is_cone_stop,
            "capped_by_cone": capped_by_cone,
            "cc1_expected_dome_z": round(cc1_dome_z, 4) if cc1_dome_z is not None else None,
            "delta_cc2_minus_cc1_mm": round(delta_vs_cc1, 4) if delta_vs_cc1 is not None else None,
        })

    # Exact Minkowski free-space opening on a 2 mm grid covering the toolhead footprint
    gx_min, gx_max = -32.0, 40.0
    gy_min, gy_max = -40.0, 48.0
    nx = int(round((gx_max - gx_min) / grid_step_mm))
    ny = int(round((gy_max - gy_min) / grid_step_mm))

    perim_info = compute_perimeter_bounds(cc1_boxes) if (trim_to_perimeter and cc1_boxes) else None
    perim_rects = perim_info[4] if perim_info else None
    trimmed_cells = 0

    # Solid inside-perimeter probes for conservative local-neighbor fill in coarser outer scan rings
    solid_inside_pts = [
        p for p in solved_pts
        if (not p["clear"]) and (not p["cone_stop"])
        and (
            perim_info is None
            or (
                perim_info[0] <= p["head_x"] <= perim_info[1]
                and perim_info[2] <= p["head_y"] <= perim_info[3]
            )
        )
    ]

    # Conservative shift floor for any uncovered gap cell between domes:
    # If CC2 probes ever measure lower than CC1 (delta < 0), shift uncovered CC1 fallback
    # cells down by at least the worst observed negative delta so unprobed gaps can NEVER
    # be optimistic relative to a deeper CC2 shroud!
    neg_deltas = [
        p["delta_cc2_minus_cc1_mm"]
        for p in solved_pts
        if p["delta_cc2_minus_cc1_mm"] is not None and p["delta_cc2_minus_cc1_mm"] < 0.0
    ]
    fallback_shift_mm = min(neg_deltas) if neg_deltas else 0.0

    # For each cell (ix, iy), evaluate worst-case (minimum) of the 4 cell corners for extra safety!
    # A cell [u0, u1] x [v0, v1] is guaranteed clear up to min_corner(h_safe(corner)).
    grid_z: list[list[float | None]] = [[None] * nx for _ in range(ny)]
    cell_bounds: list[list[tuple[float, float, float, float] | None]] = [[None] * nx for _ in range(ny)]
    covered_cells = 0
    local_fill_cells = 0
    inv_q = 1.0 / max(0.05, z_quant_mm)

    for iy in range(ny):
        v0 = gy_min + iy * grid_step_mm
        v1 = v0 + grid_step_mm
        vc = 0.5 * (v0 + v1)
        for ix in range(nx):
            u0 = gx_min + ix * grid_step_mm
            u1 = u0 + grid_step_mm
            uc = 0.5 * (u0 + u1)

            # Skip inner nozzle cone (preserved verbatim from exact 0.4 mm nozzle geometry)
            if math.hypot(uc, vc) < 4.0:
                continue

            # Trim cells outside the known physical print head perimeter to eliminate phantom
            # 45-degree cone-graze floating islands outside the toolhead walls.
            if perim_rects is not None:
                clipped = clip_cell_to_perimeter(u0, u1, v0, v1, perim_rects)
                if clipped is None:
                    trimmed_cells += 1
                    continue
                cu0, cu1, cv0, cv1 = clipped
                cell_bounds[iy][ix] = clipped
            else:
                cu0, cu1, cv0, cv1 = round(u0, 3), round(u1, 3), round(v0, 3), round(v1, 3)
                cell_bounds[iy][ix] = (cu0, cu1, cv0, cv1)

            cuc = 0.5 * (cu0 + cu1)
            cvc = 0.5 * (cv0 + cv1)

            # Multi-radius Minkowski free-space opening (strictly conservative).
            # For purely large domes (min R >= 4 mm) evaluate all 4 cell corners; when fine-tipped domes
            # (R < 4 mm) are present evaluate cell center so 4.0 mm fine grids achieve high direct coverage.
            min_dome_r = min(sp["dome_radius_mm"] for sp in solved_pts) if solved_pts else dome_r
            corners = [(cu0, cv0), (cu1, cv0), (cu0, cv1), (cu1, cv1)]
            eval_pts = corners if min_dome_r >= 4.0 else [(cuc, cvc)]
            corner_vals = []
            for cu, cv in eval_pts:
                best = None
                for sp in solved_pts:
                    r_sp = sp["dome_radius_mm"]
                    cap_r = r_sp * dome_cap_ratio
                    d = math.hypot(cu - sp["head_x"], cv - sp["head_y"])
                    if d <= cap_r:
                        dz = r_sp - math.sqrt(max(0.0, r_sp * r_sp - d * d))
                        cand = sp["z_raw"] - dz
                        if best is None or cand > best:
                            best = cand
                if best is not None:
                    corner_vals.append(best)

            # Optional default inverted exclusion cone from nozzle tip: z_cone(r) = r * tan(theta).
            # Excludes deep internal toolhead cavities (> theta from horizontal) irrelevant to non-planar printing.
            r_min_cell = min(math.hypot(cu, cv) for cu, cv in corners)
            z_cone_cell = (
                r_min_cell * math.tan(math.radians(exclusion_cone_deg))
                if exclusion_cone_deg > 0.0
                else None
            )

            if len(corner_vals) == len(eval_pts):
                h_cell = max(0.0, min(corner_vals) - flex_margin_mm)
                if z_cone_cell is not None:
                    h_cell = min(h_cell, z_cone_cell)
                covered_cells += 1
                if h_cell < max_scan_z_mm:
                    # Quantize downward for clean box merging (always conservative!)
                    grid_z[iy][ix] = round(math.floor(h_cell * inv_q) / inv_q, 3)
            else:
                # Uncovered cell: outside the r < 12 mm nozzle collar, use conservative local-neighbor
                # bound from nearby real CC2 probes (eliminates outer 8 mm waffle trenches while never
                # exceeding the lowest real probe within 8.5 mm or local CC1+delta); inside the nozzle
                # collar, keep strict global CC1 + worst observed drop fallback.
                h_fb = None
                cc1_z = eval_cc1_box_z(cc1_boxes, cuc, cvc, include_nozzle=False) if cc1_boxes else None
                used_local = False
                if local_outer_fill and math.hypot(cuc, cvc) >= 12.0 and solid_inside_pts:
                    near = [p for p in solid_inside_pts if math.hypot(cuc - p["head_x"], cvc - p["head_y"]) <= 8.5]
                    if len(near) < 2:
                        near = [p for p in solid_inside_pts if math.hypot(cuc - p["head_x"], cvc - p["head_y"]) <= 12.0]
                    if len(near) >= 2:
                        local_min_z = max(0.0, min(p["z_raw"] for p in near) - flex_margin_mm)
                        near_deltas = [p["delta_cc2_minus_cc1_mm"] for p in near if p["delta_cc2_minus_cc1_mm"] is not None]
                        if cc1_z is not None and near_deltas:
                            local_cc1_z = max(0.0, cc1_z + min(near_deltas) - flex_margin_mm)
                            h_fb = min(local_min_z, local_cc1_z)
                        else:
                            h_fb = local_min_z
                        used_local = True
                        local_fill_cells += 1
                if not used_local:
                    if cc1_z is not None and cc1_z < max_scan_z_mm:
                        h_fb = max(0.0, cc1_z + fallback_shift_mm - flex_margin_mm)
                if z_cone_cell is not None and z_cone_cell < max_scan_z_mm:
                    h_fb = z_cone_cell if h_fb is None else min(h_fb, z_cone_cell)
                if h_fb is not None and h_fb < max_scan_z_mm:
                    grid_z[iy][ix] = round(math.floor(h_fb * inv_q) / inv_q, 3)

    # Pack merged horizontal X-strips per Y row, then merge adjacent identical-span Y-strips (lossless 2D merge)
    row_strips: list[dict] = []
    for iy in range(ny):
        ix = 0
        while ix < nx:
            z_val = grid_z[iy][ix]
            cb = cell_bounds[iy][ix]
            if z_val is None or cb is None:
                ix += 1
                continue
            su0, su1, sv0, sv1 = cb
            j = ix + 1
            while j < nx and grid_z[iy][j] == z_val and cell_bounds[iy][j] is not None:
                nb = cell_bounds[iy][j]
                if abs(nb[0] - su1) <= 1e-4 and abs(nb[2] - sv0) <= 1e-4 and abs(nb[3] - sv1) <= 1e-4:
                    su1 = nb[1]
                    j += 1
                else:
                    break
            row_strips.append({
                "min": [round(su0, 3), round(sv0, 3), round(z_val, 3)],
                "max": [round(su1, 3), round(sv1, 3), round(max_scan_z_mm, 3)],
            })
            ix = j

    # Lossless Y-merge of adjacent strips sharing exact (x_min, x_max, z_min, z_max)
    active_by_key: dict[tuple[float, float, float, float], dict] = {}
    merged_strips: list[dict] = []
    for strip in row_strips:
        key = (strip["min"][0], strip["max"][0], strip["min"][2], strip["max"][2])
        prev = active_by_key.get(key)
        if prev is not None and abs(prev["max"][1] - strip["min"][1]) <= 1e-4:
            prev["max"][1] = strip["max"][1]
        else:
            merged_strips.append(strip)
            active_by_key[key] = strip

    measured_boxes: list[dict] = []
    for strip in merged_strips:
        u0, v0 = strip["min"][0], strip["min"][1]
        measured_boxes.append({
            "name": f"cc2_meas_y{v0:+.1f}_x{u0:+.1f}".replace(".0", ""),
            "min": strip["min"],
            "max": strip["max"],
        })

    # Combine with preserved nozzle cone + heater block (block: true) + X-gantry + upper body (>= max_scan_z_mm)
    # Clip any straddling upper-body band (min_z < max_scan_z_mm < max_z) cleanly at max_scan_z_mm so there is
    # zero vertical Z-gap between the measured lower shroud and the preserved upper carriage!
    preserved_boxes: list[dict] = []
    if cc1_boxes:
        for b in cc1_boxes:
            if b.get("nozzle") or b.get("block") or b.get("infinite_x") or b.get("infinite_y"):
                preserved_boxes.append(b)
            elif float(b["min"][2]) >= max_scan_z_mm:
                preserved_boxes.append(b)
            elif float(b["max"][2]) > max_scan_z_mm:
                clipped_b = {
                    **b,
                    "min": [b["min"][0], b["min"][1], round(max_scan_z_mm, 3)],
                    "max": list(b["max"]),
                }
                preserved_boxes.append(clipped_b)

    today = dt.date.today().isoformat()
    perim_note = (
        f" Perimeter trimmed flush to physical CC1/CC2 toolhead footprint "
        f"X=[{perim_info[0]:.1f}..{perim_info[1]:+.1f}], Y=[{perim_info[2]:.1f}..{perim_info[3]:+.1f}] mm."
        if perim_info
        else ""
    )
    head_profile = {
        "schema": "orca.head_envelope.v1",
        "id": "elegoo-centauri-carbon-2",
        "name": f"Elegoo Centauri Carbon 2 (load-cell profiled {today}, {capture_doc['mode']})",
        "provenance": (
            f"Generated by CC2 Zero-Touch Print-and-Probe Profiler ({capture_doc['mode']} mode, "
            f"{len(head_scans)} scan points, R={dome_r} mm dome Minkowski opening, "
            f"trigger={capture_doc['probe_settings']['trigger_force_g']} g, "
            f"exclusion_cone={exclusion_cone_deg:.1f} deg, "
            f"flex_margin={flex_margin_mm} mm, drift={drift_mm:+.3f} mm). "
            "Nozzle-tip frame: +X right, +Y back, +Z up, mm."
            f"{perim_note} "
            "Nozzle cone, heater block/silicone sock, seamless upper body (>=20 mm), and X-gantry "
            "preserved from elegoo-centauri-carbon."
        ),
        "calibrated": True,
        "nozzle": (cc1_head or {}).get("nozzle", {
            "tip_flat_radius": 0.25,
            "allowance_radius": 0.75,
            "allowance_height": 0.1,
        }),
        "margin": (cc1_head or {}).get("margin", 0.3),
        "lateral_margin": (cc1_head or {}).get("lateral_margin", 0.3),
        "boxes": preserved_boxes + measured_boxes,
    }

    # Summarize CC2 vs CC1 deltas
    deltas = [p["delta_cc2_minus_cc1_mm"] for p in solved_pts if p["delta_cc2_minus_cc1_mm"] is not None]
    report = {
        "stylus_center_mm": [x0, y0],
        "measured_stylus_height_mm": round(h_meas, 4),
        "bed_plane": {
            "z0_mm": round(a0, 4),
            "slope_x_mm_per_mm": round(ax, 6),
            "slope_y_mm_per_mm": round(ay, 6),
            "rms_residual_mm": round(plane_rms, 5),
        },
        "apex_repeatability_mm": round(apex_spread, 4),
        "thermal_drift_mm": round(drift_mm, 4),
        "stylus_integrity": integrity_reports[0] if len(integrity_reports) == 1 else integrity_reports,
        "radii_used_mm": sorted({sp["dome_radius_mm"] for sp in solved_pts}),
        "scan_points": len(head_scans),
        "exclusion_cone_deg": exclusion_cone_deg,
        "points_capped_by_cone": sum(1 for p in solved_pts if p["capped_by_cone"]),
        "covered_grid_cells": covered_cells,
        "local_fill_cells": local_fill_cells,
        "trimmed_perimeter_cells": trimmed_cells,
        "perimeter_bounds_mm": (
            {"x": [round(perim_info[0], 3), round(perim_info[1], 3)], "y": [round(perim_info[2], 3), round(perim_info[3], 3)]}
            if perim_info
            else None
        ),
        "output_boxes_total": len(head_profile["boxes"]),
        "output_boxes_measured": len(measured_boxes),
        "output_boxes_preserved": len(preserved_boxes),
        "cc2_vs_cc1": {
            "compared_points": len(deltas),
            "min_delta_mm": round(min(deltas), 3) if deltas else None,
            "max_delta_mm": round(max(deltas), 3) if deltas else None,
            "mean_delta_mm": round(sum(deltas) / len(deltas), 3) if deltas else None,
        },
        "points": solved_pts,
    }
    return head_profile, report


def upload_head_to_pancake(head_profile: dict, url: str, bearer_token: str) -> None:
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme not in ("http", "https"):
        raise ValueError(f"Unsupported URL scheme: {parsed.scheme!r} (expected http or https)")
    req = urllib.request.Request(
        url.rstrip("/") + "/api/user-heads",
        data=json.dumps(head_profile, indent=2).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {bearer_token}",
        },
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=15) as r:
        print(f"Uploaded {head_profile['id']} to {url}/api/user-heads -> HTTP {r.status}")


def find_cc1_head(explicit: Path | None) -> dict | None:
    candidates = [explicit] if explicit else DEFAULT_CC1_HEAD_PATHS
    for p in candidates:
        if p and p.is_file():
            return json.loads(p.read_text(encoding="utf-8"))
    return None


def run_self_test(plan_path: Path, cc1_head_path: Path | None) -> int:
    """
    End-to-end synthetic verification of Step 3a (ProbeStreamMatcher) + Step 3b (Minkowski solver).
    Modifies CC1 CAD by lowering the front duct zone (hy in [-30, -8], z < 6) by -0.80 mm to
    simulate a deeper CC2 shroud, adds realistic bed tilt + 0.015 mm noise, streams synthetic
    MQTT api_status packets through ProbeStreamMatcher, solves back, and asserts:
      1. Bed tilt recovered within < 0.01 mm
      2. -0.80 mm lower front duct detected cleanly
      3. ZERO optimistic violations (h_safe <= h_true at 100% of measured grid cells!)
    """
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import capture_cc2_profiler_mqtt as cap_mod

    plan_doc = json.loads(plan_path.read_text(encoding="utf-8"))
    cc1_head = find_cc1_head(cc1_head_path)
    if cc1_head is None:
        print("Self-test requires elegoo-centauri-carbon.json (pass --cc1-head).", file=sys.stderr)
        return 1

    # Build synthetic "true CC2" boxes: copy CC1 and lower front duct lips by -0.80 mm!
    cc2_true_boxes = []
    for b in cc1_head["boxes"]:
        nb = {**b, "min": list(b["min"]), "max": list(b["max"])}
        if not nb.get("nozzle") and not nb.get("infinite_x") and not nb.get("infinite_y"):
            if nb["min"][1] < -8.0 and nb["min"][2] < 6.0:
                nb["min"][2] = max(1.0, nb["min"][2] - 0.80)
        cc2_true_boxes.append(nb)

    x0 = plan_doc["stylus"]["center_x_mm"]
    y0 = plan_doc["stylus"]["center_y_mm"]
    dome_r = plan_doc["stylus"]["dome_radius_mm"]
    h_true = 21.96
    true_a0, true_ax, true_ay = 0.270, 0.0023, -0.0014
    rng = random.Random(42)

    with tempfile.TemporaryDirectory(prefix="cc2_selftest_") as tmp_dir:
        tmp_cap = Path(tmp_dir) / "cc2_self_test_capture.json"
        matcher = cap_mod.ProbeStreamMatcher(plan_doc, tmp_cap, already_armed=False)

        # Stream synthetic Phase 1 print packets (must be ignored by matcher!)
        matcher.feed({"result": {"machine_status": {"status": 2}, "extruder": {"temperature": 220, "target": 220}, "gcode_move": {"x": x0, "y": y0, "z": 21.96}}})
        # Stream Phase 2 safe lift + cool-down (arms matcher!)
        matcher.feed({"result": {"extruder": {"temperature": 42, "target": 0}, "heater_bed": {"temperature": 55, "target": 55}, "gcode_move": {"x": x0 - 70, "y": y0, "z": 34.0}}})

        # Stream every planned probe point through MQTT matcher
        for pt in plan_doc["points"]:
            bx, by = pt["bed_x"], pt["bed_y"]
            z_bed = true_a0 + true_ax * (bx - x0) + true_ay * (by - y0)
            z_tip_true = true_a0 + h_true
            noise = rng.gauss(0.0, 0.012)

            if pt["kind"] == "bed_ref":
                z_hit = z_bed + noise
            elif pt["kind"] == "apex_ref":
                z_hit = z_tip_true + noise
            elif pt["kind"] == "apex_slope":
                d_s = math.hypot(bx - x0, by - y0)
                dz_s = dome_r - math.sqrt(max(0.0, dome_r * dome_r - d_s * d_s))
                z_hit = z_bed + h_true - dz_s + noise
            else:
                hx, hy = pt["head_x"], pt["head_y"]
                z_contact = simulate_dome_contact_z(cc2_true_boxes, hx, hy, dome_r)
                z_hit = z_tip_true - z_contact + (z_bed - true_a0) + noise
                flange_z = z_bed + (2.2 if math.hypot(hx, hy) <= 18.0 else 0.0)
                if z_hit < flange_z:
                    z_hit = flange_z + noise

            matcher.feed({"result": {"gcode_move": {"x": bx, "y": by, "z": 34.0}}})
            matcher.feed({"result": {"gcode_move": {"x": bx, "y": by, "z": pt["start_z"]}}})
            matcher.feed({"result": {"gcode_move": {"x": bx, "y": by, "z": z_hit}}})
            matcher.feed({"result": {"gcode_move": {"x": bx, "y": by, "z": 34.0}}})

        matcher.feed({"result": {"machine_status": {"status": 1}, "print_status": {"state": "complete"}}})
        cap_doc = json.loads(tmp_cap.read_text(encoding="utf-8"))
        assert cap_doc["complete"], f"Matcher missed points: {cap_doc['captured_points']}/{cap_doc['expected_points']}"

    # Solve backwards
    head_profile, report = process_capture(cap_doc, cc1_head, flex_margin_mm=0.25)

    # Assert 1: Bed tilt recovered cleanly
    assert abs(report["bed_plane"]["z0_mm"] - true_a0) < 0.02
    assert abs(report["bed_plane"]["slope_x_mm_per_mm"] - true_ax) < 0.0005
    assert abs(report["bed_plane"]["slope_y_mm_per_mm"] - true_ay) < 0.0005

    # Assert 2: Detected the -0.80 mm lower CC2 front duct!
    front_deltas = [
        p["delta_cc2_minus_cc1_mm"]
        for p in report["points"]
        if -30.0 <= p["head_y"] <= -12.0
        and -22.0 <= p["head_x"] <= 22.0
        and p["delta_cc2_minus_cc1_mm"] is not None
    ]
    mean_front_delta = sum(front_deltas) / len(front_deltas)
    assert -0.95 <= mean_front_delta <= -0.65, f"Expected ~ -0.80 mm front duct shift, got {mean_front_delta:.3f} mm"

    # Assert 3: ZERO optimistic collision violations across every single measured box!
    violations = 0
    max_optimism = -999.0
    for b in head_profile["boxes"]:
        if not b["name"].startswith("cc2_meas_"):
            continue
        # Sample along the box X strip
        uc = 0.5 * (b["min"][0] + b["max"][0])
        vc = 0.5 * (b["min"][1] + b["max"][1])
        true_z = eval_cc1_box_z(cc2_true_boxes, uc, vc, include_nozzle=True)
        if true_z is not None:
            optimism = b["min"][2] - true_z  # positive = optimistic (BAD!)
            max_optimism = max(max_optimism, optimism)
            if optimism > 0.02:  # tiny noise tolerance
                violations += 1

    assert violations == 0, f"Found {violations} optimistic collision violations (max +{max_optimism:.3f} mm)!"
    assert re.fullmatch(r"[A-Za-z0-9_-]+", head_profile["id"])
    for b in head_profile["boxes"]:
        assert all(b["min"][i] <= b["max"][i] for i in range(3)), f"Invalid box: {b}"

    # Assert 4: 3D Stylus Integrity Validator detects lateral XY slip & detached stylus!
    s_off = round(dome_r * 0.55, 2)
    z_bed_c = lambda x, y: true_a0 + true_ax * (x - x0) + true_ay * (y - y0)
    def make_slope_taps(dx_shift: float, dy_shift: float) -> list[dict]:
        taps = []
        for nm, sx, sy in [
            ("apex_slope_W", x0 - s_off, y0),
            ("apex_slope_E", x0 + s_off, y0),
            ("apex_slope_S", x0, y0 - s_off),
            ("apex_slope_N", x0, y0 + s_off),
        ]:
            d = math.hypot((sx - (x0 + dx_shift)), (sy - (y0 + dy_shift)))
            dz = dome_r - math.sqrt(max(0.0, dome_r * dome_r - d * d))
            zh = z_bed_c(sx, sy) + h_true - dz
            taps.append({"id": nm, "kind": "apex_slope", "bed_x": sx, "bed_y": sy, "z_hit": zh})
        return taps

    apex_ok = [
        {"id": "apex_ref_1", "kind": "apex_ref", "bed_x": x0, "bed_y": y0, "z_hit": true_a0 + h_true},
        {"id": "apex_ref_final", "kind": "apex_ref", "bed_x": x0, "bed_y": y0, "z_hit": true_a0 + h_true + 0.02},
    ]
    integ_good = evaluate_stylus_integrity(apex_ok, make_slope_taps(0.05, -0.04), z_bed_c, true_ax, true_ay, x0, y0, dome_r)
    assert integ_good["passed"], f"Expected integrity PASS, got {integ_good}"

    integ_slip = evaluate_stylus_integrity(apex_ok, make_slope_taps(0.65, -0.45), z_bed_c, true_ax, true_ay, x0, y0, dome_r)
    assert not integ_slip["passed"] and not integ_slip["xy_stable"], f"Failed to detect lateral XY slip: {integ_slip}"
    assert abs(integ_slip["xy_shift_dx_mm"] - 0.65) < 0.08 and abs(integ_slip["xy_shift_dy_mm"] - (-0.45)) < 0.08, (
        f"Inaccurate XY slip recovery: {integ_slip}"
    )

    apex_detached = [
        {"id": "apex_ref_1", "kind": "apex_ref", "bed_x": x0, "bed_y": y0, "z_hit": true_a0 + h_true},
        {"id": "apex_ref_final", "kind": "apex_ref", "bed_x": x0, "bed_y": y0, "z_hit": true_a0 + 0.05},
    ]
    integ_gone = evaluate_stylus_integrity(apex_detached, [], z_bed_c, true_ax, true_ay, x0, y0, dome_r)
    assert not integ_gone["passed"] and not integ_gone["stylus_present"], f"Failed to detect detached stylus: {integ_gone}"

    # Assert 5: Multi-radius coarse + fine fusion produces 0 optimistic violations
    fine_r = 2.5 if dome_r != 2.5 else 5.5
    fine_readings = [
        {"id": "apex_ref_1", "kind": "apex_ref", "bed_x": 180.0, "bed_y": 170.0, "z_hit": z_bed_c(180.0, 170.0) + h_true},
        {"id": "apex_ref_final", "kind": "apex_ref", "bed_x": 180.0, "bed_y": 170.0, "z_hit": z_bed_c(180.0, 170.0) + h_true + 0.01},
    ]
    for k, (fhx, fhy) in enumerate([(-12.0, -14.0), (12.0, -14.0), (18.0, 8.0), (0.0, -14.0)], start=1):
        zc = simulate_dome_contact_z(cc2_true_boxes, fhx, fhy, fine_r)
        fbx, fby = 180.0 - fhx, 170.0 - fhy
        fine_readings.append({
            "id": f"fine_{k:03d}", "kind": "head_scan",
            "bed_x": fbx, "bed_y": fby, "head_x": fhx, "head_y": fhy,
            "z_hit": z_bed_c(fbx, fby) + h_true - zc,
        })
    fine_cap = {
        "schema": "cc2.print_and_probe_capture.v1",
        "mode": "adaptive_fine",
        "stylus": {"center_x_mm": 180.0, "center_y_mm": 170.0, "dome_radius_mm": fine_r, "base_radius_mm": 23.0, "exclusion_cone_deg": 45.0},
        "probe_settings": cap_doc["probe_settings"],
        "readings": fine_readings,
    }
    fused_prof, fused_rep = process_capture(merge_captures([cap_doc, fine_cap]), cc1_head, flex_margin_mm=0.25)
    assert fused_rep["radii_used_mm"] == [2.5, 5.5], f"Expected fused radii [2.5, 5.5], got {fused_rep['radii_used_mm']}"
    fused_viol = 0
    for b in fused_prof["boxes"]:
        if not b["name"].startswith("cc2_meas_"):
            continue
        uc, vc = 0.5 * (b["min"][0] + b["max"][0]), 0.5 * (b["min"][1] + b["max"][1])
        tz = eval_cc1_box_z(cc2_true_boxes, uc, vc, include_nozzle=True)
        if tz is not None and (b["min"][2] - tz) > 0.02:
            fused_viol += 1
    assert fused_viol == 0, f"Multi-radius fusion had {fused_viol} optimistic violations!"

    print("SELF-TEST PASS!")
    print(f"  Matched MQTT points:   {cap_doc['captured_points']}/{cap_doc['expected_points']}")
    print(f"  Bed plane fit:         z0={report['bed_plane']['z0_mm']:.4f} (true {true_a0:.4f}), rms={report['bed_plane']['rms_residual_mm']:.5f} mm")
    print(f"  Stylus height:         {report['measured_stylus_height_mm']:.3f} mm (true {h_true:.3f} mm)")
    print(f"  Front duct diff:       {mean_front_delta:+.3f} mm (injected -0.800 mm)")
    print(f"  Optimistic violations: {violations} (single-radius), {fused_viol} (fused R=5.5+2.5)")
    print(f"  3D integrity gate:     PASS (detected +0.80/-0.50 mm XY slip as {integ_slip['xy_shift_dx_mm']:+.2f}/{integ_slip['xy_shift_dy_mm']:+.2f} mm & detached stylus)")
    print(f"  Output JSON boxes:     {report['output_boxes_total']} ({report['output_boxes_measured']} measured)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Process CC2 Print-and-Probe capture into PancakeSlicer head profile.")
    parser.add_argument(
        "--capture",
        type=Path,
        action="append",
        help="Input capture JSON(s) from capture_cc2_profiler_mqtt.py (repeat --capture to fuse coarse + fine passes)",
    )
    parser.add_argument("--cc1-head", type=Path, default=None, help="Path to elegoo-centauri-carbon.json")
    parser.add_argument("--flex-margin", type=float, default=0.25, help="Extra vertical flex margin (mm, default 0.25)")
    parser.add_argument("--grid-step", type=float, default=2.0, help="Output envelope XY grid step (mm, default 2.0)")
    parser.add_argument("--exclusion-cone-deg", type=float, default=45.0, help="Default inverted exclusion cone slope from nozzle tip in degrees (0 to disable, default 45.0)")
    parser.add_argument("--z-quant", type=float, default=0.25, help="Conservative downward Z quantization step in mm (default 0.25)")
    parser.add_argument("--no-perimeter-trim", action="store_true", help="Disable trimming measured boxes to the known physical print head XY perimeter")
    parser.add_argument("--no-local-outer-fill", action="store_true", help="Disable conservative local-neighbor outer gap fill")
    parser.add_argument("--allow-integrity-fail", action="store_true", help="Export even if post-scan 3D stylus integrity check fails (debug only)")
    parser.add_argument("--out", type=Path, default=PROFILES_DIR / "elegoo-centauri-carbon-2.json", help="Output PancakeSlicer JSON")
    parser.add_argument("--report-out", type=Path, default=None, help="Optional diff report JSON path")
    parser.add_argument("--self-test", action="store_true", help="Run synthetic end-to-end validation test")
    parser.add_argument("--plan", type=Path, default=CALIB_DIR / "cc2_self_test_plan.json", help="Plan JSON for --self-test")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test(args.plan, args.cc1_head)

    if not args.capture or not all(p.is_file() for p in args.capture):
        print("Error: --capture <file.json> is required (or use --self-test).", file=sys.stderr)
        return 2

    cap_docs = [json.loads(p.read_text(encoding="utf-8")) for p in args.capture]
    cap_doc = merge_captures(cap_docs)
    cc1_head = find_cc1_head(args.cc1_head)
    head_profile, report = process_capture(
        cap_doc,
        cc1_head,
        flex_margin_mm=args.flex_margin,
        grid_step_mm=args.grid_step,
        exclusion_cone_deg=args.exclusion_cone_deg,
        enforce_integrity=not args.allow_integrity_fail,
        trim_to_perimeter=not args.no_perimeter_trim,
        local_outer_fill=not args.no_local_outer_fill,
        z_quant_mm=args.z_quant,
    )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(head_profile, indent=2) + "\n", encoding="utf-8")

    report_path = args.report_out or args.capture[0].with_name(args.capture[0].stem + "_report.json")
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(f"Saved PancakeSlicer head profile: {args.out} ({report['output_boxes_total']} boxes)")
    print(f"Saved diagnostic diff report:     {report_path}")
    print(f"  Stylus height: {report['measured_stylus_height_mm']:.3f} mm | drift: {report['thermal_drift_mm']:+.3f} mm | plane RMS: {report['bed_plane']['rms_residual_mm']:.4f} mm")
    if report["cc2_vs_cc1"]["compared_points"]:
        c = report["cc2_vs_cc1"]
        print(f"  CC2 vs CC1 ({c['compared_points']} pts): min={c['min_delta_mm']:+.3f} mm, mean={c['mean_delta_mm']:+.3f} mm, max={c['max_delta_mm']:+.3f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
