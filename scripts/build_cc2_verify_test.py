#!/usr/bin/env python3
"""
3rd Probe Post-Scan Clearance Verification ("Canary Crash-Test") Generator & Evaluator.

Workflow (runs AFTER the main profile scan completes and `elegoo-centauri-carbon-2.json` is built):
  1. Phase 1 (Print): Prints the tall, slender Ø4.4 mm x 22 mm breakaway canary probe
     (`calibration/cc2_verification_canary_base.gcode`) at bed center `(x0, y0)`.
  2. Phase 2 (Cold-Bed Cool-Down): Turns BOTH nozzle (`M104 S0`) and bed (`M140 S0`) OFF
     and runs fans for 4 min so Textured PEI cools to <= 35 C — making the Ø14 mm foot a
     low-force breakaway fuse if anything grazes it.
  3. Phase 3 (Before-Test 3D Check): Runs bare-bed ref + opening apex + 4 symmetric
     +/-1.21 mm dome-slope taps at `TRIGGER=120` to record exact initial `(X, Y, Z)`.
  4. Phase 4 (High-Speed Non-Planar Contour-Following Sweep): Continuously follows the
     3D underside contour of `elegoo-centauri-carbon-2.json` at high print speed
     (`F9000` = 150 mm/s, `M204 S4000`, `SQUARE_CORNER_VELOCITY=5`) across 192 tight
     parallel passes (~2.0 mm spacing) in all 4 directions:
       - X raster passes (`hy` every 2.0 mm across [-40, +48])
       - Y raster passes (`hx` every 2.0 mm across [-32, +40])
       - +45° diagonal passes (2.0 mm perpendicular spacing)
       - -45° diagonal passes (2.0 mm perpendicular spacing)
     At every 2.0 mm point along each pass, `Z = H_canary - h_contact(hx, hy) + margin`
     (default `+0.45 mm` margin), simulating real high-speed non-planar printing right
     against the slender canary shaft & dome.
  5. Phase 5 (After-Test 3D Check): Re-taps apex + 4 dome-slope taps at `TRIGGER=120`, restores
     `TRIGGER=200`, and parks at `Z=80`.
     - Same (X, Y, Z) within tolerances -> PASS (zero collisions!)
     - Shifted or missing -> FAIL (toolhead crashed into canary!)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_cc2_profiler_gcode as gen
import process_cc2_head_profile as proc

ROOT_DIR = Path(__file__).resolve().parent.parent
CALIB_DIR = ROOT_DIR / "data"
GCODE_DIR = ROOT_DIR / "gcode"
PROFILES_DIR = ROOT_DIR / "profiles"

CANARY_HEIGHT_MM = 22.0
CANARY_RADIUS_MM = 2.2
CANARY_LATERAL_MARGIN_MM = 0.50
CANARY_FOOT_RADIUS_MM = 7.0
CANARY_FOOT_TOP_Z_MM = 3.5
DEFAULT_CANARY_BASE = CALIB_DIR / "cc2_verification_canary_base.gcode"
DEFAULT_PROFILE = PROFILES_DIR / "elegoo-centauri-carbon-2.json"

SWEEP_X_MIN, SWEEP_X_MAX = -32.0, 40.0
SWEEP_Y_MIN, SWEEP_Y_MAX = -40.0, 48.0


def eval_canary_safe_z(
    boxes: list[dict],
    hx: float,
    hy: float,
    margin_mm: float,
    lateral_margin_mm: float = CANARY_LATERAL_MARGIN_MM,
    floor_z_mm: float = 2.5,
    canary_radius_mm: float = CANARY_RADIUS_MM,
    foot_radius_mm: float = CANARY_FOOT_RADIUS_MM,
    foot_top_z_mm: float = CANARY_FOOT_TOP_Z_MM,
    fillet_radius_mm: float = 0.0,
) -> float:
    """
    Compute lowest safe nozzle Z over the canary/stylus at offset (hx, hy) with vertical
    `margin_mm` and lateral shaft clearance `lateral_margin_mm`.
    Checks:
      1. Top hemisphere (R=canary_radius_mm, apex H=22.0 mm) + vertical cylinder shaft
      2. Optional tangent concave base fillet (R=fillet_radius_mm, Z=foot_top_z -> foot_top_z+R)
      3. Base adhesion foot (R=foot_radius_mm, Z <= foot_top_z_mm)
    """
    r_dome = canary_radius_mm
    r_cyl = r_dome + lateral_margin_mm
    r_fillet_outer = r_dome + fillet_radius_mm + lateral_margin_mm
    h_cyl_top = CANARY_HEIGHT_MM - r_dome

    z_from_tower = 0.0
    z_from_foot = 0.0
    for b in boxes:
        if b.get("infinite_x") or b.get("infinite_y"):
            continue
        cx = min(max(hx, float(b["min"][0])), float(b["max"][0]))
        cy = min(max(hy, float(b["min"][1])), float(b["max"][1]))
        d = math.hypot(cx - hx, cy - hy)
        z_box = float(b["min"][2])
        if d <= r_cyl:
            if d <= r_dome:
                h_canary = h_cyl_top + math.sqrt(max(0.0, r_dome * r_dome - d * d))
            else:
                h_canary = h_cyl_top
            cand = (h_canary - z_box) + margin_mm
            if cand > z_from_tower:
                z_from_tower = cand
        elif fillet_radius_mm > 0.0 and d <= r_fillet_outer:
            d_eff = max(r_dome, d - lateral_margin_mm)
            dx_c = (r_dome + fillet_radius_mm) - d_eff
            h_fillet = (foot_top_z_mm + fillet_radius_mm) - math.sqrt(max(0.0, fillet_radius_mm * fillet_radius_mm - dx_c * dx_c))
            cand = (h_fillet - z_box) + margin_mm
            if cand > z_from_tower:
                z_from_tower = cand
        if (not b.get("nozzle")) and d <= (foot_radius_mm + lateral_margin_mm):
            cand_f = (foot_top_z_mm - z_box) + margin_mm
            if cand_f > z_from_foot:
                z_from_foot = cand_f

    return round(max(floor_z_mm, z_from_tower, z_from_foot), 2)


def generate_contour_passes(
    boxes: list[dict],
    x0: float,
    y0: float,
    margin_mm: float = 0.45,
    lateral_margin_mm: float = CANARY_LATERAL_MARGIN_MM,
    line_step_mm: float = 2.0,
    seg_step_mm: float = 2.0,
    canary_radius_mm: float = CANARY_RADIUS_MM,
    foot_radius_mm: float = CANARY_FOOT_RADIUS_MM,
    foot_top_z_mm: float = CANARY_FOOT_TOP_Z_MM,
    fillet_radius_mm: float = 0.0,
) -> tuple[list[tuple[str, list[tuple[float, float, float]]]], dict]:
    """Generate 4-direction (X, Y, +45°, -45°) contour-following passes in bed coordinates."""
    z_at = lambda hx, hy: eval_canary_safe_z(
        boxes, hx, hy, margin_mm,
        lateral_margin_mm=lateral_margin_mm,
        canary_radius_mm=canary_radius_mm,
        foot_radius_mm=foot_radius_mm,
        foot_top_z_mm=foot_top_z_mm,
        fillet_radius_mm=fillet_radius_mm,
    )
    passes: list[tuple[str, list[tuple[float, float, float]]]] = []

    def to_bed(hx: float, hy: float) -> tuple[float, float, float]:
        return (round(x0 - hx, 3), round(y0 - hy, 3), z_at(hx, hy))

    # 1. X passes
    y = SWEEP_Y_MIN
    flip = False
    n_x = int(round((SWEEP_X_MAX - SWEEP_X_MIN) / seg_step_mm)) + 1
    while y <= SWEEP_Y_MAX + 1e-6:
        xs = [SWEEP_X_MIN + i * seg_step_mm for i in range(n_x)]
        if flip:
            xs.reverse()
        passes.append(("X", [to_bed(xv, y) for xv in xs]))
        flip = not flip
        y += line_step_mm

    # 2. Y passes
    x = SWEEP_X_MIN
    flip = False
    n_y = int(round((SWEEP_Y_MAX - SWEEP_Y_MIN) / seg_step_mm)) + 1
    while x <= SWEEP_X_MAX + 1e-6:
        ys = [SWEEP_Y_MIN + i * seg_step_mm for i in range(n_y)]
        if flip:
            ys.reverse()
        passes.append(("Y", [to_bed(x, yv) for yv in ys]))
        flip = not flip
        x += line_step_mm

    # 3 & 4. Diagonal +45° and -45° passes (2.0 mm perpendicular line spacing)
    for sign, label in ((-1, "DIAG+45"), (+1, "DIAG-45")):
        dp = line_step_mm * math.sqrt(2.0)
        ds = seg_step_mm / math.sqrt(2.0)
        p_vals = [
            SWEEP_X_MIN + sign * SWEEP_Y_MIN,
            SWEEP_X_MIN + sign * SWEEP_Y_MAX,
            SWEEP_X_MAX + sign * SWEEP_Y_MIN,
            SWEEP_X_MAX + sign * SWEEP_Y_MAX,
        ]
        p = min(p_vals)
        p_max = max(p_vals)
        fl = False
        while p <= p_max + 1e-6:
            pts_d = []
            xv = SWEEP_X_MIN
            while xv <= SWEEP_X_MAX + 1e-6:
                yv = sign * (p - xv)
                if SWEEP_Y_MIN - 1e-6 <= yv <= SWEEP_Y_MAX + 1e-6:
                    pts_d.append(to_bed(xv, yv))
                xv += ds
            if len(pts_d) >= 2:
                if fl:
                    pts_d.reverse()
                passes.append((label, pts_d))
                fl = not fl
            p += dp

    total_pts = sum(len(pts) for _, pts in passes)
    total_dist_mm = sum(
        math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        for _, pts in passes
        for i in range(1, len(pts))
    )
    min_z = min(pt[2] for _, pts in passes for pt in pts)
    return passes, {
        "passes": len(passes),
        "segments": total_pts,
        "sweep_distance_m": round(total_dist_mm / 1000.0, 2),
        "min_z_mm": min_z,
    }


def build_canary_plan_and_gcode(
    base_gcode: Path | None,
    profile_path: Path,
    test_margin_mm: float = 0.45,
    lateral_margin_mm: float = CANARY_LATERAL_MARGIN_MM,
    cool_seconds: int = 240,
    sweep_feed_mm_min: int = 9000,
    sweep_accel: int = 4000,
    line_step_mm: float = 2.0,
    reuse_stylus: bool = False,
    stylus_x: float = 128.0,
    stylus_y: float = 126.5,
    canary_radius_mm: float = CANARY_RADIUS_MM,
    foot_radius_mm: float = CANARY_FOOT_RADIUS_MM,
    foot_top_z_mm: float = CANARY_FOOT_TOP_Z_MM,
    fillet_radius_mm: float = 0.0,
) -> tuple[list[dict], dict, str, dict]:
    if reuse_stylus:
        prefix = ""
        config_tail = ""
        x0, y0, max_z = stylus_x, stylus_y, CANARY_HEIGHT_MM
    else:
        assert base_gcode is not None
        base_text = base_gcode.read_text(encoding="utf-8", errors="ignore")
        prefix, config_tail, x0, y0, max_z = gen.extract_stylus_center_and_split(base_text)
    profile = json.loads(profile_path.read_text(encoding="utf-8"))
    boxes = profile["boxes"]

    probe_plan: list[dict] = []
    probe_plan.append({
        "id": "bed_ref_W",
        "kind": "bed_ref",
        "bed_x": round(x0 - gen.BED_REF_RADIUS_MM, 3),
        "bed_y": round(y0, 3),
        "head_x": None,
        "head_y": None,
        "start_z": gen.BED_PROBE_START_Z,
    })

    slope_off = round(canary_radius_mm * 0.55, 2)  # 1.21 mm for R=2.2, 1.38 mm for R=2.5
    for phase_tag, apex_id in (("open", "apex_ref_1"), ("close", "apex_ref_final")):
        pts_phase = [{
            "id": apex_id,
            "kind": "apex_ref",
            "bed_x": round(x0, 3),
            "bed_y": round(y0, 3),
            "head_x": 0.0,
            "head_y": 0.0,
            "start_z": gen.APEX_PROBE_START_Z,
        }]
        for sname, sdx, sdy in (
            (f"canary_{phase_tag}_slope_W", -slope_off, 0.0),
            (f"canary_{phase_tag}_slope_E", +slope_off, 0.0),
            (f"canary_{phase_tag}_slope_S", 0.0, -slope_off),
            (f"canary_{phase_tag}_slope_N", 0.0, +slope_off),
        ):
            pts_phase.append({
                "id": sname,
                "kind": "apex_slope",
                "bed_x": round(x0 + sdx, 3),
                "bed_y": round(y0 + sdy, 3),
                "head_x": round(-sdx, 3),
                "head_y": round(-sdy, 3),
                "start_z": gen.APEX_PROBE_START_Z,
            })
        if phase_tag == "open":
            probe_plan.extend(pts_phase)
        else:
            # Phase 5 sentinel gate 70 mm EAST of stylus (outside sweep box) so Phase 4 sweep
            # passes over the stylus can NEVER prematurely trigger Phase 5 capture!
            bed_post = {
                "id": "bed_ref_post",
                "kind": "bed_ref",
                "bed_x": round(x0 + gen.BED_REF_RADIUS_MM, 3),
                "bed_y": round(y0, 3),
                "head_x": None,
                "head_y": None,
                "start_z": gen.BED_PROBE_START_Z,
            }
            close_pts = [bed_post] + pts_phase

    passes, sweep_stats = generate_contour_passes(
        boxes, x0, y0, margin_mm=test_margin_mm, lateral_margin_mm=lateral_margin_mm, line_step_mm=line_step_mm, seg_step_mm=1.0,
        canary_radius_mm=canary_radius_mm,
        foot_radius_mm=foot_radius_mm,
        foot_top_z_mm=foot_top_z_mm,
        fillet_radius_mm=fillet_radius_mm,
    )

    park_x = round(x0 - gen.BED_REF_RADIUS_MM, 3)
    park_y = round(y0, 3)

    if reuse_stylus:
        pre_lines = [
            "; EXECUTABLE_BLOCK_START",
            ";==========================================================================",
            f"; CC2 REUSE-STYLUS HIGH-SPEED NON-PLANAR CONTOUR CANARY TEST (margin=+{test_margin_mm:.2f} mm, step={line_step_mm:.1f} mm)",
            f"; Reusing existing stylus at ({x0:.3f}, {y0:.3f}), H={CANARY_HEIGHT_MM:.2f} mm, R={canary_radius_mm:.2f} mm, fillet={fillet_radius_mm:.2f} mm",
            f"; 4-axis sweep: {sweep_stats['passes']} passes, {sweep_stats['sweep_distance_m']} m @ F{sweep_feed_mm_min}",
            ";==========================================================================",
            "",
            "; --- PHASE 1+2: SAFE STYLUS-ON-BED HOMING & NOZZLE/BED COOL-DOWN ---",
            "SET_KINEMATIC_POSITION Z=10",
            "G90",
            "G1 Z45.00 F1200 ; clear 22 mm stylus vertically BEFORE homing XY",
            "M400",
            "G28 ; homes XY at Z>=45, homes Z at rear-left (52.5, 264.0) 156 mm clear of stylus",
            f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F} ; safe travel Z before any XY move",
            "M400",
            "M104 S0 ; shut off CC2 post-G28 140 C warm-up immediately",
            "M140 S0 ; bed OFF so stylus becomes a low-force breakaway fuse during high-speed sweep",
            f"M204 S{gen.SCAN_ACCEL}",
            f"SET_VELOCITY_LIMIT ACCEL={gen.SCAN_ACCEL}",
            f"G1 X{park_x:.3f} Y{park_y:.3f} F{gen.TRAVEL_F}",
            "M106 S255",
            "M106 P2 S200",
            "M400",
            f"G4 P{cool_seconds * 1000} ; cool nozzle & bed before crash test",
            "M106 S0",
            "M106 P2 S0",
            "M400",
            f"G4 P{gen.FAN_SETTLE_MS}",
            "BED_MESH_CLEAR",
            f"LOAD_CELL_SET TRIGGER={gen.PROBE_TRIGGER_G}",
            "M400",
            "",
            "; --- PHASE 3: BEFORE-TEST 3D STYLUS PRESENCE & POSITION CHECK ---",
        ]
    else:
        pre_lines = [
            "",
            ";==========================================================================",
            f"; CC2 HIGH-SPEED NON-PLANAR CONTOUR CANARY TEST (margin=+{test_margin_mm:.2f} mm, step={line_step_mm:.1f} mm)",
            f"; Canary at ({x0:.3f}, {y0:.3f}), H={CANARY_HEIGHT_MM:.2f} mm, R={canary_radius_mm:.2f} mm",
            f"; 4-axis sweep: {sweep_stats['passes']} passes, {sweep_stats['sweep_distance_m']} m @ F{sweep_feed_mm_min}",
            ";==========================================================================",
            "",
            "; --- PHASE 2: COLD-BED COOL-DOWN (BREAKAWAY SAFETY MODE) ---",
            "G90",
            "M83",
            "G92 E0",
            "G1 E-2.5 F1800",
            f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F}",
            f"M204 S{gen.SCAN_ACCEL}",
            f"SET_VELOCITY_LIMIT ACCEL={gen.SCAN_ACCEL}",
            f"G1 X{park_x:.3f} Y{park_y:.3f} F{gen.TRAVEL_F}",
            "M104 S0 ; hotend OFF",
            "M140 S0 ; bed OFF so canary releases easily on collision",
            "M106 S255",
            "M106 P2 S200",
            "M400",
            f"G4 P{cool_seconds * 1000} ; cool both nozzle & bed before crash test",
            "M106 S0",
            "M106 P2 S0",
            "M400",
            f"G4 P{gen.FAN_SETTLE_MS}",
            "BED_MESH_CLEAR",
            f"LOAD_CELL_SET TRIGGER={gen.PROBE_TRIGGER_G}",
            "M400",
            "",
            "; --- PHASE 3: BEFORE-TEST 3D CANARY PRESENCE & POSITION CHECK ---",
        ]

    def emit_probe_seq(pts: list[dict]) -> list[str]:
        out = []
        for pt in pts:
            bx, by, sz = pt["bed_x"], pt["bed_y"], pt["start_z"]
            out.extend([
                f"; PROBE_PT {pt['id']} kind={pt['kind']} bed=({bx:.3f},{by:.3f})",
                f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F}",
                f"G1 X{bx:.3f} Y{by:.3f} F{gen.TRAVEL_F}",
                f"G1 Z{sz:.2f} F{gen.Z_FAST_F}",
                "M400",
                f"G4 P{gen.PRE_PROBE_DWELL_MS}",
                f"PROBE SAMPLES={gen.PROBE_SAMPLES} PROBE_SPEED={gen.PROBE_SPEED_MM_S}",
                "M400",
                f"G4 P{gen.POST_PROBE_DWELL_MS}",
                f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F}",
            ])
        return out

    pre_lines.extend(emit_probe_seq(probe_plan))

    # Phase 4: Continuous high-speed 3D contour-following sweep (X, Y, +45°, -45°)
    sweep_lines = [
        "",
        "; --- PHASE 4: HIGH-SPEED 4-AXIS NON-PLANAR CONTOUR-FOLLOWING SWEEP ---",
        f"M204 S{sweep_accel}",
        f"SET_VELOCITY_LIMIT ACCEL={sweep_accel} SQUARE_CORNER_VELOCITY=5",
    ]
    prev_axis: str | None = None
    prev_xy: tuple[float, float] | None = None
    prev_z: float = gen.SAFE_TRAVEL_Z
    safe_lifts = 0

    def emit_step_safe_move(bx: float, by: float, bz: float, cur_z: float, feed: int) -> list[str]:
        """Avoid diagonal wall clipping on Z steps (> 0.15 mm): climb Z first, descend Z last."""
        if bz > cur_z + 0.15:
            return [
                f"G1 Z{bz:.2f} F{gen.Z_FAST_F}",
                f"G1 X{bx:.3f} Y{by:.3f} F{feed}",
            ]
        if bz < cur_z - 0.15:
            return [
                f"G1 X{bx:.3f} Y{by:.3f} F{feed}",
                f"G1 Z{bz:.2f} F{gen.Z_FAST_F}",
            ]
        return [f"G1 X{bx:.3f} Y{by:.3f} Z{bz:.2f} F{feed}"]

    for p_idx, (axis_lbl, pts) in enumerate(passes, start=1):
        bx0, by0, bz0 = pts[0]
        assert gen.BED_SAFE_MIN <= bx0 <= gen.BED_SAFE_MAX and gen.BED_SAFE_MIN <= by0 <= gen.BED_SAFE_MAX
        assert bz0 >= 2.5

        need_safe_lift = (
            p_idx == 1
            or axis_lbl != prev_axis
            or prev_xy is None
            or math.hypot(bx0 - prev_xy[0], by0 - prev_xy[1]) > 3.5
        )
        if need_safe_lift:
            safe_lifts += 1
            sweep_lines.extend([
                f"; PASS {p_idx:03d} ({axis_lbl}, {len(pts)} pts, safe lift transfer)",
                f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F}",
                f"G1 X{bx0:.3f} Y{by0:.3f} F{gen.TRAVEL_F}",
                f"G1 Z{bz0:.2f} F{gen.Z_FAST_F}",
            ])
        else:
            sweep_lines.append(f"; PASS {p_idx:03d} ({axis_lbl}, {len(pts)} pts)")
            sweep_lines.extend(emit_step_safe_move(bx0, by0, bz0, prev_z, sweep_feed_mm_min))
        cur_z = bz0
        for bx, by, bz in pts[1:]:
            assert gen.BED_SAFE_MIN <= bx <= gen.BED_SAFE_MAX and gen.BED_SAFE_MIN <= by <= gen.BED_SAFE_MAX
            assert bz >= 2.5
            sweep_lines.extend(emit_step_safe_move(bx, by, bz, cur_z, sweep_feed_mm_min))
            cur_z = bz
        prev_axis = axis_lbl
        prev_xy = (pts[-1][0], pts[-1][1])
        prev_z = cur_z

    sweep_lines.extend([
        "M400",
        f"G1 Z{gen.SAFE_TRAVEL_Z:.2f} F{gen.Z_FAST_F}",
        f"M204 S{gen.SCAN_ACCEL}",
        f"SET_VELOCITY_LIMIT ACCEL={gen.SCAN_ACCEL}",
    ])

    # Hard Phase 4 safety validator:
    #   1. Forbid ANY low-Z XY segment > 3.5 mm (catches cross-bed shortcuts)
    #   2. Sub-sample every low-Z move every 0.5 mm and verify ZERO intersections with the canary cylinder+dome
    import re
    cx, cy, cz = park_x, park_y, gen.SAFE_TRAVEL_Z
    max_low_seg = 0.0
    min_clearance_mm = 999.0
    for raw in sweep_lines:
        s = raw.split(";", 1)[0].strip()
        if not s.startswith("G1 "):
            continue
        mx = re.search(r"X([0-9.-]+)", s)
        my = re.search(r"Y([0-9.-]+)", s)
        mz = re.search(r"Z([0-9.-]+)", s)
        nx = float(mx.group(1)) if mx else cx
        ny = float(my.group(1)) if my else cy
        nz = float(mz.group(1)) if mz else cz
        seg_xy = math.hypot(nx - cx, ny - cy)
        if min(cz, nz) < gen.SAFE_TRAVEL_Z - 0.1:
            assert seg_xy <= 3.5, f"UNSAFE LOW-Z XY JUMP ({seg_xy:.2f} mm at Z={min(cz, nz):.2f}): {s}"
            max_low_seg = max(max_low_seg, seg_xy)
            n_sub = max(1, int(math.ceil(seg_xy / 0.5)))
            for k in range(n_sub + 1):
                t = k / n_sub
                sx = cx + t * (nx - cx)
                sy = cy + t * (ny - cy)
                sz = cz + t * (nz - cz)
                # Required zero-margin physical contact Z at (hx, hy) = (x0 - sx, y0 - sy)
                req_zero = eval_canary_safe_z(
                    boxes, x0 - sx, y0 - sy, margin_mm=0.0, lateral_margin_mm=0.0, floor_z_mm=0.0,
                    canary_radius_mm=canary_radius_mm,
                    foot_radius_mm=foot_radius_mm,
                    foot_top_z_mm=foot_top_z_mm,
                    fillet_radius_mm=fillet_radius_mm,
                )
                clr = sz - req_zero
                if clr < min_clearance_mm:
                    min_clearance_mm = clr
                min_allowed_clr = min(0.10, test_margin_mm - 0.15)
                assert clr >= min_allowed_clr, (
                    f"UNSAFE CANARY CLIPPING (clearance={clr:.3f} mm < {min_allowed_clr:.2f} at bed=({sx:.2f},{sy:.2f},{sz:.2f}), "
                    f"req_zero={req_zero:.2f}): {s}"
                )
        cx, cy, cz = nx, ny, nz
    sweep_stats["safe_lifts"] = safe_lifts
    sweep_stats["max_low_z_xy_segment_mm"] = round(max_low_seg, 3)
    sweep_stats["min_verified_clearance_mm"] = round(min_clearance_mm, 3)

    post_lines = ["", "; --- PHASE 5: AFTER-TEST 3D CANARY PRESENCE & POSITION CHECK ---"]
    post_lines.extend(emit_probe_seq(close_pts))
    probe_plan.extend(close_pts)

    post_lines.extend([
        f"LOAD_CELL_SET TRIGGER={gen.STOCK_TRIGGER_G}",
        "M106 S0",
        "M106 P2 S0",
        "M104 S0",
        "M140 S0",
        "G90",
        "G1 Z80.00 F1200 ; safe high park",
        "M400",
        "M84",
        "M73 P100 R0",
        "; EXECUTABLE_BLOCK_END",
        "",
    ])

    # Validate Phases 2, 3, and 5 probe safety invariants cleanly
    stats = gen.validate_probe_gcode("\n".join(pre_lines + post_lines), x0, y0, probe_plan)
    full_gcode = prefix + "\n" + "\n".join(pre_lines + sweep_lines + post_lines) + ("\n" + config_tail if config_tail else "")
    return probe_plan, sweep_stats, full_gcode, stats


def evaluate_canary_capture(
    capture_doc: dict,
    max_z_shift_mm: float = 0.25,
    max_xy_shift_mm: float = 0.30,
    dome_radius_mm: float | None = None,
    baseline_open_readings: dict[str, dict] | None = None,
) -> dict:
    """Compare Before vs After 3D canary position (and optional Rung-1 baseline) to detect any touch/shift."""
    readings = capture_doc["readings"]
    by_id = {r["id"]: r for r in readings}
    r_dome = float(
        dome_radius_mm
        or (capture_doc.get("canary") or {}).get("radius_mm")
        or (capture_doc.get("stylus") or {}).get("dome_radius_mm")
        or CANARY_RADIUS_MM
    )
    z_bed = float(by_id["bed_ref_W"]["z_hit"]) if "bed_ref_W" in by_id else 0.0
    z_open = float(by_id["apex_ref_1"]["z_hit"])
    z_close = float(by_id["apex_ref_final"]["z_hit"])
    h_open = z_open - z_bed
    h_close = z_close - z_bed

    def _compute_shift(open_map: dict[str, dict], close_map: dict[str, dict]) -> tuple[float, float, float]:
        z_bed_o = float(open_map["bed_ref_W"]["z_hit"]) if "bed_ref_W" in open_map else z_bed
        z_bed_c = float(close_map["bed_ref_W"]["z_hit"]) if "bed_ref_W" in close_map else z_bed
        if "apex_ref_final" not in close_map:
            return (-99.0, 99.0, 99.0)
        dz_v = (float(close_map["apex_ref_final"]["z_hit"]) - z_bed_c) - (float(open_map["apex_ref_1"]["z_hit"]) - z_bed_o)
        dx_v = 0.0
        dy_v = 0.0
        if all(k in open_map for k in ("canary_open_slope_E", "canary_open_slope_W")) and all(
            k in close_map for k in ("canary_close_slope_E", "canary_close_slope_W")
        ):
            s = 0.5 * abs(float(open_map["canary_open_slope_E"]["bed_x"]) - float(open_map["canary_open_slope_W"]["bed_x"]))
            slope = s / math.sqrt(max(1e-6, r_dome**2 - s**2))
            d_open = float(open_map["canary_open_slope_E"]["z_hit"]) - float(open_map["canary_open_slope_W"]["z_hit"])
            d_close = float(close_map["canary_close_slope_E"]["z_hit"]) - float(close_map["canary_close_slope_W"]["z_hit"])
            dx_v = (d_close - d_open) / (2.0 * slope)
        if all(k in open_map for k in ("canary_open_slope_N", "canary_open_slope_S")) and all(
            k in close_map for k in ("canary_close_slope_N", "canary_close_slope_S")
        ):
            s = 0.5 * abs(float(open_map["canary_open_slope_N"]["bed_y"]) - float(open_map["canary_open_slope_S"]["bed_y"]))
            slope = s / math.sqrt(max(1e-6, r_dome**2 - s**2))
            d_open = float(open_map["canary_open_slope_N"]["z_hit"]) - float(open_map["canary_open_slope_S"]["z_hit"])
            d_close = float(close_map["canary_close_slope_N"]["z_hit"]) - float(close_map["canary_close_slope_S"]["z_hit"])
            dy_v = (d_close - d_open) / (2.0 * slope)
        return dz_v, dx_v, dy_v

    dz, dx_mm, dy_mm = _compute_shift(by_id, by_id)
    dxy = math.hypot(dx_mm, dy_mm)

    cum_dz, cum_dx, cum_dy = (dz, dx_mm, dy_mm)
    if baseline_open_readings:
        cum_dz, cum_dx, cum_dy = _compute_shift(baseline_open_readings, by_id)
    cum_dxy = math.hypot(cum_dx, cum_dy)

    still_standing = h_close >= 0.90 * h_open and h_close >= 18.0
    z_ok = abs(dz) <= max_z_shift_mm and abs(cum_dz) <= max_z_shift_mm
    xy_ok = dxy <= max_xy_shift_mm and cum_dxy <= max_xy_shift_mm
    passed = still_standing and z_ok and xy_ok
    return {
        "passed": passed,
        "still_standing": still_standing,
        "dome_radius_mm": r_dome,
        "h_open_mm": round(h_open, 4),
        "h_close_mm": round(h_close, 4),
        "dz_mm": round(dz, 4),
        "dx_mm": round(dx_mm, 4),
        "dy_mm": round(dy_mm, 4),
        "dxy_mm": round(dxy, 4),
        "cum_dz_mm": round(cum_dz, 4),
        "cum_dxy_mm": round(cum_dxy, 4),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build or evaluate CC2 high-speed 4-axis contour-following canary crash-test.")
    parser.add_argument("--base", type=Path, default=DEFAULT_CANARY_BASE, help="Sliced canary base G-code")
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE, help="Exported PancakeSlicer head JSON")
    parser.add_argument("--margin", type=float, default=0.45, help="Contour clearance margin above profile (mm, default 0.45)")
    parser.add_argument("--lateral-margin", type=float, default=CANARY_LATERAL_MARGIN_MM, help="Lateral shaft clearance margin (mm, default 0.50)")
    parser.add_argument("--line-step", type=float, default=2.0, help="Parallel pass spacing in mm (default 2.0)")
    parser.add_argument("--feed", type=int, default=9000, help="Sweep feedrate mm/min (default 9000 = 150 mm/s)")
    parser.add_argument("--accel", type=int, default=4000, help="Sweep acceleration mm/s^2 (default 4000)")
    parser.add_argument("--cool-seconds", type=int, default=240, help="Cold-bed cool-down dwell seconds (default 240)")
    parser.add_argument("--reuse-stylus", action="store_true", help="Skip printing; reuse already-printed stylus on bed with safe stylus-on-bed homing")
    parser.add_argument("--stylus-x", type=float, default=128.0, help="Existing stylus center X mm for --reuse-stylus (default 128.0)")
    parser.add_argument("--stylus-y", type=float, default=126.5, help="Existing stylus center Y mm for --reuse-stylus (default 126.5)")
    parser.add_argument("--stylus-radius", type=float, default=2.5, help="Existing stylus dome/shaft radius mm for --reuse-stylus (default 2.5)")
    parser.add_argument("--stylus-fillet", type=float, default=4.5, help="Existing stylus concave base fillet radius mm for --reuse-stylus (default 4.5)")
    parser.add_argument("--stylus-foot-radius", type=float, default=13.0, help="Existing stylus foot radius mm for --reuse-stylus (default 13.0)")
    parser.add_argument("--stylus-foot-z", type=float, default=1.8, help="Existing stylus foot flange height mm for --reuse-stylus (default 1.8)")
    parser.add_argument("--out", type=Path, default=GCODE_DIR / "cc2_verify_clearance_canary.gcode", help="Output verification G-code")
    parser.add_argument("--verify-capture", type=Path, default=None, help="Evaluate a completed canary capture JSON (PASS/FAIL)")
    args = parser.parse_args()

    if args.verify_capture:
        res = evaluate_canary_capture(json.loads(args.verify_capture.read_text(encoding="utf-8")))
        status = "PASS" if res["passed"] else "FAIL (CRASH DETECTED)"
        print(f"CANARY VERIFICATION: {status} | {res}")
        return 0 if res["passed"] else 1

    c_rad = args.stylus_radius if args.reuse_stylus else CANARY_RADIUS_MM
    f_rad = args.stylus_foot_radius if args.reuse_stylus else CANARY_FOOT_RADIUS_MM
    f_z = args.stylus_foot_z if args.reuse_stylus else CANARY_FOOT_TOP_Z_MM
    fil_rad = args.stylus_fillet if args.reuse_stylus else 0.0

    probe_plan, sweep_stats, full_gcode, stats = build_canary_plan_and_gcode(
        None if args.reuse_stylus else args.base,
        args.profile,
        test_margin_mm=args.margin,
        lateral_margin_mm=args.lateral_margin,
        cool_seconds=args.cool_seconds,
        sweep_feed_mm_min=args.feed,
        sweep_accel=args.accel,
        line_step_mm=args.line_step,
        reuse_stylus=args.reuse_stylus,
        stylus_x=args.stylus_x,
        stylus_y=args.stylus_y,
        canary_radius_mm=c_rad,
        foot_radius_mm=f_rad,
        foot_top_z_mm=f_z,
        fillet_radius_mm=fil_rad,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(full_gcode, encoding="utf-8")
    plan_path = args.out.with_name(args.out.stem + "_plan.json")
    plan_path.write_text(json.dumps({
        "schema": "cc2.canary_verify_plan.v2",
        "mode": "canary_reuse" if args.reuse_stylus else "canary",
        "gcode_file": args.out.name,
        "reuse_stylus": args.reuse_stylus,
        "stylus": {
            "center_x_mm": args.stylus_x,
            "center_y_mm": args.stylus_y,
            "nominal_height_mm": CANARY_HEIGHT_MM,
            "dome_radius_mm": c_rad,
            "base_radius_mm": f_rad,
        },
        "canary": {
            "height_mm": CANARY_HEIGHT_MM,
            "radius_mm": c_rad,
            "fillet_radius_mm": fil_rad,
            "foot_radius_mm": f_rad,
            "foot_top_z_mm": f_z,
        },
        "probe_settings": {
            "trigger_force_g": gen.PROBE_TRIGGER_G,
            "samples": gen.PROBE_SAMPLES,
            "probe_speed_mm_s": gen.PROBE_SPEED_MM_S,
            "safe_travel_z_mm": gen.SAFE_TRAVEL_Z,
        },
        "test_margin_mm": args.margin,
        "line_step_mm": args.line_step,
        "sweep_feed_mm_min": args.feed,
        "sweep_accel": args.accel,
        "sweep_stats": sweep_stats,
        "safety_validation": stats,
        "points": probe_plan,
    }, indent=2) + "\n", encoding="utf-8")

    print(f"Built 4-Axis Contour Canary Job: {args.out} ({args.out.stat().st_size / 1024:.1f} KB)")
    print(f"  Sweep: {sweep_stats['passes']} passes (X/Y/+45/-45 @ {args.line_step} mm), {sweep_stats['segments']} segments, {sweep_stats['sweep_distance_m']} m @ F{args.feed}, min Z={sweep_stats['min_z_mm']} mm")
    print(f"  Before+After integrity probes: {len(probe_plan)} | Probe safety: PASS {stats}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
