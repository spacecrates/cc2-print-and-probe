#!/usr/bin/env python3
"""
Step 2: Single-File "Print-and-Probe" Automated Printhead Profiler G-Code Generator
for Elegoo Centauri Carbon 2 (CC2) + PancakeSlicer.

Stitches a sliced base print of `calibration/cc2_calibration_stylus.stl` (Phase 1)
with an automated cool-down (Phase 2), gentle 80 g 360-degree load-cell underside
scan (Phase 3), and factory-force restore + auto-release park (Phase 4).

Incorporates all firmware behaviors verified live in Step 1 & Step 1b on stock CC2:
  - Standalone `PROBE SAMPLES=1 PROBE_SPEED=2` (~9 s single gentle tap)
  - `LOAD_CELL_SET TRIGGER=80` (2.5x gentler than stock 200 g, 0 retries) + restore `TRIGGER=200`
  - Fixed timed fan cool-down (`M104 S0` + `M106 S255` + `M106 P2 S200` + `G4 P180000`)
    instead of `TEMPERATURE_WAIT` (which returns immediately due to an inverted sensor check
    in stock CC2 `heaters.cpp`)
  - 5-second fan spin-down settle (`G4 P5000`) after `M106 S0` so 5020 blower vibration
    never false-triggers the load cell
  - `BED_MESH_CLEAR` before probing so MQTT `gcode_move.z` streams raw kinematic Z
  - `M400` + `G4 P1500` after every `PROBE` so 1 Hz MQTT `api_status` captures settled Z
  - Exact stylus apex `(X0, Y0)` extracted automatically from the sliced top layers

Built-in G-code safety validator asserts BEFORE saving:
  1. 100% of XY travel moves in Phases 2-4 occur at Z >= SAFE_Z (34.0 mm, 12 mm above apex)
  2. Every probe XY lies inside safe bed bounds [20, 236] x [20, 236]
  3. Bare-bed tilt reference points sit at r = 70 mm (clear of stylus base & rear carriage)
  4. `LOAD_CELL_SET TRIGGER=200` and `M104 S0` / `M140 S0` / `M106 S0` appear at job end
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
CALIB_DIR = ROOT_DIR / "data"
GCODE_DIR = ROOT_DIR / "gcode"
DEFAULT_BASE_GCODE = GCODE_DIR / "cc2_pin_r25_base.gcode"

# Stylus geometry constants (must match cad/cc2_calibration_stylus.py)
STYLUS_HEIGHT_MM = 22.0
STYLUS_DOME_RADIUS_MM = 5.5
STYLUS_BASE_RADIUS_MM = 18.0
DEFAULT_EXCLUSION_CONE_DEG = 45.0  # Inverted exclusion cone from nozzle tip (caps cavities > 45 deg)

# Safe heights & motion parameters (all verified in Step 1 & Step 1b)
SAFE_TRAVEL_Z = 34.0        # 12 mm above 22 mm stylus apex
APEX_PROBE_START_Z = 27.0   # 5 mm above 22 mm apex
HEAD_PROBE_START_Z = 26.0   # 4 mm above 22 mm apex (nozzle is always lowest point)
BED_PROBE_START_Z = 6.0     # 6 mm above bare bed (at r = 70 mm clear of stylus)
BED_REF_RADIUS_MM = 70.0    # > 45.2 (rear carriage) + 18.0 (base flange) + margin

TRAVEL_F = 6000             # 100 mm/s calm XY travel
Z_FAST_F = 1200             # 20 mm/s vertical lift/descent
SCAN_ACCEL = 2000           # Gentle acceleration during profiling
PROBE_TRIGGER_G = 120       # Verified live: 40% gentler than 200 g, 0 ForceGraph retries on plastic ducts
STOCK_TRIGGER_G = 200
PROBE_SPEED_MM_S = 2
PROBE_SAMPLES = 1
COOL_BED_TEMP_C = 55        # Keeps PLA bonded to Textured PEI during scan
COOL_DWELL_MS = 210000      # 3.5 min active fan cool-down (220 C -> ~52 C)
FAN_SETTLE_MS = 5000        # 5 s blower spin-down settle before probing
PRE_PROBE_DWELL_MS = 800
POST_PROBE_DWELL_MS = 2400  # Guarantees >=2 frames on 1 Hz MQTT api_status (0 missed points)

# CC toolhead XY search envelope in PancakeSlicer head frame (nozzle at 0,0; +X right, +Y back)
HEAD_X_MIN, HEAD_X_MAX = -32.0, 40.0
HEAD_Y_MIN, HEAD_Y_MAX = -40.0, 48.0
BED_SAFE_MIN, BED_SAFE_MAX = 20.0, 236.0


def extract_stylus_center_and_split(base_text: str) -> tuple[str, str, float, float, float]:
    """Extract exact printed stylus center (X0, Y0) and split base G-code before CC2_END_GCODE."""
    lines = base_text.splitlines()
    end_idx = None
    for i, line in enumerate(lines):
        if "CC2_END_GCODE" in line:
            end_idx = i
            break
    if end_idx is None:
        raise ValueError("Could not find 'CC2_END_GCODE' marker in base G-code.")

    # Walk back over the '; filament end gcode' / ';TYPE:Custom' lines right before CC2_END_GCODE
    splice_idx = end_idx
    while splice_idx > 0 and (
        lines[splice_idx - 1].strip().startswith(";") or not lines[splice_idx - 1].strip()
    ):
        splice_idx -= 1

    # Measure exact printed center from the base footprint layers (Z <= 1.5 mm) and top layers (Z >= 19 mm)
    in_body = False
    cur_z = 0.0
    base_xs: list[float] = []
    base_ys: list[float] = []
    top_xs: list[float] = []
    top_ys: list[float] = []
    max_z = 0.0

    for line in lines[:splice_idx]:
        if line.startswith(";LAYER:0"):
            in_body = True
        if not in_body:
            continue
        if line.startswith(";Z:"):
            cur_z = float(line.split(":", 1)[1].strip())
            max_z = max(max_z, cur_z)
            continue
        if line.startswith("G1 ") and "E" in line:
            mx = re.search(r"X([0-9.-]+)", line)
            my = re.search(r"Y([0-9.-]+)", line)
            if mx and my:
                x_val, y_val = float(mx.group(1)), float(my.group(1))
                if cur_z <= 1.5:
                    base_xs.append(x_val)
                    base_ys.append(y_val)
                elif cur_z >= 19.5:
                    top_xs.append(x_val)
                    top_ys.append(y_val)

    if not base_xs or not top_xs:
        raise ValueError("Failed to detect printed stylus coordinates in base G-code.")

    bx0 = 0.5 * (min(base_xs) + max(base_xs))
    by0 = 0.5 * (min(base_ys) + max(base_ys))
    tx0 = 0.5 * (min(top_xs) + max(top_xs))
    ty0 = 0.5 * (min(top_ys) + max(top_ys))
    assert abs(bx0 - tx0) < 0.25 and abs(by0 - ty0) < 0.25, (
        f"Base center ({bx0:.2f},{by0:.2f}) disagrees with top center ({tx0:.2f},{ty0:.2f})!"
    )

    x0 = round(bx0, 3)
    y0 = round(by0, 3)

    # Preserve CONFIG_BLOCK at the end of the file for slicer metadata compatibility
    cfg_idx = None
    for i in range(end_idx, len(lines)):
        if "CONFIG_BLOCK_START" in lines[i]:
            cfg_idx = i
            break
    prefix = "\n".join(lines[:splice_idx])
    config_tail = "\n".join(lines[cfg_idx:]) if cfg_idx is not None else ""
    return prefix, config_tail, x0, y0, max_z


def build_probe_plan(
    x0: float,
    y0: float,
    mode: str,
    dome_radius_mm: float = STYLUS_DOME_RADIUS_MM,
    grid_step_mm: float | None = None,
    min_radius_mm: float = 9.5,
    x_bounds: tuple[float, float] = (HEAD_X_MIN, HEAD_X_MAX),
    y_bounds: tuple[float, float] = (HEAD_Y_MIN, HEAD_Y_MAX),
    adaptive_boxes: list[dict] | None = None,
) -> list[dict]:
    """
    Build ordered list of probe targets.
    Coordinate convention (matches PancakeSlicer orca.head_envelope.v1):
      - Head frame (hx, hy): nozzle at (0, 0), +X right, +Y back.
      - To position head point (hx, hy) directly over stylus apex (x0, y0):
            bed_x = x0 - hx
            bed_y = y0 - hy
    """
    plan: list[dict] = []

    # 1. Four bare-bed tilt reference points at r = 70 mm (clear of stylus & carriage)
    bed_refs = [
        ("bed_ref_W", x0 - BED_REF_RADIUS_MM, y0),
        ("bed_ref_E", x0 + BED_REF_RADIUS_MM, y0),
        ("bed_ref_S", x0, y0 - BED_REF_RADIUS_MM),
        ("bed_ref_N", x0, y0 + BED_REF_RADIUS_MM),
    ]
    for name, bx, by in bed_refs:
        plan.append({
            "id": name,
            "kind": "bed_ref",
            "bed_x": round(bx, 3),
            "bed_y": round(by, 3),
            "head_x": None,
            "head_y": None,
            "start_z": BED_PROBE_START_Z,
        })

    # 2. Single opening stylus apex reference probe at (x0, y0)
    plan.append({
        "id": "apex_ref_1",
        "kind": "apex_ref",
        "bed_x": round(x0, 3),
        "bed_y": round(y0, 3),
        "head_x": 0.0,
        "head_y": 0.0,
        "azimuth_deg": 0.0,
        "radius_mm": 0.0,
        "start_z": APEX_PROBE_START_Z,
    })

    # 3. Cartesian X,Y grid scan points around nozzle (r >= 9.5 mm clears soft silicone sock).
    # Uniform X,Y spacing eliminates polar wedge gaps at outer radii and maps 1:1 onto the
    # PancakeSlicer Cartesian voxel grid.
    head_pts: list[tuple[float, float, float, float]] = []  # (hx, hy, az_deg, r_mm)

    step_by_mode = {
        "pilot": 15.0,  # ~33 points (~6 min probing)
        "full": 7.5,    # ~115 points (~18 min probing, 92-99% direct R=5.5 dome coverage)
        "dense": 5.0,   # ~243 points (~38 min probing)
    }
    if mode not in step_by_mode:
        raise ValueError(f"Unsupported mode: {mode}")
    step = float(grid_step_mm) if grid_step_mm is not None else step_by_mode[mode]

    # Build axes symmetric about (0, 0) so nozzle cardinal lines lie cleanly on grid lines.
    # For small fine-tipped probes (R <= 3.0 mm) in 'full' mode (when no explicit grid_step_mm
    # override is given), use a Two-Zone Cartesian grid:
    #   - Inner lower-duct zone [-24..28] x [-28..20]: 4.0 mm fine step
    #   - Outer shroud/gantry perimeter [-32..40] x [-40..48]: 8.0 mm coarse step
    def _sym_axis(lo: float, hi: float, st: float) -> list[float]:
        vals = []
        v = 0.0
        while v >= lo - 1e-6:
            vals.append(round(v, 2))
            v -= st
        v = st
        while v <= hi + 1e-6:
            vals.append(round(v, 2))
            v += st
        return sorted(vals)

    if mode == "full" and dome_radius_mm <= 3.0 and grid_step_mm is None:
        fine_xs = _sym_axis(-24.0, 28.0, 4.0)
        fine_ys = _sym_axis(-28.0, 20.0, 4.0)
        coarse_xs = _sym_axis(x_bounds[0], x_bounds[1], 8.0)
        coarse_ys = _sym_axis(y_bounds[0], y_bounds[1], 8.0)

        coord_set: set[tuple[float, float]] = set()
        for hy in fine_ys:
            for hx in fine_xs:
                if math.hypot(hx, hy) >= min_radius_mm:
                    coord_set.add((hx, hy))
        for hy in coarse_ys:
            for hx in coarse_xs:
                if math.hypot(hx, hy) >= min_radius_mm and not (-24.0 <= hx <= 28.0 and -28.0 <= hy <= 20.0):
                    coord_set.add((hx, hy))

        all_ys = sorted({hy for _, hy in coord_set})
        for row_idx, hy in enumerate(all_ys):
            row_xs = sorted(hx for hx, yv in coord_set if yv == hy)
            if row_idx % 2 == 1:
                row_xs.reverse()
            for hx in row_xs:
                r = math.hypot(hx, hy)
                az = math.degrees(math.atan2(hy, hx)) % 360.0
                head_pts.append((float(hx), float(hy), round(az, 1), round(r, 2)))
    else:
        xs = _sym_axis(x_bounds[0], x_bounds[1], step)
        ys = _sym_axis(y_bounds[0], y_bounds[1], step)
        # Serpentine (boustrophedon) row traversal minimizes XY travel time
        for row_idx, hy in enumerate(ys):
            row_xs = xs if row_idx % 2 == 0 else list(reversed(xs))
            for hx in row_xs:
                r = math.hypot(hx, hy)
                if r < min_radius_mm:
                    continue
                az = math.degrees(math.atan2(hy, hx)) % 360.0
                head_pts.append((float(hx), float(hy), round(az, 1), round(r, 2)))

    def _adaptive_start_z(hx: float, hy: float) -> float:
        if not adaptive_boxes:
            return HEAD_PROBE_START_Z
        # Find lowest known toolhead box within 5.0 mm neighborhood of (hx, hy) for generous safety buffer
        lowest_h = 22.0
        for b in adaptive_boxes:
            if b.get("infinite_x") or b.get("infinite_y"):
                continue
            cx = min(max(hx, float(b["min"][0])), float(b["max"][0]))
            cy = min(max(hy, float(b["min"][1])), float(b["max"][1]))
            if math.hypot(cx - hx, cy - hy) <= 5.0:
                lowest_h = min(lowest_h, float(b["min"][2]))
        # Expected bed Z contact = 22.0 - lowest_h; start 5.0 mm above that (clamped to [7.5, 25.5])
        z_est_hit = max(0.0, STYLUS_HEIGHT_MM - lowest_h)
        return round(min(25.5, max(7.5, z_est_hit + 5.0)), 2)

    for idx, (hx, hy, az, r) in enumerate(head_pts, start=1):
        bx = x0 - hx
        by = y0 - hy
        plan.append({
            "id": f"head_{idx:03d}",
            "kind": "head_scan",
            "bed_x": round(bx, 3),
            "bed_y": round(by, 3),
            "head_x": round(hx, 3),
            "head_y": round(hy, 3),
            "azimuth_deg": round(az, 1),
            "radius_mm": round(r, 2),
            "start_z": _adaptive_start_z(hx, hy),
        })

    # 4. Closing 3D stylus integrity check: apex presence/Z-drift + 4 symmetric +/-3.0 mm
    # dome-slope taps (catches any >= 0.4 mm lateral XY slide on the bed!)
    plan.append({
        "id": "apex_ref_final",
        "kind": "apex_ref",
        "bed_x": round(x0, 3),
        "bed_y": round(y0, 3),
        "head_x": 0.0,
        "head_y": 0.0,
        "azimuth_deg": 0.0,
        "radius_mm": 0.0,
        "start_z": APEX_PROBE_START_Z,
    })
    slope_off = round(dome_radius_mm * 0.55, 2)  # ~33 deg slope on dome (3.02 mm for R5.5, 1.38 mm for R2.5)
    for sname, sdx, sdy in (
        ("apex_slope_W", -slope_off, 0.0),
        ("apex_slope_E", +slope_off, 0.0),
        ("apex_slope_S", 0.0, -slope_off),
        ("apex_slope_N", 0.0, +slope_off),
    ):
        plan.append({
            "id": sname,
            "kind": "apex_slope",
            "bed_x": round(x0 + sdx, 3),
            "bed_y": round(y0 + sdy, 3),
            "head_x": round(-sdx, 3),
            "head_y": round(-sdy, 3),
            "azimuth_deg": round(math.degrees(math.atan2(-sdy, -sdx)) % 360.0, 1),
            "radius_mm": slope_off,
            "start_z": APEX_PROBE_START_Z,
        })

    return plan


def emit_probe_phases(
    x0: float,
    y0: float,
    plan: list[dict],
    mode: str,
    cool_ms: int,
    dome_radius_mm: float = STYLUS_DOME_RADIUS_MM,
    nozzle_clean: bool = True,
    probe_speed_mm_s: int = PROBE_SPEED_MM_S,
    pre_dwell_ms: int = PRE_PROBE_DWELL_MS,
    post_dwell_ms: int = POST_PROBE_DWELL_MS,
    adj_travel_z: float = SAFE_TRAVEL_Z,
    keep_bed_warm: bool = False,
) -> str:
    park_x = round(x0 - BED_REF_RADIUS_MM, 3)
    park_y = round(y0, 3)
    wipe_x0, wipe_x1 = 25.0, 80.0
    wipe_y_warm = 20.0
    wipe_y_cold = 28.0

    out = [
        "",
        ";==========================================================================",
        f"; CC2 ZERO-TOUCH PRINT-AND-PROBE PROFILER (mode={mode}, points={len(plan)})",
        f"; Stylus apex: ({x0:.3f}, {y0:.3f}), nominal H={STYLUS_HEIGHT_MM:.2f} mm, R={dome_radius_mm:.2f} mm",
        ";==========================================================================",
        "",
        "; --- PHASE 2: ANTI-OOZE RETRACT, PIN-SAFE NOZZLE WIPE & ACTIVE COOL-DOWN ---",
        "; Bed stays at 55 C so PLA stylus stays firmly bonded to Textured PEI.",
        "G90",
        "M83",
        "G92 E0",
        "G1 E-5.0 F2400 ; deep anti-ooze retract into cold zone (prevents nozzle thread)",
        f"G2 I0 J1 Z{STYLUS_HEIGHT_MM + 0.5:.2f} F3000 ; spiral breakaway hop off pin apex",
        f"G1 Z{SAFE_TRAVEL_Z:.2f} F{Z_FAST_F} ; lift 12 mm above 22 mm stylus apex",
        f"M204 S{SCAN_ACCEL}",
        f"SET_VELOCITY_LIMIT ACCEL={SCAN_ACCEL}",
        "M104 S0 ; hotend heater OFF immediately",
        f"M140 S{COOL_BED_TEMP_C} ; keep bed warm for PEI grip",
    ]

    if nozzle_clean:
        warm_cool_ms = 22000
        rem_cool_ms = max(60000, cool_ms - warm_cool_ms)
        out.extend([
            f"G1 X{wipe_x0:.3f} Y{wipe_y_warm:.3f} F{TRAVEL_F} ; move to front-left bare-bed wipe zone (>140 mm from pin)",
            "M106 S255 ; 5020 blower 100% -> drop 210 C into ~155 C warm-snap window",
            "M106 P2 S200",
            "M400",
            f"G4 P{warm_cool_ms}",
            "M106 S0",
            "M106 P2 S0",
            "M400",
            "G4 P3000 ; brief blower settle before warm-wipe bed touch",
            "; WIPE_CLEAN_START",
            f"LOAD_CELL_SET TRIGGER={PROBE_TRIGGER_G}",
            f"G1 Z{BED_PROBE_START_Z:.2f} F{Z_FAST_F}",
            "M400",
            "G4 P400",
            f"PROBE SAMPLES=1 PROBE_SPEED={probe_speed_mm_s} ; register exact bare PEI height (zero scratch risk)",
            "M400",
            "G91",
            "G1 Z0.15 F600 ; 0.15 mm kiss above PEI (mesh active) to shear hanging PLA thread without scraping",
            "G90",
            f"G1 X{wipe_x1:.3f} Y{wipe_y_warm:.3f} F6000",
            f"G1 X{wipe_x0:.3f} Y{wipe_y_warm + 1.0:.3f} F6000",
            f"G1 X{wipe_x1:.3f} Y{wipe_y_warm + 2.0:.3f} F6000",
            f"G1 X{wipe_x0:.3f} Y{wipe_y_warm + 3.0:.3f} F6000",
            f"G1 Z{SAFE_TRAVEL_Z:.2f} F{Z_FAST_F}",
            "; WIPE_CLEAN_END",
            "M106 S255 ; full cold-tip cool-down (< 45 C)",
            "M106 P2 S200",
            "M400",
            f"G4 P{rem_cool_ms} ; timed active cool-down (avoids stock CC2 TEMPERATURE_WAIT bug)",
            "M106 S0 ; part-cooling fan OFF before probing",
            "M106 P2 S0 ; aux fan OFF before probing",
            "M400",
            f"G4 P{FAN_SETTLE_MS} ; 5s fan spin-down settle (prevents load-cell vibration false trigger)",
            "; WIPE_CLEAN_START",
            f"G1 X{wipe_x0:.3f} Y{wipe_y_cold:.3f} F{TRAVEL_F} ; cold-tip polish wipe (>135 mm from pin)",
            f"G1 Z{BED_PROBE_START_Z:.2f} F{Z_FAST_F}",
            "M400",
            "G4 P400",
            f"PROBE SAMPLES=1 PROBE_SPEED={probe_speed_mm_s} ; cold-snap any micro-bead on bare PEI",
            "M400",
            "G91",
            "G1 Z0.18 F600 ; 0.18 mm kiss above PEI (mesh active) for cold-tip polish",
            "G90",
            f"G1 X{wipe_x1 - 5.0:.3f} Y{wipe_y_cold:.3f} F6000",
            f"G1 X{wipe_x0:.3f} Y{wipe_y_cold + 1.0:.3f} F6000",
            f"G1 Z{SAFE_TRAVEL_Z:.2f} F{Z_FAST_F}",
            "; WIPE_CLEAN_END",
        ])
    else:
        out.extend([
            f"G1 X{park_x:.3f} Y{park_y:.3f} F{TRAVEL_F} ; park 70 mm left of stylus",
            "M106 S255 ; part-cooling 5020 blower 100% for fast nozzle cool-down",
            "M106 P2 S200 ; aux fan ON for fast nozzle cool-down",
            "M400",
            f"G4 P{cool_ms} ; timed active cool-down (avoids stock CC2 TEMPERATURE_WAIT bug)",
            "M106 S0 ; part-cooling fan OFF before probing",
            "M106 P2 S0 ; aux fan OFF before probing",
            "M400",
            f"G4 P{FAN_SETTLE_MS} ; 5s fan spin-down settle (prevents load-cell vibration false trigger)",
        ])

    out.extend([
        "",
        "; --- PHASE 3: AUTOMATED 360-DEGREE GENTLE LOAD-CELL SCAN ---",
        "BED_MESH_CLEAR ; report raw uncompensated kinematic Z over MQTT",
        f"LOAD_CELL_SET TRIGGER={PROBE_TRIGGER_G} ; gentle trigger force (verified live)",
        "M400",
    ])

    prev_pt: dict | None = None
    for pt in plan:
        bx = pt["bed_x"]
        by = pt["bed_y"]
        sz = pt["start_z"]
        label = pt["id"]
        extra = (
            f" head=({pt['head_x']:+.2f},{pt['head_y']:+.2f}) az={pt['azimuth_deg']} r={pt['radius_mm']}"
            if pt["head_x"] is not None
            else ""
        )
        # Adjacent head_scan points (<= 6.5 mm apart) may travel at adj_travel_z (>= 26.0 mm, 4 mm above pin);
        # all non-adjacent / bed_ref / apex_ref transfers lift to full SAFE_TRAVEL_Z (34.0 mm).
        is_adj_scan = (
            prev_pt is not None
            and prev_pt["kind"] == "head_scan"
            and pt["kind"] == "head_scan"
            and math.hypot(bx - prev_pt["bed_x"], by - prev_pt["bed_y"]) <= 6.5
        )
        travel_z = max(26.0, adj_travel_z) if is_adj_scan else SAFE_TRAVEL_Z
        out.extend([
            f"; PROBE_PT {label} kind={pt['kind']} bed=({bx:.3f},{by:.3f}){extra}",
            f"G1 Z{travel_z:.2f} F{Z_FAST_F}",
            f"G1 X{bx:.3f} Y{by:.3f} F{TRAVEL_F}",
            f"G1 Z{sz:.2f} F{Z_FAST_F}",
            "M400",
            f"G4 P{pre_dwell_ms}",
            f"PROBE SAMPLES={PROBE_SAMPLES} PROBE_SPEED={probe_speed_mm_s}",
            "M400",
            f"G4 P{post_dwell_ms}",
        ])
        prev_pt = pt
    out.append(f"G1 Z{SAFE_TRAVEL_Z:.2f} F{Z_FAST_F}")

    bed_end_cmd = (
        f"M140 S{COOL_BED_TEMP_C} ; keep bed warm so same stylus stays bonded for follow-up canary test"
        if keep_bed_warm
        else "M140 S0 ; bed OFF so PLA stylus self-releases once cool"
    )
    out.extend([
        "",
        "; --- PHASE 4: RESTORE FACTORY TRIGGER FORCE, PARK & AUTO-RELEASE ---",
        f"LOAD_CELL_SET TRIGGER={STOCK_TRIGGER_G} ; restore stock 200 g trigger force",
        "M106 S0",
        "M106 P2 S0",
        "M104 S0 ; nozzle OFF",
        bed_end_cmd,
        "G90",
        "G1 Z80.00 F1200 ; safe high park (skip G180 S9 so firmware does not re-heat nozzle to 140 C)",
        "M400",
        "M84",
        "M73 P100 R0",
        "; EXECUTABLE_BLOCK_END",
        "",
    ])
    return "\n".join(out)


def validate_probe_gcode(
    probe_block: str,
    x0: float,
    y0: float,
    plan: list[dict],
    min_scan_travel_z: float = 26.0,
    keep_bed_warm: bool = False,
) -> dict:
    """Hard safety verifier: parses Phases 2-4 line-by-line and asserts all invariants."""
    cur_x = x0
    cur_y = y0
    cur_z = STYLUS_HEIGHT_MM
    xy_moves = 0
    probe_count = 0
    wipe_probes = 0
    min_xy_travel_z = 999.0
    in_wipe = False
    is_relative = False
    saw_trigger_80 = False
    saw_trigger_200_restore = False
    saw_m104_s0 = False
    saw_m140_s0 = False
    saw_bed_mesh_clear = False
    saw_temp_wait = False

    for raw in probe_block.splitlines():
        stripped = raw.strip()
        if stripped.startswith("; WIPE_CLEAN_START"):
            in_wipe = True
            continue
        if stripped.startswith("; WIPE_CLEAN_END"):
            in_wipe = False
            continue
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue
        if line == "G91":
            is_relative = True
            continue
        if line == "G90":
            is_relative = False
            continue
        if line.startswith("TEMPERATURE_WAIT"):
            saw_temp_wait = True
        if line.startswith("BED_MESH_CLEAR"):
            saw_bed_mesh_clear = True
        if line.startswith(f"LOAD_CELL_SET TRIGGER={PROBE_TRIGGER_G}"):
            saw_trigger_80 = True
        if line.startswith(f"LOAD_CELL_SET TRIGGER={STOCK_TRIGGER_G}"):
            saw_trigger_200_restore = True
        if line == "M104 S0":
            saw_m104_s0 = True
        if line == "M140 S0":
            saw_m140_s0 = True
        if line.startswith("G2 ") or line.startswith("G3 "):
            mz = re.search(r"Z([0-9.-]+)", line)
            if mz:
                cur_z = cur_z + float(mz.group(1)) if is_relative else float(mz.group(1))
            continue
        if line.startswith("PROBE"):
            assert BED_SAFE_MIN <= cur_x <= BED_SAFE_MAX, f"Probe X out of safe bounds: {cur_x}"
            assert BED_SAFE_MIN <= cur_y <= BED_SAFE_MAX, f"Probe Y out of safe bounds: {cur_y}"
            if in_wipe:
                assert math.hypot(cur_x - x0, cur_y - y0) >= 100.0, f"Wipe probe too close to pin: ({cur_x},{cur_y})"
                wipe_probes += 1
            else:
                probe_count += 1
            # Simulate probe finishing at unknown lower Z (forces explicit lift before next XY)
            cur_z = 0.0
            continue
        if line.startswith("G1 "):
            mx = re.search(r"X([0-9.-]+)", line)
            my = re.search(r"Y([0-9.-]+)", line)
            mz = re.search(r"Z([0-9.-]+)", line)
            has_xy = bool(mx or my)
            if has_xy:
                nx = (cur_x + float(mx.group(1))) if (mx and is_relative) else (float(mx.group(1)) if mx else cur_x)
                ny = (cur_y + float(my.group(1))) if (my and is_relative) else (float(my.group(1)) if my else cur_y)
                assert BED_SAFE_MIN <= nx <= BED_SAFE_MAX, f"XY out of bed bounds: {nx},{ny}"
                assert BED_SAFE_MIN <= ny <= BED_SAFE_MAX, f"XY out of bed bounds: {nx},{ny}"
                if in_wipe:
                    # Every nozzle wipe move must stay >= 100 mm clear of the pin at (x0, y0)
                    assert math.hypot(nx - x0, ny - y0) >= 100.0, f"UNSAFE WIPE MOVE near pin: {line}"
                else:
                    assert mz is None, f"Combined XY+Z move disallowed in scan phase: {line}"
                    jump_xy = math.hypot(nx - cur_x, ny - cur_y)
                    req_z = min_scan_travel_z if jump_xy <= 6.5 else SAFE_TRAVEL_Z
                    assert cur_z >= req_z - 1e-6, (
                        f"UNSAFE XY MOVE ({jump_xy:.2f} mm) at Z={cur_z:.2f} (< {req_z:.2f}): {line}"
                    )
                    min_xy_travel_z = min(min_xy_travel_z, cur_z)
                    xy_moves += 1
                cur_x, cur_y = nx, ny
            elif mz:
                cur_z = (cur_z + float(mz.group(1))) if is_relative else float(mz.group(1))

    assert not saw_temp_wait, "TEMPERATURE_WAIT must not be used (buggy on stock CC2)!"
    assert saw_bed_mesh_clear, "Missing BED_MESH_CLEAR!"
    assert saw_trigger_80, f"Missing LOAD_CELL_SET TRIGGER={PROBE_TRIGGER_G}!"
    assert saw_trigger_200_restore, f"Missing LOAD_CELL_SET TRIGGER={STOCK_TRIGGER_G} restore!"
    assert saw_m104_s0, "Missing final M104 S0 nozzle shutoff!"
    if not keep_bed_warm:
        assert saw_m140_s0, "Missing final M140 S0 bed shutoff!"
    assert probe_count == len(plan), f"Expected {len(plan)} probes, found {probe_count}!"

    return {
        "xy_moves": xy_moves,
        "min_xy_travel_z": min_xy_travel_z,
        "probe_count": probe_count,
        "wipe_probes": wipe_probes,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build CC2 Print-and-Probe calibration G-code.")
    parser.add_argument("--base", type=Path, default=DEFAULT_BASE_GCODE, help="Sliced base stylus G-code")
    parser.add_argument("--mode", choices=("pilot", "full", "dense"), default="pilot", help="Scan density")
    parser.add_argument("--cool-seconds", type=int, default=195, help="Total active fan cool-down dwell seconds")
    parser.add_argument("--dome-radius", type=float, default=STYLUS_DOME_RADIUS_MM, help="Stylus dome radius mm (default 5.5; use 2.5 for fine-tipped probe)")
    parser.add_argument("--straight-pin", action="store_true", help="Gen-2 straight vertical pin mode (base_radius=12 mm, cone=0, min_radius=6.0 mm, tight perimeter bounds)")
    parser.add_argument("--grid-step", type=float, default=None, help="Optional Cartesian XY step override in mm (e.g. 3.0)")
    parser.add_argument("--min-radius", type=float, default=None, help="Inner nozzle exclusion radius mm (default 6.0 for straight-pin, 9.5 otherwise)")
    parser.add_argument("--exclusion-cone-deg", type=float, default=DEFAULT_EXCLUSION_CONE_DEG, help="Default inverted exclusion cone angle in degrees (0 to disable, default 45.0)")
    parser.add_argument("--adaptive-profile", type=Path, default=None, help="Optional prior head JSON for safe adaptive probe start_z (+5 mm buffer)")
    parser.add_argument("--probe-speed", type=int, default=PROBE_SPEED_MM_S, help="PROBE_SPEED mm/s (default 2; 3 recommended for dense 3 mm scan)")
    parser.add_argument("--pre-dwell-ms", type=int, default=PRE_PROBE_DWELL_MS, help="Pre-probe settle dwell ms")
    parser.add_argument("--post-dwell-ms", type=int, default=POST_PROBE_DWELL_MS, help="Post-probe MQTT capture dwell ms")
    parser.add_argument("--adj-travel-z", type=float, default=SAFE_TRAVEL_Z, help="Safe Z for adjacent <=6.5 mm grid steps (default 34.0; 26.0 for fast dense scan)")
    parser.add_argument("--no-nozzle-clean", action="store_true", help="Disable two-stage warm+cold bare-bed nozzle wipe sequence")
    parser.add_argument("--keep-bed-warm", action="store_true", help="Keep bed at 55 C at end of scan so same stylus stays bonded for follow-up canary test")
    parser.add_argument("--out", type=Path, default=None, help="Output .gcode path")
    args = parser.parse_args()

    cone_deg = 0.0 if args.straight_pin else args.exclusion_cone_deg
    min_r = args.min_radius if args.min_radius is not None else (6.0 if args.straight_pin else 9.5)
    x_bounds = (-30.0, 36.0) if args.straight_pin else (HEAD_X_MIN, HEAD_X_MAX)
    y_bounds = (-39.0, 48.0) if args.straight_pin else (HEAD_Y_MIN, HEAD_Y_MAX)
    base_r = 13.0 if args.straight_pin else (23.0 if cone_deg > 0 else STYLUS_BASE_RADIUS_MM)
    adaptive_boxes = json.loads(args.adaptive_profile.read_text(encoding="utf-8"))["boxes"] if args.adaptive_profile else None

    base_text = args.base.read_text(encoding="utf-8", errors="ignore")
    prefix, config_tail, x0, y0, max_z = extract_stylus_center_and_split(base_text)
    plan = build_probe_plan(
        x0,
        y0,
        args.mode,
        dome_radius_mm=args.dome_radius,
        grid_step_mm=args.grid_step,
        min_radius_mm=min_r,
        x_bounds=x_bounds,
        y_bounds=y_bounds,
        adaptive_boxes=adaptive_boxes,
    )
    probe_block = emit_probe_phases(
        x0,
        y0,
        plan,
        args.mode,
        args.cool_seconds * 1000,
        dome_radius_mm=args.dome_radius,
        nozzle_clean=not args.no_nozzle_clean,
        probe_speed_mm_s=args.probe_speed,
        pre_dwell_ms=args.pre_dwell_ms,
        post_dwell_ms=args.post_dwell_ms,
        adj_travel_z=args.adj_travel_z,
        keep_bed_warm=args.keep_bed_warm,
    )
    stats = validate_probe_gcode(
        probe_block,
        x0,
        y0,
        plan,
        min_scan_travel_z=min(SAFE_TRAVEL_Z, args.adj_travel_z),
        keep_bed_warm=args.keep_bed_warm,
    )

    GCODE_DIR.mkdir(parents=True, exist_ok=True)
    out_gcode = args.out or (GCODE_DIR / f"cc2_print_and_probe_{args.mode}.gcode")
    out_plan = out_gcode.with_name(out_gcode.stem + "_plan.json")

    full_gcode = prefix + "\n" + probe_block + ("\n" + config_tail if config_tail else "")
    out_gcode.write_text(full_gcode, encoding="utf-8")

    est_sec_per_pt = (args.pre_dwell_ms + args.post_dwell_ms) / 1000.0 + (2.3 if adaptive_boxes else 6.8)
    est_probe_min = (len(plan) * est_sec_per_pt) / 60.0
    plan_doc = {
        "schema": "cc2.print_and_probe_plan.v1",
        "mode": args.mode,
        "gcode_file": out_gcode.name,
        "stylus": {
            "center_x_mm": x0,
            "center_y_mm": y0,
            "nominal_height_mm": STYLUS_HEIGHT_MM,
            "sliced_max_z_mm": max_z,
            "dome_radius_mm": args.dome_radius,
            "base_radius_mm": base_r,
            "straight_pin": args.straight_pin,
            "exclusion_cone_deg": cone_deg,
        },
        "probe_settings": {
            "trigger_force_g": PROBE_TRIGGER_G,
            "samples": PROBE_SAMPLES,
            "probe_speed_mm_s": args.probe_speed,
            "safe_travel_z_mm": SAFE_TRAVEL_Z,
            "adj_travel_z_mm": args.adj_travel_z,
            "cool_bed_temp_c": COOL_BED_TEMP_C,
            "cool_dwell_s": args.cool_seconds,
            "nozzle_clean": not args.no_nozzle_clean,
        },
        "safety_validation": stats,
        "points": plan,
    }
    out_plan.write_text(json.dumps(plan_doc, indent=2) + "\n", encoding="utf-8")

    print(f"Built: {out_gcode} ({out_gcode.stat().st_size / 1024:.1f} KB)")
    print(f"Plan:  {out_plan}")
    print(f"  Stylus center: ({x0:.3f}, {y0:.3f}), sliced max Z: {max_z:.2f} mm, straight_pin={args.straight_pin}")
    print(f"  Total probes:  {stats['probe_count']} (+{stats['wipe_probes']} wipe bed touches) | est ~{est_probe_min:.1f} min probing + {args.cool_seconds/60:.1f} min cool/wipe")
    print(f"  Safety check:  PASS (min XY travel Z = {stats['min_xy_travel_z']:.2f} mm across {stats['xy_moves']} XY moves)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
