#!/usr/bin/env python3
"""
3rd Probe: Tall & Slender Breakaway "Canary" Clearance Verification Probe for CC2.

Printed AFTER the profile scans are complete (on a clean bed, then cooled to <= 35 C)
so the toolhead can sweep around it using the newly built `elegoo-centauri-carbon-2.json`
collision envelope as a live crash-test:
  - Total height:    22.00 mm (tests full 0..20 mm envelope clearance)
  - Slender shaft:   Ø 4.40 mm (R = 2.20 mm) cylinder from Z = 3.5 -> 19.8 mm
  - Small top dome:  Ø 4.40 mm (R = 2.20 mm) exact hemisphere (Z = 19.8 -> 22.00 mm)
  - Breakaway foot:  Ø 14.0 mm x 1.0 mm pad + 2.5 mm fillet — prints reliably with 0 brim,
                     yet snaps/slides cleanly off cold Textured PEI if grazed by a collision!

Outputs:
  - calibration/cc2_verification_canary.stl
  - calibration/cc2_verification_canary_preview.png
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from PIL import Image, ImageDraw
import trimesh
from build123d import (
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Line,
    Plane,
    Polyline,
    ThreePointArc,
    export_stl,
    make_face,
    revolve,
)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cc2_calibration_stylus as stylus_cad

CANARY_HEIGHT_MM = 22.0
CANARY_RADIUS_MM = 2.2       # Ø 4.40 mm slender shaft & small hemispherical cap
CANARY_BASE_RADIUS_MM = 7.0  # Ø 14.0 mm small breakaway foot
CANARY_BASE_FLANGE_H = 1.0
CANARY_FILLET_TOP_Z = 3.5

OUT_DIR = Path(__file__).resolve().parent.parent / "models"
IMG_DIR = Path(__file__).resolve().parent.parent / "docs" / "images"
OUT_STL = OUT_DIR / "cc2_verification_canary.stl"
OUT_PNG = IMG_DIR / "cc2_verification_canary_preview.png"


def build_canary():
    apex_r = 0.12
    arc_dz = math.sqrt(CANARY_RADIUS_MM**2 - apex_r**2)
    z_eq = CANARY_HEIGHT_MM - arc_dz

    with BuildPart() as part:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(
                    (0.0, 0.0),
                    (CANARY_BASE_RADIUS_MM, 0.0),
                    (CANARY_BASE_RADIUS_MM, CANARY_BASE_FLANGE_H),
                    (CANARY_RADIUS_MM, CANARY_FILLET_TOP_Z),
                    (CANARY_RADIUS_MM, z_eq),
                )
                ThreePointArc(
                    (CANARY_RADIUS_MM, z_eq),
                    (CANARY_RADIUS_MM * math.sqrt(0.5), z_eq + CANARY_RADIUS_MM * math.sqrt(0.5)),
                    (apex_r, CANARY_HEIGHT_MM),
                )
                Line((apex_r, CANARY_HEIGHT_MM), (0.0, CANARY_HEIGHT_MM))
                Line((0.0, CANARY_HEIGHT_MM), (0.0, 0.0))
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360)
    return part.part


def render_canary_preview(mesh: trimesh.Trimesh, out_path: Path) -> None:
    pw, ph = 640, 460
    header_h = 74
    pad = 16
    W = pw * 2 + pad * 3
    H = header_h + ph + pad * 2

    sheet = Image.new("RGB", (W, H), (235, 239, 245))
    draw = ImageDraw.Draw(sheet)
    f_title = stylus_cad.load_font(24, bold=True)
    f_sub = stylus_cad.load_font(14, bold=False)
    f_lbl = stylus_cad.load_font(15, bold=True)
    f_dim = stylus_cad.load_font(14, bold=True)
    f_note = stylus_cad.load_font(13, bold=False)

    draw.rectangle([(0, 0), (W, header_h)], fill=(26, 32, 44))
    vol_cm3 = mesh.volume / 1000.0
    draw.text((24, 14), "CC2 3rd Probe: Slender Breakaway Canary (Crash-Test Gauge)", fill=(255, 255, 255), font=f_title)
    draw.text(
        (24, 46),
        f"Ø14.0 mm breakaway foot  •  Ø4.4 mm slender tower  •  R2.2 mm top hemisphere  •  22.00 mm height  •  {vol_cm3:.2f} cm³ PLA",
        fill=(186, 204, 228),
        font=f_sub,
    )

    views = [
        ("ISOMETRIC VIEW (POST-SCAN TEST PROBE)", 35, 26, (217, 119, 6), 0.18),
        ("SIDE ELEVATION (BREAKAWAY GEOMETRY)", 0, 0, (217, 119, 6), 0.22),
    ]
    for idx, (title, az, el, col, marg) in enumerate(views):
        ox = pad + idx * (pw + pad)
        oy = header_h + pad
        panel, meta = stylus_cad.render_mesh_view(mesh, pw, ph, az, el, base_rgb=col, margin_frac=marg)
        pdraw = ImageDraw.Draw(panel)
        pdraw.rectangle([(0, 0), (pw - 1, ph - 1)], outline=(205, 214, 226), width=2)
        pdraw.text((14, 12), title, fill=(30, 41, 59), font=f_lbl)

        if idx == 1:
            proj = meta["project"]
            p_bl = proj((-CANARY_BASE_RADIUS_MM, 0, 0))
            p_br = proj((CANARY_BASE_RADIUS_MM, 0, 0))
            p_top = proj((0, 0, CANARY_HEIGHT_MM))
            p_sl = proj((-CANARY_RADIUS_MM, 0, 12.0))
            p_sr = proj((CANARY_RADIUS_MM, 0, 12.0))
            stylus_cad.draw_dim_v(pdraw, p_br[0] + 42, p_top[1], p_br[1], "22.0 mm", f_dim)
            stylus_cad.draw_dim_h(pdraw, p_bl[0], p_br[0], p_bl[1] + 20, "Ø 14.0 mm cold-release foot", f_dim, above=False)
            pdraw.line([(p_sr[0] + 4, p_sr[1]), (p_sr[0] + 46, p_sr[1])], fill=(51, 65, 85), width=1)
            pdraw.text((p_sr[0] + 50, p_sr[1] - 10), "Ø 4.4 mm shaft + R2.2 dome", fill=(51, 65, 85), font=f_note)
        else:
            pdraw.text((14, ph - 26), "Printed after scan, tested after bed cools to <=35 C for safe breakaway", fill=(71, 85, 105), font=f_note)

        sheet.paste(panel, (ox, oy))

    sheet.save(out_path)


if __name__ == "__main__":
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    solid = build_canary()
    export_stl(solid, str(OUT_STL), tolerance=0.01, angular_tolerance=0.05)

    mesh = trimesh.load(str(OUT_STL))
    print(f"Exported: {OUT_STL}")
    print(f"  Extents (mm): {mesh.extents.round(3)}, Volume: {mesh.volume / 1000.0:.3f} cm^3")
    print(f"  Watertight: {mesh.is_watertight}, Bodies: {len(mesh.split())}")
    assert mesh.is_watertight and len(mesh.split()) == 1
    assert abs(mesh.bounds[1][2] - CANARY_HEIGHT_MM) < 0.02

    render_canary_preview(mesh, OUT_PNG)
    print(f"Rendered preview: {OUT_PNG}")
