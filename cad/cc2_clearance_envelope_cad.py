#!/usr/bin/env python3
"""
3D CAD Exporter (.step + .stl + 4-View Z-Colored Preview) for the Measured
Elegoo Centauri Carbon 2 Toolhead Clearance Envelope (`profiles/elegoo-centauri-carbon-2.json`).

Converts the exported PancakeSlicer `orca.head_envelope.v1` boxes into:
  - calibration/cc2_measured_toolhead_envelope.step
  - calibration/cc2_measured_toolhead_envelope.stl
  - calibration/cc2_measured_toolhead_envelope_preview.png
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import trimesh
from build123d import (
    Align,
    Box,
    Compound,
    Location,
    export_step,
    export_stl,
)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cc2_calibration_stylus as stylus_cad

ROOT_DIR = Path(__file__).resolve().parent.parent
DEFAULT_PROFILE = ROOT_DIR / "profiles" / "elegoo-centauri-carbon-2.json"
OUT_DIR = ROOT_DIR / "models"
IMG_DIR = ROOT_DIR / "docs" / "images"
OUT_STEP = OUT_DIR / "cc2_measured_toolhead_envelope.step"
OUT_STL = OUT_DIR / "cc2_measured_toolhead_envelope.stl"
OUT_PNG = IMG_DIR / "cc2_measured_toolhead_envelope_preview.png"


def z_to_rgb(z: float) -> tuple[int, int, int]:
    stops = [
        (0.0,  (226, 232, 240)),  # nozzle tip (silver-white)
        (2.0,  (220,  58,  72)),  # lowest prongs (red-coral)
        (4.0,  (242, 114,  58)),  # duct underside (orange)
        (7.0,  (245, 184,  65)),  # mid step (amber)
        (11.0, ( 86, 198, 138)),  # 45-deg cone / upper shroud (green)
        (15.0, ( 42, 182, 206)),  # open corridor (teal)
        (20.0, ( 59, 130, 246)),  # upper body (blue)
        (45.0, ( 99, 102, 241)),  # carriage top (indigo)
    ]
    if z <= stops[0][0]:
        return stops[0][1]
    for i in range(len(stops) - 1):
        z0, c0 = stops[i]
        z1, c1 = stops[i + 1]
        if z0 <= z <= z1:
            t = (z - z0) / (z1 - z0)
            return (
                int(round(c0[0] + t * (c1[0] - c0[0]))),
                int(round(c0[1] + t * (c1[1] - c0[1]))),
                int(round(c0[2] + t * (c1[2] - c0[2]))),
            )
    return stops[-1][1]


def build_envelope_compound(profile_doc: dict, max_z_mm: float = 50.0) -> tuple[Compound, list[dict]]:
    solids = []
    used_boxes = []
    for b in profile_doc["boxes"]:
        if b.get("infinite_x") or b.get("infinite_y"):
            continue
        x0, y0, z0 = [float(v) for v in b["min"]]
        x1, y1, z1 = [float(v) for v in b["max"]]
        if z0 >= max_z_mm:
            continue
        z1_c = min(z1, max_z_mm)
        dx, dy, dz = x1 - x0, y1 - y0, z1_c - z0
        if dx <= 1e-4 or dy <= 1e-4 or dz <= 1e-4:
            continue
        solid = Box(dx, dy, dz, align=(Align.MIN, Align.MIN, Align.MIN)).move(Location((x0, y0, z0)))
        solids.append(solid)
        used_boxes.append({"min": [x0, y0, z0], "max": [x1, y1, z1_c], "nozzle": bool(b.get("nozzle"))})
    return Compound(children=solids), used_boxes


def render_boxes_view(
    boxes: list[dict],
    width: int,
    height: int,
    azim_deg: float,
    elev_deg: float,
    bg_rgb=(19, 28, 43),
    margin_frac: float = 0.16,
) -> Image.Image:
    """Fast painter's-algorithm Z-colored box renderer."""
    # Build 6 quad faces per box
    verts_list = []
    quads = []
    q_colors = []
    idx_base = 0

    for b in boxes:
        x0, y0, z0 = b["min"]
        x1, y1, z1 = b["max"]
        v = [
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ]
        verts_list.extend(v)
        col = (226, 232, 240) if b["nozzle"] else z_to_rgb(z0)
        # Outward CCW quads: bottom(-Z), top(+Z), front(-Y), back(+Y), left(-X), right(+X)
        faces = [
            (0, 3, 2, 1),
            (4, 5, 6, 7),
            (0, 1, 5, 4),
            (2, 3, 7, 6),
            (0, 4, 7, 3),
            (1, 2, 6, 5),
        ]
        for f in faces:
            quads.append((idx_base + f[0], idx_base + f[1], idx_base + f[2], idx_base + f[3]))
            q_colors.append(col)
        idx_base += 8

    verts = np.array(verts_list, dtype=float)
    center = 0.5 * (verts.min(axis=0) + verts.max(axis=0))
    verts -= center

    R = stylus_cad._rotation_matrix(azim_deg, elev_deg)
    v_rot = verts @ R.T
    q_arr = np.array(quads, dtype=int)
    fv = v_rot[q_arr]  # (Q, 4, 3)

    e1 = fv[:, 1] - fv[:, 0]
    e2 = fv[:, 2] - fv[:, 0]
    normals = np.cross(e1, e2)
    n_len = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(n_len, 1e-12))

    vis = np.nonzero(normals[:, 2] > -0.02)[0]
    depths = fv[vis, :, 2].mean(axis=1)
    order = vis[np.argsort(depths)]

    span_x = max(v_rot[:, 0].max() - v_rot[:, 0].min(), 1e-6)
    span_y = max(v_rot[:, 1].max() - v_rot[:, 1].min(), 1e-6)
    scale = min(width * (1.0 - 2 * margin_frac) / span_x, height * (1.0 - 2 * margin_frac) / span_y)
    mid_x = 0.5 * (v_rot[:, 0].max() + v_rot[:, 0].min())
    mid_y = 0.5 * (v_rot[:, 1].max() + v_rot[:, 1].min())
    px = width * 0.5 + (v_rot[:, 0] - mid_x) * scale
    py = height * 0.5 - (v_rot[:, 1] - mid_y) * scale

    l1 = np.array([0.4, 0.55, 0.72]); l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.55, -0.35, 0.76]); l2 /= np.linalg.norm(l2)
    nd1 = np.clip(normals[order] @ l1, 0.0, 1.0)
    nd2 = np.clip(normals[order] @ l2, 0.0, 1.0)
    shade = 0.34 + 0.54 * nd1 + 0.18 * nd2

    img = Image.new("RGB", (width, height), bg_rgb)
    draw = ImageDraw.Draw(img)
    for k, qi in enumerate(order):
        s = float(shade[k])
        r, g, b = q_colors[qi]
        col = (min(255, int(r * s)), min(255, int(g * s)), min(255, int(b * s)))
        i0, i1, i2, i3 = quads[qi]
        draw.polygon([(px[i0], py[i0]), (px[i1], py[i1]), (px[i2], py[i2]), (px[i3], py[i3])], fill=col)

    return img


def render_preview(boxes: list[dict], out_path: Path, subtitle: str | None = None) -> None:
    pw, ph = 680, 470
    header_h = 74
    pad = 16
    W = pw * 2 + pad * 3
    H = header_h + ph * 2 + pad * 3

    sheet = Image.new("RGB", (W, H), (11, 17, 32))
    draw = ImageDraw.Draw(sheet)
    f_title = stylus_cad.load_font(24, bold=True)
    f_sub = stylus_cad.load_font(14, bold=False)
    f_lbl = stylus_cad.load_font(15, bold=True)
    f_note = stylus_cad.load_font(13, bold=False)

    draw.rectangle([(0, 0), (W, header_h)], fill=(15, 23, 42))
    draw.text((24, 14), "CC2 Measured Toolhead Clearance Envelope — 3D CAD (.STEP / .STL)", fill=(248, 250, 252), font=f_title)
    sub_text = subtitle or "Generated from 672-pt uniform 3.0 mm straight-pin scan + canary ladder (flex=0.15 mm)  •  Color = Z height (0..45 mm)"
    draw.text(
        (24, 46),
        sub_text,
        fill=(148, 163, 184),
        font=f_sub,
    )

    views = [
        ("ISOMETRIC VIEW (UNDERSIDE & DUCT ENVELOPE)", 38, -22, "Red/orange = lower prongs • Teal = open front cutout & rear carriage"),
        ("UNDERSIDE LOOKING UP (NOZZLE & SPLIT DUCTS)", 0, -82, "Uniform 3.0 mm straight-pin scan (zero cone smear, r >= 6 mm)"),
        ("FRONT VIEW (+Y LOOKING AT TOOLHEAD)", 0, 0, "Split chamfered prongs • Rectangular center cutout • Off-center nozzle"),
        ("RIGHT SIDE VIEW (-X/+Y PROFILE)", 90, 0, "Front (-Y) on left • Rear (+Y) on right • Lower right-rear -1.20 mm step"),
    ]
    coords = [(pad, header_h + pad), (pad * 2 + pw, header_h + pad), (pad, header_h + pad * 2 + ph), (pad * 2 + pw, header_h + pad * 2 + ph)]
    for (title, az, el, note), (ox, oy) in zip(views, coords):
        panel = render_boxes_view(boxes, pw, ph, az, el)
        pdraw = ImageDraw.Draw(panel)
        pdraw.rectangle([(0, 0), (pw - 1, ph - 1)], outline=(40, 56, 79), width=2)
        pdraw.text((14, 12), title, fill=(241, 245, 249), font=f_lbl)
        pdraw.text((14, ph - 26), note, fill=(148, 163, 184), font=f_note)
        sheet.paste(panel, (ox, oy))

    sheet.save(out_path)


if __name__ == "__main__":
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    prof = json.loads(DEFAULT_PROFILE.read_text(encoding="utf-8"))
    compound, used_boxes = build_envelope_compound(prof, max_z_mm=50.0)
    export_step(compound, str(OUT_STEP))
    export_stl(compound, str(OUT_STL), tolerance=0.05, angular_tolerance=0.2)
    render_preview(used_boxes, OUT_PNG)
    print(f"Exported STEP: {OUT_STEP} ({OUT_STEP.stat().st_size / 1024:.1f} KB, {len(used_boxes)} solids)")
    print(f"Exported STL:  {OUT_STL} ({OUT_STL.stat().st_size / 1024:.1f} KB)")
    print(f"Rendered PNG:  {OUT_PNG}")
