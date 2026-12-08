#!/usr/bin/env python3
"""
Parametric Self-Contained Load-Cell Calibration Stylus for Elegoo Centauri Carbon 2 (CC2).

Designed for the Zero-Touch "Print-and-Probe" Non-Planar Printhead Profiler:
  - Total height:    22.00 mm (apex at Z = 22.00 mm)
  - Spherical dome:  Ø 11.00 mm exact hemisphere (R = 5.50 mm, center Z = 16.50 mm)
                     -> Wide enough to never enter cooling duct openings or snag
                        heater/thermistor wires, and exact for Minkowski erosion.
  - Under-cap flare: Ø 8.00 mm -> Ø 11.00 mm over 2.00 mm (36.9 deg overhang:
                     100% support-free, zero sag).
  - Tapered stem:    Ø 15.00 mm -> Ø 8.00 mm over 8.50 mm (rigid vertically under
                     100-200 g load, narrower under cap to prevent wall side-scraping).
  - Flared base:     Ø 36.00 mm flat bottom (2.20 mm flange + conical buttress)
                     for rock-solid Textured PEI adhesion while bed stays at 55 C,
                     and clean auto-release once bed cools.
  - Recessed markings on base rim (debossed 0.4 mm, zero upward protrusion).

Outputs:
  - calibration/cc2_calibration_stylus.stl
  - calibration/cc2_calibration_stylus_preview.png
"""

import argparse
import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import trimesh
from build123d import (
    Align,
    Axis,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    FontStyle,
    Line,
    Location,
    Locations,
    Mode,
    Plane,
    Polyline,
    Text,
    ThreePointArc,
    export_stl,
    extrude,
    make_face,
    revolve,
)

# ---------------------------------------------------------------------------
# Parametric Dimensions (all in mm)
# ---------------------------------------------------------------------------
BASE_DIAMETER = 46.0        # Wide bed-adhesion foot (clears 45 deg exclusion cone + label rim)
BASE_RADIUS = BASE_DIAMETER / 2.0
BASE_FLANGE_H = 2.2         # Flat vertical flange height
BUTTRESS_TOP_Z = 6.0        # Legacy waisted-stem buttress top Z
STEM_BOT_R = 7.5            # Legacy stem radius at Z = 6.0 (Ø 15 mm)
STEM_TOP_Z = 14.5           # Legacy narrowest waist Z
STEM_TOP_R = 4.0            # Legacy waist radius (Ø 8 mm)
DOME_RADIUS = 5.5           # Ø 11.0 mm spherical cap (exact R = 5.5 mm)
DOME_CENTER_Z = 16.5        # Cap equator Z (exact join with 45 deg cone Z(r) = 22 - r at r = 5.5!)
TOTAL_HEIGHT = DOME_CENTER_Z + DOME_RADIUS  # 22.00 mm
DEFAULT_CONE_ANGLE_DEG = 45.0  # Built-in physical exclusion cone (stops nozzle at h = r * tan(45 deg))

OUT_DIR = Path(__file__).resolve().parent.parent / "models"
IMG_DIR = Path(__file__).resolve().parent.parent / "docs" / "images"
OUT_STL = OUT_DIR / "cc2_pin_r25.stl"
OUT_PNG = IMG_DIR / "cc2_pin_r25_preview.png"
OUT_DUAL_STL = OUT_DIR / "cc2_calibration_dual_stylus_plate.stl"
OUT_DUAL_PNG = IMG_DIR / "cc2_calibration_dual_stylus_preview.png"
DUAL_OFFSET_A = (-52.0, -42.0)  # -> (76.0, 86.0) when centered at (128, 128)
DUAL_OFFSET_B = (+52.0, +42.0)  # -> (180.0, 170.0) (134 mm diagonal clearance!)


def build_stylus(
    cone_angle_deg: float = DEFAULT_CONE_ANGLE_DEG,
    dome_radius: float = DOME_RADIUS,
    straight_pin: bool = False,
    pin_fillet_radius: float = 4.5,
):
    """
    Build calibration stylus solid.
    - When `straight_pin=True` (Gen-2): slender straight vertical cylindrical pin of diameter
      `2 * dome_radius` (e.g. Ø 5.0 mm for R=2.5 mm) mounted on a Ø 26 mm x 1.8 mm heated-bed
      adhesion foot with a true tangent circular concave fillet (`R = pin_fillet_radius`,
      default 4.5 mm, Z = 1.8 -> 6.3 mm) to eliminate bending stress concentration at the base.
      Zero 45-deg cone flare above the fillet -> 15.7 mm pure vertical pin reaches straight into
      narrow cutouts and detects true outer toolhead walls cleanly!
    - When `cone_angle_deg > 0` (default 45 deg): places a solid upright exclusion cone
      `Z(r) = TOTAL_HEIGHT - r * tan(cone_angle_deg)` directly under the spherical dome.
    - When `cone_angle_deg == 0` and not `straight_pin`: uses the legacy Ø 8 mm waisted stem profile.
    """
    flange_h = 1.8 if straight_pin else BASE_FLANGE_H
    base_r = max(13.0, round(dome_radius + pin_fillet_radius + 5.5, 2)) if straight_pin else (BASE_RADIUS if cone_angle_deg > 0 else 18.0)
    with BuildPart() as part:
        apex_r = 0.15
        arc_dz = math.sqrt(dome_radius**2 - apex_r**2)
        z_eq = TOTAL_HEIGHT - arc_dz

        with BuildSketch(Plane.XZ):
            with BuildLine():
                if straight_pin:
                    r_f = pin_fillet_radius
                    cx_f = dome_radius + r_f
                    cz_f = flange_h + r_f
                    Polyline(
                        (0.0, 0.0),
                        (base_r, 0.0),
                        (base_r, flange_h),
                        (cx_f, flange_h),                       # Low-profile 1.8 mm adhesion foot
                    )
                    # True tangent quarter-circle concave fillet (zero stress-concentration kink)
                    ThreePointArc(
                        (cx_f, flange_h),
                        (cx_f - r_f * math.sqrt(0.5), cz_f - r_f * math.sqrt(0.5)),
                        (dome_radius, cz_f),
                    )
                    Line((dome_radius, cz_f), (dome_radius, z_eq))  # Pure straight vertical shaft
                elif cone_angle_deg > 0:
                    t = math.tan(math.radians(cone_angle_deg))
                    r_cone_base = (TOTAL_HEIGHT - flange_h) / t
                    base_r = max(base_r, round(r_cone_base + 3.2, 2))
                    z_join = min(z_eq, TOTAL_HEIGHT - dome_radius * t)
                    pts = [
                        (0.0, 0.0),
                        (base_r, 0.0),
                        (base_r, flange_h),
                        (r_cone_base, flange_h),
                        (dome_radius, z_join),
                    ]
                    if z_join < z_eq - 1e-3:
                        pts.append((dome_radius, z_eq))
                    Polyline(*pts)
                else:
                    Polyline(
                        (0.0, 0.0),
                        (base_r, 0.0),
                        (base_r, flange_h),
                        (STEM_BOT_R + 4.5, flange_h),
                        (STEM_BOT_R, BUTTRESS_TOP_Z),
                        (STEM_TOP_R, STEM_TOP_Z),
                        (dome_radius, z_eq),
                    )
                ThreePointArc(
                    (dome_radius, z_eq),
                    (dome_radius * math.sqrt(0.5), z_eq + dome_radius * math.sqrt(0.5)),
                    (apex_r, TOTAL_HEIGHT),
                )
                Line((apex_r, TOTAL_HEIGHT), (0.0, TOTAL_HEIGHT))
                Line((0.0, TOTAL_HEIGHT), (0.0, 0.0))
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360)

        # Debossed reference labels on the flat outer rim (cut 0.4 mm down, zero upward protrusion)
        lbl_r = (0.5 * (dome_radius + pin_fillet_radius + base_r)) if straight_pin else (base_r - 1.7 if cone_angle_deg > 0 else 14.8)
        lbl_size = 2.0 if straight_pin else (2.1 if cone_angle_deg > 0 else 3.0)
        lbl_top = f"PIN R{dome_radius:g}" if straight_pin else (f"C{int(round(cone_angle_deg))} R{dome_radius:g}" if cone_angle_deg > 0 else f"R{dome_radius:g}")
        with BuildSketch(Plane.XY.offset(flange_h)):
            with Locations((0.0, -lbl_r)):
                Text(
                    "CC2 H22",
                    font_size=lbl_size,
                    font_style=FontStyle.BOLD,
                    align=(Align.CENTER, Align.CENTER),
                )
            with Locations((0.0, lbl_r)):
                Text(
                    lbl_top,
                    font_size=lbl_size,
                    font_style=FontStyle.BOLD,
                    align=(Align.CENTER, Align.CENTER),
                )
        extrude(amount=-0.4, mode=Mode.SUBTRACT)

    return part.part


def build_dual_stylus_plate(cone_angle_deg: float = DEFAULT_CONE_ANGLE_DEG):
    """Build a single-print Dual-Stylus plate: Stylus A (R=5.5 roughing) + Stylus B (R=2.5 finishing)."""
    s_rough = build_stylus(cone_angle_deg=cone_angle_deg, dome_radius=5.5).move(Location((DUAL_OFFSET_A[0], DUAL_OFFSET_A[1], 0.0)))
    s_fine = build_stylus(cone_angle_deg=cone_angle_deg, dome_radius=2.5).move(Location((DUAL_OFFSET_B[0], DUAL_OFFSET_B[1], 0.0)))
    return Compound(children=[s_rough, s_fine])


# ---------------------------------------------------------------------------
# Pure-NumPy / Pillow Software Renderer (Crisp Orthographic + Isometric Views)
# ---------------------------------------------------------------------------
def _rotation_matrix(azim_deg: float, elev_deg: float) -> np.ndarray:
    az = math.radians(azim_deg)
    # Rotate around Z by -az, then around X by -(90 - elev) so +Z maps to +Y (up on screen)
    # and camera views from +Z looking toward -Z.
    cz, sz = math.cos(-az), math.sin(-az)
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    ax = -math.radians(90.0 - elev_deg)
    cx, sx = math.cos(ax), math.sin(ax)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    return rx @ rz


def render_mesh_view(
    mesh: trimesh.Trimesh,
    width: int,
    height: int,
    azim_deg: float,
    elev_deg: float,
    base_rgb=(46, 117, 182),
    bg_rgb=(245, 247, 250),
    margin_frac: float = 0.16,
) -> tuple[Image.Image, dict]:
    """Painter's-algorithm flat-shaded orthographic render using NumPy + Pillow."""
    verts = mesh.vertices.copy()
    center = (mesh.bounds[0] + mesh.bounds[1]) * 0.5
    verts -= center

    R = _rotation_matrix(azim_deg, elev_deg)
    v_rot = verts @ R.T  # (N, 3): x right, y up, z toward viewer

    xs, ys = v_rot[:, 0], v_rot[:, 1]
    span_x = max(xs.max() - xs.min(), 1e-6)
    span_y = max(ys.max() - ys.min(), 1e-6)
    usable_w = width * (1.0 - 2.0 * margin_frac)
    usable_h = height * (1.0 - 2.0 * margin_frac)
    scale = min(usable_w / span_x, usable_h / span_y)

    cx_pix = width * 0.5
    cy_pix = height * 0.5
    mid_x = 0.5 * (xs.max() + xs.min())
    mid_y = 0.5 * (ys.max() + ys.min())

    px = cx_pix + (v_rot[:, 0] - mid_x) * scale
    py = cy_pix - (v_rot[:, 1] - mid_y) * scale

    faces = mesh.faces
    f_v = v_rot[faces]  # (F, 3, 3)
    e1 = f_v[:, 1] - f_v[:, 0]
    e2 = f_v[:, 2] - f_v[:, 0]
    normals = np.cross(e1, e2)
    n_len = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(n_len, 1e-12))

    # Backface culling in orthographic view (+Z is camera direction)
    visible = normals[:, 2] > -0.02
    vis_idx = np.nonzero(visible)[0]
    depths = f_v[vis_idx, :, 2].mean(axis=1)
    order = vis_idx[np.argsort(depths)]

    # Key light + rim light
    l1 = np.array([0.42, 0.55, 0.72])
    l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.55, -0.25, 0.80])
    l2 /= np.linalg.norm(l2)

    nd1 = np.clip(normals[order] @ l1, 0.0, 1.0)
    nd2 = np.clip(normals[order] @ l2, 0.0, 1.0)
    # Specular highlight on dome for clean curvature cue
    h_vec = l1 + np.array([0.0, 0.0, 1.0])
    h_vec /= np.linalg.norm(h_vec)
    spec = np.clip(normals[order] @ h_vec, 0.0, 1.0) ** 24

    shade = 0.28 + 0.62 * nd1 + 0.16 * nd2
    img = Image.new("RGB", (width, height), bg_rgb)
    draw = ImageDraw.Draw(img)

    br, bg, bb = base_rgb
    for k, fi in enumerate(order):
        s = float(shade[k])
        sp = float(spec[k]) * 55.0
        col = (
            min(255, int(br * s + sp)),
            min(255, int(bg * s + sp)),
            min(255, int(bb * s + sp)),
        )
        i0, i1, i2 = faces[fi]
        draw.polygon([(px[i0], py[i0]), (px[i1], py[i1]), (px[i2], py[i2])], fill=col)

    def project(pt3):
        p = (np.array(pt3, dtype=float) - center) @ R.T
        return (cx_pix + (p[0] - mid_x) * scale, cy_pix - (p[1] - mid_y) * scale)

    return img, {"project": project, "scale": scale}


def load_font(size: int, bold: bool = False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ]
    for path in candidates:
        if Path(path).is_file():
            return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


def draw_dim_v(draw, x, y0, y1, label, font, color=(30, 41, 59)):
    draw.line([(x, y0), (x, y1)], fill=color, width=2)
    draw.line([(x - 5, y0), (x + 5, y0)], fill=color, width=2)
    draw.line([(x - 5, y1), (x + 5, y1)], fill=color, width=2)
    ym = 0.5 * (y0 + y1)
    draw.text((x + 8, ym - 8), label, fill=color, font=font)


def draw_dim_h(draw, x0, x1, y, label, font, color=(30, 41, 59), above=False):
    draw.line([(x0, y), (x1, y)], fill=color, width=2)
    draw.line([(x0, y - 5), (x0, y + 5)], fill=color, width=2)
    draw.line([(x1, y - 5), (x1, y + 5)], fill=color, width=2)
    bbox = draw.textbbox((0, 0), label, font=font)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    xm = 0.5 * (x0 + x1) - tw * 0.5
    ty = y - th - 6 if above else y + 6
    draw.text((xm, ty), label, fill=color, font=font)


def render_preview_sheet(mesh: trimesh.Trimesh, out_path: Path, title_str: str | None = None, sub_str: str | None = None, is_dual: bool = False, cone_deg: float = DEFAULT_CONE_ANGLE_DEG, dome_r: float = DOME_RADIUS):
    pw, ph = 640, 460
    header_h = 74
    pad = 16
    W = pw * 2 + pad * 3
    H = header_h + ph * 2 + pad * 3

    sheet = Image.new("RGB", (W, H), (235, 239, 245))
    draw = ImageDraw.Draw(sheet)

    f_title = load_font(25, bold=True)
    f_sub = load_font(14, bold=False)
    f_lbl = load_font(15, bold=True)
    f_dim = load_font(14, bold=True)
    f_note = load_font(13, bold=False)

    # Header bar
    draw.rectangle([(0, 0), (W, header_h)], fill=(26, 32, 44))
    vol_cm3 = mesh.volume / 1000.0
    mass_g = vol_cm3 * 1.24 * 0.65
    if title_str is None:
        title_str = (
            "CC2 Dual-Stylus Plate (R5.5 Rough + R2.5 Fine, 45° Cone)"
            if is_dual
            else f"CC2 Calibration Stylus (R{dome_r:g} + {cone_deg:.0f}° Exclusion Cone)"
        )
    if sub_str is None:
        sub_str = (
            f"Stylus A R5.5 at (76,86) + Stylus B R2.5 at (180,170)  •  134 mm diag spacing  •  {vol_cm3:.2f} cm³ (~{mass_g:.1f} g PLA)"
            if is_dual
            else f"Ø46 mm base  •  22.00 mm height  •  Ø{2*dome_r:.1f} mm dome (R{dome_r:g})  •  {cone_deg:.0f}° physical stop cone  •  {vol_cm3:.2f} cm³ (~{mass_g:.1f} g PLA)"
        )
    draw.text((24, 14), title_str, fill=(255, 255, 255), font=f_title)
    draw.text((24, 46), sub_str, fill=(186, 204, 228), font=f_sub)

    views = [
        ("ISOMETRIC VIEW", 35, 28, (46, 117, 182), 0.16),
        ("TOP VIEW (BASE MARKINGS)", 0, 89.9, (46, 117, 182), 0.18),
        ("SIDE ELEVATION (DIMENSIONED)", 0, 0, (46, 117, 182), 0.24),
        ("UNDERSIDE / FLARE CHECK", 35, -18, (37, 99, 165), 0.17),
    ]

    positions = [
        (pad, header_h + pad),
        (pad * 2 + pw, header_h + pad),
        (pad, header_h + pad * 2 + ph),
        (pad * 2 + pw, header_h + pad * 2 + ph),
    ]

    for idx, ((title, az, el, col, marg), (ox, oy)) in enumerate(zip(views, positions)):
        panel, meta = render_mesh_view(mesh, pw, ph, az, el, base_rgb=col, margin_frac=marg)
        pdraw = ImageDraw.Draw(panel)
        pdraw.rectangle([(0, 0), (pw - 1, ph - 1)], outline=(205, 214, 226), width=2)
        pdraw.text((14, 12), title, fill=(30, 41, 59), font=f_lbl)

        if idx == 2 and not is_dual:
            # Add crisp engineering dimension callouts on Side Elevation
            proj = meta["project"]
            br_eff = 12.0 if cone_deg < 0 else (BASE_RADIUS if cone_deg > 0 else 18.0)
            fh_eff = 1.8 if cone_deg < 0 else BASE_FLANGE_H
            dome_cz = TOTAL_HEIGHT - dome_r
            p_base_l = proj((-br_eff, 0, 0))
            p_base_r = proj((br_eff, 0, 0))
            p_top = proj((0, 0, TOTAL_HEIGHT))
            p_dome_l = proj((-dome_r, 0, dome_cz))
            p_dome_r = proj((dome_r, 0, dome_cz))
            p_flange_r = proj((br_eff, 0, fh_eff))

            x_dim_r = p_base_r[0] + 44
            pdraw.line([(p_top[0] + 4, p_top[1]), (x_dim_r + 6, p_top[1])], fill=(148, 163, 184), width=1)
            pdraw.line([(p_base_r[0] + 4, p_base_r[1]), (x_dim_r + 6, p_base_r[1])], fill=(148, 163, 184), width=1)
            draw_dim_v(pdraw, x_dim_r, p_top[1], p_base_r[1], "22.0 mm", f_dim)

            y_dim_b = p_base_l[1] + 22
            draw_dim_h(pdraw, p_base_l[0], p_base_r[0], y_dim_b, f"Ø {2*br_eff:.0f}.0 mm base", f_dim, above=False)

            y_dim_t = p_top[1] - 20
            pdraw.line([(p_dome_l[0], p_dome_l[1] - 4), (p_dome_l[0], y_dim_t - 4)], fill=(148, 163, 184), width=1)
            pdraw.line([(p_dome_r[0], p_dome_r[1] - 4), (p_dome_r[0], y_dim_t - 4)], fill=(148, 163, 184), width=1)
            draw_dim_h(pdraw, p_dome_l[0], p_dome_r[0], y_dim_t, f"Ø {2*dome_r:.1f} mm pin (R{dome_r:g})", f_dim, color=(217, 119, 6), above=True)

            if cone_deg > 0:
                p_mid = proj((-12.0, 0, TOTAL_HEIGHT - 12.0 * math.tan(math.radians(cone_deg))))
                pdraw.line([(p_mid[0] - 4, p_mid[1]), (p_mid[0] - 34, p_mid[1] - 18)], fill=(5, 150, 105), width=2)
                pdraw.text((p_mid[0] - 155, p_mid[1] - 30), f"{cone_deg:.0f}° stop cone", fill=(5, 150, 105), font=f_dim)
                pdraw.text((p_mid[0] - 178, p_mid[1] - 12), "blocks >45° cavity poke", fill=(71, 85, 105), font=f_note)
            elif cone_deg < 0:
                p_mid = proj((-dome_r, 0, 11.0))
                pdraw.line([(p_mid[0] - 4, p_mid[1]), (p_mid[0] - 36, p_mid[1])], fill=(5, 150, 105), width=2)
                pdraw.text((p_mid[0] - 175, p_mid[1] - 16), "Straight vertical pin", fill=(5, 150, 105), font=f_dim)
                pdraw.text((p_mid[0] - 175, p_mid[1] + 2), "zero cone-wall smear", fill=(71, 85, 105), font=f_note)
            pdraw.text((p_flange_r[0] + 6, p_flange_r[1] - 18), f"{fh_eff:.1f} mm", fill=(71, 85, 105), font=f_note)

        elif idx == 0:
            note0 = "Print flat on Textured PEI • 0 supports • 100% solid PLA @ 210°C" if cone_deg < 0 else "Print flat on Textured PEI • 0 supports • 4 walls / 35% cubic"
            pdraw.text((14, ph - 26), note0, fill=(71, 85, 105), font=f_note)
        elif idx == 1:
            pdraw.text((14, ph - 26), "Recessed 0.4 mm rim labels (zero upward protrusion)", fill=(71, 85, 105), font=f_note)
        elif idx == 3:
            note3 = "134 mm diagonal spacing: zero toolhead interference between styluses" if is_dual else ("Straight Ø 5.0 mm pin: reaches cutouts & true outer walls cleanly" if cone_deg < 0 else "45° solid cone: 10x stiffer & automatic nozzle depth-stop")
            pdraw.text((14, ph - 26), note3, fill=(71, 85, 105), font=f_note)

        sheet.paste(panel, (ox, oy))

    sheet.save(out_path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Build CC2 Load-Cell Calibration Stylus STL & preview.")
    parser.add_argument(
        "--cone-angle",
        type=float,
        default=DEFAULT_CONE_ANGLE_DEG,
        help="Built-in physical exclusion cone angle in degrees (default 45.0; 0 for legacy waisted stem)",
    )
    parser.add_argument(
        "--dome-radius",
        type=float,
        default=DOME_RADIUS,
        help="Spherical dome radius in mm (default 5.5; use 2.5 for fine finishing stylus)",
    )
    parser.add_argument(
        "--straight-pin",
        action="store_true",
        help="Build Gen-2 slender straight vertical pin stylus (zero 45-deg cone flare, concave base fillet)",
    )
    parser.add_argument(
        "--pin-fillet-radius",
        type=float,
        default=4.5,
        help="Tangent concave base fillet radius in mm for --straight-pin (default 4.5)",
    )
    parser.add_argument(
        "--dual-plate",
        action="store_true",
        help="Export a single-print Dual-Stylus plate (R=5.5 roughing + R=2.5 finishing, 134 mm diagonal spacing)",
    )
    parser.add_argument(
        "--out-stl",
        type=Path,
        default=None,
        help="Optional custom output .stl path",
    )
    parser.add_argument(
        "--out-png",
        type=Path,
        default=None,
        help="Optional custom output preview .png path",
    )
    args = parser.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if args.dual_plate:
        out_stl = args.out_stl or OUT_DUAL_STL
        out_png = args.out_png or OUT_DUAL_PNG
        solid = build_dual_stylus_plate(cone_angle_deg=args.cone_angle)
        expected_bodies = 2
    else:
        out_stl = args.out_stl or OUT_STL
        out_png = args.out_png or OUT_PNG
        solid = build_stylus(
            cone_angle_deg=args.cone_angle,
            dome_radius=args.dome_radius,
            straight_pin=args.straight_pin,
            pin_fillet_radius=args.pin_fillet_radius,
        )
        expected_bodies = 1

    export_stl(solid, str(out_stl), tolerance=0.01, angular_tolerance=0.05)

    mesh = trimesh.load(str(out_stl))
    bodies = mesh.split()
    print(f"Exported: {out_stl}")
    print(f"  Bounds (mm): {mesh.bounds[0].round(3)} -> {mesh.bounds[1].round(3)}")
    print(f"  Extents (mm): {mesh.extents.round(3)}")
    print(f"  Volume (cm^3): {mesh.volume / 1000.0:.3f}")
    print(f"  Watertight: {mesh.is_watertight}, Winding consistent: {mesh.is_winding_consistent}, Bodies: {len(bodies)}")
    assert all(b.is_watertight for b in bodies), "Mesh body is NOT watertight!"
    assert len(bodies) == expected_bodies, f"Expected {expected_bodies} connected body(s), got {len(bodies)}!"
    assert abs(mesh.bounds[0][2]) < 1e-3, f"Bottom Z not at 0: {mesh.bounds[0][2]}"
    assert abs(mesh.bounds[1][2] - TOTAL_HEIGHT) < 0.02, f"Top Z mismatch: {mesh.bounds[1][2]}"

    render_preview_sheet(mesh, out_png, is_dual=args.dual_plate, cone_deg=(-1.0 if args.straight_pin else args.cone_angle), dome_r=args.dome_radius)
    print(f"Rendered preview: {out_png}")
