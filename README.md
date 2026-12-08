# CC2 Print-and-Probe — Automated Non-Planar Printhead Clearance Profiler

An automated, zero-hardware-mod **"Print-and-Probe"** metrology workflow that uses the **Elegoo Centauri Carbon 2 (CC2)**'s built-in bed strain-gauge load cells to map the exact 3D underside clearance envelope of its stock toolhead — and exports a verified `orca.head_envelope.v1` profile for **PancakeSlicer** and non-planar slicing.

<p align="center">
  <img src="docs/images/cc2_measured_toolhead_envelope_preview.png" alt="CC2 Measured Toolhead Clearance Envelope 3D CAD Preview" width="100%">
</p>

## Why This Exists

Non-planar slicing (e.g., [PancakeSlicer](https://github.com/zimengxiong/pancakeslicer)) relies on an accurate 3D bounding model of everything hanging below the carriage (fan ducts, cowling prongs, silicone sock, heater block, and X-gantry) so steep non-planar moves never collide with already-printed geometry.

Because the Elegoo Centauri Carbon 2 has four strain-gauge load cells mounted **under the build plate**, any upward contact force transmitted through a rigid PLA pin printed on the bed triggers Klipper's stock `PROBE` command the instant *any* part of the toolhead underside touches the pin — **no firmware mods, rooting, or external probes required**.

This also means the exact same workflow can be used to map **any custom fan shroud, high-clearance non-planar duct, or toolhead mod** installed on the CC2 — without needing CAD files or manual caliper measurements. (The included profile was measured on a stock CC2 toolhead; custom shrouds and toolhead mods haven't been tested yet, though the pipeline is ready for them whenever you swap hardware.)

---

## Quick Start: Use the Verified CC2 Profile Directly

If you just want the verified stock **Elegoo Centauri Carbon 2 (0.4 mm nozzle)** head profile for PancakeSlicer:

- **Head profile JSON:** [`profiles/elegoo-centauri-carbon-2.json`](profiles/elegoo-centauri-carbon-2.json) (`orca.head_envelope.v1`, `834` boxes, `calibrated: true`, `margin: 0.3 mm`, `lateral_margin: 0.3 mm`)
- **3D CAD models of the measured envelope:**
  - STL mesh: [`models/cc2_measured_toolhead_envelope.stl`](models/cc2_measured_toolhead_envelope.stl)
  - STEP assembly (zipped): [`models/cc2_measured_toolhead_envelope.step.zip`](models/cc2_measured_toolhead_envelope.step.zip)

### Measured Stock CC2 Clearances (`+X` right, `+Y` rear, `+Z` up from nozzle tip)

<p align="center">
  <img src="docs/images/cc2_z_clearance_heatmap.png" alt="CC2 Uniform 3.0 mm Z-Clearance Heatmap" width="85%">
</p>

| Toolhead Region | Measured Clearance Above Nozzle Tip |
|---|---|
| Lowest split blower duct prongs (left / right) | **`3.55 – 4.20 mm`** |
| Right-rear duct step (`+12..+18, +6..+9`) | **`4.08 – 4.47 mm`** |
| Center front cutout & rear corridor | **`15.0 – 20.0+ mm`** open arch |
| Rear carriage underside (`Y = +20..+45 mm`) | Flat **`13.5 – 14.1 mm`** |
| Physical toolhead footprint (`Z < 48 mm`) | `X [-27.4 .. +34.4] mm`, `Y [-37.4 .. +45.1] mm` |
| Effective cardinal clearance slopes (with `0.3 mm` slicer margin) | **`5.3°`** front (`-Y`) · **`5.9°`** right (`+X`) · **`7.6°`** left (`-X`) · **`16.4°`** rear (`+Y`) |

---

## How the Print-and-Probe Method Works

1. **Print a Solid Calibration Pin in Place (`210 °C` PLA):**
   - Prints a `22.00 mm` tall, `Ø 5.0 mm` (`R = 2.5 mm` hemispherical tip) straight vertical PLA pin on a `Ø 24 mm × 1.8 mm` heated-bed adhesion foot with a structural base fillet (`0.12 mm` layer height, `6` walls / `100%` solid infill, contour scarf joint for zero seam ridge).
   - A straight vertical shaft (zero `45°` cone skirt) reaches directly up inside the CC2's rectangular front cutout and right next to vertical walls without cone-flank smearing.
2. **Pin-Safe Two-Stage Nozzle Cleaning & Active Cool-Down:**
   - Retracts `-5.0 mm`, lifts to `Z = 34 mm`, travels `>135 mm` away from the pin to the front-left bare-bed margin, and runs a warm-snap wipe (`~155 °C`, `+0.15 mm` above `PROBE`-registered PEI) followed by active blower cool-down to `~40 °C` and a cold-tip polish wipe (`+0.18 mm`) while keeping the bed at `55 °C` so the pin remains firmly bonded.
3. **Stock-Firmware Gentle Load-Cell Scan (`672` Uniform `3.0 mm` Probes):**
   - Runs `BED_MESH_CLEAR` (for raw uncompensated kinematic Z) and lowers trigger force via `LOAD_CELL_SET TRIGGER=120` (40% gentler than stock `200 g`).
   - Probes 4 bare-bed tilt reference points (`r = 70 mm`), opening pin apex height, a uniform `3.0 mm` Cartesian grid across the full toolhead down to `r = 6.0 mm` from the nozzle, and a closing **3D stylus integrity check** (closing apex height + 4 symmetric `±1.38 mm` dome-slope taps to catch any sub-millimeter Z drift or lateral XY slip).
   - Restores `LOAD_CELL_SET TRIGGER=200` and shuts off all heaters at job end.
4. **Read-Only LAN MQTT Capture & Conservative Minkowski Reconstruction:**
   - [`scripts/capture_cc2_profiler_mqtt.py`](scripts/capture_cc2_profiler_mqtt.py) subscribes to the CC2's local MQTT status topic (`elegoo/<serial>/api_status`) and logs the settled `result.gcode_move` `(X, Y, Z)` contact height at each probe dwell.
   - [`scripts/process_cc2_head_profile.py`](scripts/process_cc2_head_profile.py) fits the bare-bed tilt plane (`RMS = 0.056 mm`), validates closing 3D integrity (`Z drift = +0.0025 mm`, `XY shift = 0.272 mm`), applies exact spherical-dome Minkowski free-space opening (`R = 2.5 mm`), trims flush to the toolhead perimeter, and preserves the nozzle cone, heater block/sock, seamless upper body (`Z = 20..117.76 mm`), and X-gantry.

<p align="center">
  <img src="docs/images/cc2_pin_r25_preview.png" alt="Gen-2 Straight Calibration Pin CAD" width="49%">
  <img src="docs/images/cc2_pin3mm_grid_preview.png" alt="Uniform 3.0 mm Grid and Nozzle Wipe Layout" width="49%">
</p>

---

## Physical Verification: Progressive "Canary Ladder"

To verify the exported zero-margin envelope (`flex_margin = 0.0 mm`) on real hardware and pinpoint the exact physical contact threshold, we ran high-speed **4-axis (`X`, `Y`, `+45°`, `-45°`) contour-following sweeps** around a breakaway `22.0 mm` PLA pin on a cooled Textured PEI plate, stepping the vertical offset down from `+0.60 mm` until first contact ([`data/cc2_canary_ladder_report.json`](data/cc2_canary_ladder_report.json)):

| Rung | Offset vs. `0.0 mm` Profile | Result | Single-Rung ΔZ | Single-Rung ΔXY |
|---:|---:|---|---:|---:|
| 0 | `+0.60 mm` | **PASS** | — | — |
| 1 | `+0.40 mm` | **PASS** | `-0.030 mm` | `0.006 mm` |
| 2 | `+0.25 mm` | **PASS** | `-0.018 mm` | `0.012 mm` |
| 3 | `+0.15 mm` | **PASS** | `-0.038 mm` | `0.020 mm` |
| 4 | `+0.05 mm` | **PASS** | `-0.068 mm` | `0.007 mm` |
| 5 | `-0.05 mm` | **PASS** | `-0.028 mm` | `0.000 mm` |
| 6 | **`-0.15 mm`** | **First very slight audible graze** *(stopped immediately; pin unbroken)* | — | — |

Because PancakeSlicer applies its own `margin = 0.3 mm` and `lateral_margin = 0.3 mm` on top of the head envelope, exporting the profile at `flex_margin = 0.0 mm` avoids double-dipping safety margins while still delivering **`+0.45 mm` of empirically verified physical clearance** above first audible touch.

---

## Reproducing or Mapping Custom Shrouds & Toolhead Mods

If you install a **custom fan shroud, aftermarket blower duct, or other toolhead mod** on your CC2 (or want to re-verify your own printer's tolerances), you can run this exact pipeline to generate a custom `orca.head_envelope.v1` profile for your setup — just pass `--no-perimeter-trim` to `process_cc2_head_profile.py` if your custom shroud extends outside the stock CC2 XY footprint.

### Prerequisites
- Python 3.10+ (`pip install -r requirements.txt`; `build123d` / `trimesh` / `Pillow` are only needed if regenerating CAD models or renders).
- CC2 in **LAN-Only Mode** with your printer IP (`CC2_HOST`) and LAN Access Code (`CC2_TOKEN`). Set them as environment variables or in a local `.env` file (ignored by `.gitignore`):
  ```bash
  export CC2_HOST="192.168.1.50"
  export CC2_TOKEN="your-lan-access-code"
  ```

### Step-by-Step Pipeline

1. **Run the offline solver self-test (no printer needed):**
   ```bash
   python3 scripts/process_cc2_head_profile.py --self-test
   ```
2. **Slice [`models/cc2_pin_r25.stl`](models/cc2_pin_r25.stl) for PLA @ `210 °C`:**
   - Recommended slicer settings: `0.12 mm` layer height, `6` walls, `100%` infill, `45 mm/s` outer wall, random seam / contour scarf joint, `60 °C` bed, no brim/skirt, centered on the bed.
   - *(Optional headless PancakeSlicer helper: `scripts/slice_cc2_stylus.py`.)*
3. **Generate the single-file Print-and-Probe `.gcode` + plan JSON (with built-in safety validator):**
   ```bash
   python3 scripts/build_cc2_profiler_gcode.py \
     --base gcode/cc2_pin_r25_base.gcode \
     --mode dense \
     --straight-pin \
     --dome-radius 2.5 \
     --grid-step 3.0 \
     --min-radius 6.0 \
     --probe-speed 3 \
     --adj-travel-z 26.0 \
     --out gcode/cc2_print_and_probe_pin3mm.gcode
   ```
4. **Start the read-only MQTT capture listener, then upload and start the print:**
   ```bash
   python3 scripts/capture_cc2_profiler_mqtt.py \
     --plan gcode/cc2_print_and_probe_pin3mm_plan.json \
     --out data/my_cc2_capture.json

   # In a second terminal:
   python3 scripts/send_to_cc2.py gcode/cc2_print_and_probe_pin3mm.gcode
   # Then start the job from the CC2 touchscreen (disable pre-print auto-leveling if reusing an existing pin).
   ```
5. **Reconstruct the `orca.head_envelope.v1` profile from captured data:**
   ```bash
   python3 scripts/process_cc2_head_profile.py \
     --capture data/cc2_pin3mm_v2_part1.json \
     --capture data/cc2_pin3mm_v2_part2.json \
     --flex-margin 0.0 \
     --exclusion-cone-deg 0.0 \
     --out profiles/elegoo-centauri-carbon-2.json
   ```
6. **(Optional) Verify on hardware with the Progressive Canary Ladder:**
   ```bash
   # Offline dry-run + 3D sub-step collision check first:
   python3 scripts/run_cc2_canary_ladder.py \
     --capture data/cc2_pin3mm_v2_part1.json \
     --capture data/cc2_pin3mm_v2_part2.json \
     --dry-run
   ```

> **Safety & Network Notice:** Always supervise your printer during custom probing or high-speed contour verification runs. If a job is cancelled mid-scan, power-cycle the printer or send `LOAD_CELL_SET TRIGGER=200` to restore the factory load-cell trigger threshold. Note that the CC2's stock LAN-Only HTTP (`:80`) and MQTT (`:1883`) interfaces are unencrypted — run these scripts only on a trusted local network, and never commit a `.env` file with your LAN Access Code. See [`COMPATIBILITY.md`](COMPATIBILITY.md) before attempting this workflow on non-CC2 printers (never run unattended on toolhead-mounted nozzle sensors where the fan shroud can bypass the sensor).

---

## Repository Layout

| Path | Description |
|---|---|
| `profiles/elegoo-centauri-carbon-2.json` | Final verified CC2 `orca.head_envelope.v1` head profile (`834` boxes, `flex_margin = 0.0 mm`) |
| `profiles/elegoo-centauri-carbon.json` | Reference CC1 head profile derived from OpenCentauri GPL-3.0 CAD (used for upper body `>= 20 mm`, nozzle cone, heater block, X-gantry, and `--self-test`) |
| `scripts/` | G-code generators, read-only MQTT capture listener, Minkowski solver, Canary Ladder calibrator, and CC2 uploader |
| `cad/` | Parametric `build123d` scripts for the straight calibration pin, breakaway canary, and 3D `.step`/`.stl` envelope exporter |
| `models/` | Ready-to-slice `.stl` pins plus the measured CC2 toolhead `.stl` and zipped `.step` CAD |
| `data/` | Complete live Gen-2 `672`-probe dataset, diagnostic report, and Progressive Canary Ladder captures |
| `docs/images/` | CAD renders, uniform `3.0 mm` Z-clearance heatmap, and scan grid / wipe-zone layout |
| `COMPATIBILITY.md` | Printer force-sensor compatibility notes and 2-minute hand-press verification test |

## License & Attributions

- **MIT License** ([`LICENSE`](LICENSE)): Applies to all original code, CAD generators, calibration/canary pin STLs, raw capture datasets, and documentation (`scripts/`, `cad/`, `models/cc2_pin_r25.stl`, `models/cc2_verification_canary.stl`, `data/`, `docs/`, `README.md`, `COMPATIBILITY.md`).
- **AGPL-3.0 / GPL-3.0** ([`LICENSES/AGPL-3.0.txt`](LICENSES/AGPL-3.0.txt), [`LICENSES/GPL-3.0.txt`](LICENSES/GPL-3.0.txt)): Applies to [`profiles/elegoo-centauri-carbon.json`](profiles/elegoo-centauri-carbon.json) (verbatim from [PancakeSlicer](https://github.com/zimengxiong/pancakeslicer), derived from [OpenCentauri/cad](https://github.com/OpenCentauri/cad)) and to the derived CC2 envelope files that incorporate its preserved nozzle, heater block, upper-carriage (`Z >= 20 mm`), and X-gantry boxes ([`profiles/elegoo-centauri-carbon-2.json`](profiles/elegoo-centauri-carbon-2.json), [`models/cc2_measured_toolhead_envelope.stl`](models/cc2_measured_toolhead_envelope.stl), and [`models/cc2_measured_toolhead_envelope.step.zip`](models/cc2_measured_toolhead_envelope.step.zip); modified 2026-12-08 with live CC2 load-cell underside measurements).
