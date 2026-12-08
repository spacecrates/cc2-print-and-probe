# Print-and-Probe Head Profiler — Printer Compatibility

The profiler prints a calibration stylus on the printer's own bed, then uses the printer's force sensor to measure the underside of the toolhead (ducts, shroud, heatsink cover) and exports a PancakeSlicer `orca.head_envelope.v1` clearance profile.

**Verified live on:** Elegoo Centauri Carbon 2 only. Every other row below is analysis, not testing.

> [!WARNING]
> The per-model sensor locations below came from AI-generated web-search summaries (2026-12-04), and some look unreliable. Treat them as leads. Confirm each printer with the hand-press test before running a scan.

## Requirements

1. **Force sensing in the path of toolhead-underside contact.** The stylus presses on ducts and shroud, not just the nozzle. Bed-mounted load cells or piezo sensors feel all of it. A sensor inside the nozzle/hotend assembly only feels parts attached to that assembly. A duct bolted to the carriage can crush against the stylus without ever triggering it.
2. **Probe control from a G-code file.** A standalone probe command with an adjustable trigger force (CC2: `PROBE` + `LOAD_CELL_SET TRIGGER=120`). Klipper `PROBE` or Marlin `G30` would also work.
3. **Live X/Y/Z telemetry** while the job runs (CC2: MQTT `api_status`; elsewhere Moonraker, `M114`, etc.).
4. **A gentle, restorable trigger.** The scan uses 120 g instead of the stock 200 g, then restores the stock value at the end.

## Likely compatible

| Printer | Why | Caveat |
|---|---|---|
| Elegoo Centauri Carbon (CC1) | Same family as the CC2, with four bed load cells. | Best validation target: CC1 CAD exists, so measured results can be checked against a known answer. |
| DIY / converted Klipper with bed load cells | `[load_cell_probe]` supports HX711, HX717, CS1237, ADS1220, ADS131M0x. | Cells must be under the bed, not in the toolhead. |
| Creality K1 / K1C / K1 Max | Search reports four strain gauges under the bed. Low confidence. | Stock firmware is locked down. Raw probe access probably needs root. |

## Partial, unsafe until tested

The sensor is in the hotend or nozzle assembly. Anything mounted to the carriage or shroud may not register, and the head could keep descending.

- Prusa MK4 / MK4S / XL / Core One (load cell in the Nextruder heatsink; fan shroud mounts outside it; XL tool changer needs one profile per tool)
- Voron TAP and other toolhead load-cell Klipper builds
- Creality K2 Plus, Ender-3 V3, Anycubic Kobra S1 (toolhead sensing per search)
- Bambu A1 / A1 mini (toolhead sensor; type unclear)
- Qidi Plus4 / Q1 Pro, Flashforge AD5X, Snapmaker U1 (conflicting or vague results; unknown)

## Not compatible

- **Separate-probe printers:** inductive, capacitive, BLTouch, CR-Touch and Klicky-style probes. They sense the bed, not toolhead contact. Examples: Elegoo Neptune 4 series, Ender-3 V2/S1 with CR-Touch, Prusa MK3 / MINI, most Sovol and Artillery bed-slingers.
- **Eddy-current probes** (Beacon, Cartographer). Distance sensing, no force path.
- **Bambu X1 / P1.** Force sensors under the bed per Bambu docs, but the firmware is closed: no standalone probe command, no adjustable trigger force, no live position feed.
- **Z-endstop-only or stall-detection homing.** Not sensitive enough to stop safely.

## Hand-press test (about 2 minutes)

1. Printer idle, nozzle cold, bed clear.
2. Watch the probe or load-cell state (CC2: raw force reading; Klipper: `QUERY_PROBE`).
3. Press gently by hand on the duct or shroud, not the nozzle.
4. If the sensor reacts, it is in the force path, so full compatibility is plausible. If only the nozzle triggers it, expect partial results at best and do not run an unattended scan.

## Next step

Run the scan on a CC1 and compare the result to the CC1 CAD profile.
