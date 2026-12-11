# Multi-Process DFM & Mechanical Physics Standards

Apply per part (incl. both post-split halves) as declared in `sdk.declare_brief()`.

**Index:** 1. Gate `L7–8` | 2. FDM `L10–23` | 3. CNC `L25–34` | 4. SLS/SLA `L36–39` | 5. Sheet Metal `L41–45` | 6. Molding `L47–50` | 7. Bearings/3-2-1/Bolts `L52–57` | 8. Stack-Up/Kinematics/Packaging `L59–63`

## 1. Process Gate
If unstated, infer from refs (inserts/`0.2–0.4 mm` clr/`45°` ramps→FDM; tool R/tapped holes/H7-g6→CNC; uniform shells→SLS/SLA; constant `t`/bend reliefs→Sheet Metal; uniform draft/thin ribs→Molding). Confirm process, material, and primary axis per part before Feature #1 via `sdk.declare_brief()`.

## 2. FDM 3D Printing (PA6-CF, PA12-CF, PET-CF, PETG-CF, ABS/ASA, TPU, PLA)
| Feature | Standard | Rule |
|---|---|---|
| **Z-Anisotropy** | Z tensile = **30–50%** of XY | Orient tension, bending, clevis shear in XY; no cantilevered Z-tension lugs |
| **Print-Z Overhangs** | `<= 45°` (`42°` safe); **ZERO fillets on ANY down-facing edge** | Build plate + internal bridge/clevis undersides on every post-split half; `45°` chamfers (`0.5–14 mm`) only |
| **Down-facing CB/Hex** | Orient UP, or **`0.2 mm` 1-layer sacrificial bridge** | Prevents circular overhang sag into through-bore |
| **Horiz. Bores (`>Ø4`)** | Teardrop (`45°` peak) or diamond crown | Eliminates sag without supports |
| **Min Wall** | `>= 1.6 mm` (critical `>= 2.0`; non-load floor `>= 0.85 mm`) | `0.4 mm` nozzle multiples |
| **Slip/Seam Clr** | `0.15–0.25 mm`/side (`0.20 mm` default PA6-CF swell) | Verify via `sdk.assert_clearance()` (`0.00 mm` fuses) |
| **CB & Captive Hex** | CB `>= head_OD + 0.30 mm`; hex `>= nut_AF + 0.25–0.35 mm` | Never nominal-on-nominal (`Ø9.0/Ø9.0`, `7.00/7.00`) |
| **Heat-Set Inserts** | Bore = measured OD `- 0.1–0.3 mm`; depth `L + 1.0 mm`; wall `>= 1.6 mm` | Bolt pulls insert **into** boss (opposite insertion face); `~Ø10 mm` tapered iron-tip cone clr |
| **Self-Tapping** | M2.5 `Ø2.20–2.25`; M3 `Ø2.70–2.80 mm`; depth `>= 2.5× D` | Prefer inserts for repeated disassembly |
| **SHCS Clearance** | M2.5 `Ø2.8–3.0`; M3 `Ø3.3–3.5` (`Ø3.8` long); M4 `Ø4.4–4.5 mm` | CB depth `head_h + 0.3–0.5 mm` |
| **HDT & Wear** | Calibrated density (`PA6-CF 50% 6-wall` `~0.65 g/cm³` printed infill vs `~1.13 g/cm³` solid stock; never Steel); `PETG-CF` ~75 °C | On cleanup, match baseline `material_density_g_cm3` via `assign_material(..., density_g_cm3=...)` (unit-aware `structural_Density` calibration `<=1%`; Layer 4 verifies physical `mass/volume` density `<=2%`, preventing `1.74×` solid-stock drift); `PA12-CF`/`PET-CF` near hot BLDC stators; pair CF with POM/unfilled gears |

## 3. CNC Milling & Turning (Aluminum 6061/7075, Steel, Delrin/POM, Brass)
| Feature | Standard | Rule |
|---|---|---|
| **Internal Corners** | `R >= tool_radius + 0.25 mm` (`1.75–3.2 mm` for 1/8"–1/4") | No sharp 90°; dogbone/T-bone for flush square mates |
| **Depth Ratios** | Pocket `<= 4× R` (`6×` max); hole `<= 5× D` (`> 8× D` costly) | Prevents chatter & drill wander |
| **Floors & Bottoms** | Sharp internal floor-wall; **NO convex external bottom fillets** | Avoids 3D ball-mill; `0.5 mm` chamfer or flat vise seat |
| **Min Wall** | Al `>= 1.0 mm` (`>= 1.5` structural); POM `>= 1.5 mm` | Avoid tall unsupported ribs |
| **Deburr & Lead-Ins** | **LAST (by setup):** `0.5 mm` break; `0.5–1.0 mm` bore lead-in | Preserves 2D CAM chains |
| **Bearings/Shoulders** | Bore H7 / Shaft g6 or k5 (`±0.01–0.02 mm`); `0.5 mm` relief | DIN 471/472 snap-ring grooves or D-flats/keyways |
| **Tapped Holes** | `>= 1.5× D` (Al), `>= 1.0× D` (Steel); blind bottom `>= 2–3` pitches | `1–2` setups (`+Z`/`-Z`) unless 5-axis confirmed |

## 4. SLS / MJF (PA12) & SLA Resin
- **Wall:** SLS/MJF `>= 1.0 mm` (`>= 1.5` structural); SLA `>= 1.2 mm`; uniform `ShellFeature`.
- **Clr & drains:** SLS/MJF `0.25–0.35 mm`; SLA `0.15–0.25 mm`; `>= Ø4 mm` drain holes on hollow cavities.
- **Threads:** Heat-set/pressed inserts in SLA (brittle hoop stress).

## 5. Sheet Metal & Laser / Waterjet Plate
- **Model:** Sheet Metal component + Rule (`t`, `R_bend`, `K-factor`); verify **Flat Pattern**.
- **Inside `R_bend`:** `>= 1.0× t` (steel), `>= 1.5× t` (6061 Al; prefer 5052); one radius/part.
- **Distances:** Hole/slot-edge `>= 1.5× t` (`>= 2× t` loaded); hole-bend `>= 2× t + R_bend`; flange `>= 4× t`; relief width `>= t`, depth `>= t + R_bend`.
- **Kerf & PEMs:** Laser kerf `0.1–0.3 mm`; `slot = tab + 0.1–0.2 mm`; PEM nuts/studs if `t < 2×` pitch.

## 6. Injection Molding & Die Casting
- **Draft FIRST:** `>= 1–2°` (`+1°` per `0.025 mm` texture) along Mold Pull Axis before fillets/`Shell`.
- **Wall/ribs/bosses:** Nominal `1.5–3.0 mm` (`Shell`); ribs `<= 0.5–0.6×` wall; boss OD `2.0–2.5×` screw/insert OD; base fillets `0.25–0.5× t`.
- **Parting line:** Sharp (zero Tier-3 chamfer).

## 7. Bearings, 3-2-1 Exact Constraint & Bolted Joints
- **Fixed–Floating (CRITICAL):** Never axially capture both bearings on a 2-bearing shaft (thermal/stack-up seizure). Fixed captures both races `±axis`; Floating captures one race (inner on shaft) and slides on outer in housing—or preloaded O/X angular-contact pair with defined shim/wave-washer preload. Seal radial clr `>= 0.15–0.20 mm`; match datasheet shoulders.
- **3-2-1 Constraint & Assembly Joints:** No double-locating (spigot + 2 dowels + tight bolts). Plane `A` (3 DOF), Axis `B` (2 DOF), Clocking `C` (1 DOF), clearance elsewhere. Ground **1** base occ; anchor custom parts/sub-assemblies via named `AsBuiltJoint`s in `"Assembly Joints"` (`RigidGroup` strictly for static COTS/fasteners).
- **Shear vs Preload:** Screws clamp only; shear via spigots, dowels, precision shoulder screws + flanged bushings (double-shear clevis), or keys.
- **Plastic Creep:** Washers or brass/steel compression limiters on structural clamped thermoplastics.
- **Lengths, Access & Bore Params:** Stocked metric lengths (M3×6,8,10,12,14,16,20,25,30,35…), `>= 1.5–2.0 mm` blind tip clr, straight-line hex-key access, `>= 1.2×` screw-length drop-in, wrench swing arcs. Fastener bore-table params (`m3_clr_d`, `m3_tap_d`, `m3_cb_d`, etc.) and `Master Datums` are auto-promoted and **exempt** from the `5–12` functional `fx` knob cap.

## 8. Stack-Up, Kinematics, Thermal & Packaging
- **1D Stack-Up & Collision Relief:** Parametric formulas (`clevis_gap = t_center + 2*t_flange + clr_axial`). Relieve real solid collisions & hardware crashes via named clearance params (Bucket 1 default = fix & waive; never passively preserve colliding geometry 1:1). For `N >= 3` stacked FDM parts (`±0.15 mm`/ea), add compliance (wave washer/shim/single-part datum).
- **Hybrid Interfaces:** Size cross-process fits for looser process; datum on most accurate part.
- **Kinematics/Toggle:** If transmission angle `μ < 25°`, add compliant stop (`TPU 95A` bumper) before dead-center/collision; verify 5 poses (`0/25/50/75/100%`, `auto_sweep=True`).
- **Keep-Outs:** Model `KEEP_OUT_*` / `NO GO` / `CUTAWAY` / `FOV` (or `Air`-material) volumes for connectors, unplug pull (`+8–15 mm`), cable bend `>= 5×` OD, antennas, and hot motor/FET zones (`audit_design.py` enforces intrusions even when hidden).
