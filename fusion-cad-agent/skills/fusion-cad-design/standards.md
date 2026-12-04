# Multi-Process DFM & Mechanical Engineering Physics Standards

Apply the section matching the confirmed manufacturing process declared per part in `sdk.declare_brief()`. Hybrid assemblies are standard—declare process, material, and primary orientation **per component** (including *both* post-split halves).

## Contents
1. [Process Selection Gate](#1-process-selection-gate) *(L17–21)*
2. [FDM 3D Printing](#2-fdm-3d-printing-pa6-cf-pa12-cf-pet-cf-petg-cf-absasa-tpu-pla) *(L25–39)*
3. [CNC Milling & Turning](#3-cnc-milling--turning-aluminum-60617075-steel-delrinpom-brass) *(L43–53)*
4. [SLS / MJF & SLA Resin](#4-sls--mjf-pa12--sla-resin) *(L57–61)*
5. [Sheet Metal & Laser / Waterjet Plate](#5-sheet-metal--laser--waterjet-cut-plate) *(L65–70)*
6. [Injection Molding & Die Casting](#6-injection-molding--die-casting) *(L74–78)*
7. [Bearings, 3-2-1 Exact Constraint & Bolted Joint Mechanics](#7-bearings-3-2-1-exact-constraint--bolted-joint-mechanics) *(L82–91)*
8. [Tolerance Stack-Up, Kinematics, Thermal & Cable Packaging](#8-tolerance-stack-up-kinematics-thermal--cable-packaging) *(L95–100)*

---

## 1. Process Selection Gate

If the user has not stated the manufacturing process:
1. Infer from referenced designs (heat-set inserts, `0.2–0.4 mm` clearances, `45°` ramps → FDM; tool radii, tapped holes, H7/g6 fits → CNC; uniform shells → SLS/SLA; constant thickness + bend reliefs → Sheet Metal; uniform draft + thin ribs → Injection Molding).
2. Confirm process, material, and orientation per part before Feature #1 and store via `sdk.declare_brief()`.

---

## 2. FDM 3D Printing (PA6-CF, PA12-CF, PET-CF, PETG-CF, ABS/ASA, TPU, PLA)

| Feature | Recommended Standard | Notes |
|---|---|---|
| **Anisotropy (Z-axis layer lines)** | Inter-layer Z tensile strength is only **30–50%** of XY | Orient primary tension, bending, and clevis shear loads in XY; never load thin cantilevered lugs in Z-tension |
| **Print-Z Overhang Discipline** | Max unsupported overhang `<= 45°` (`42°` conservative); **ZERO fillets on ANY down-facing horizontal edge** | Applies to **build-plate bottom edges AND internal bridge/clevis undersides** across every post-split half—use `45°` chamfers (`0.5–14 mm`) only! |
| **Down-facing counterbores / hex pockets** | Flip print orientation so pocket faces UP, OR add **`0.2 mm` 1-layer sacrificial bridge diaphragm** | Prevents floating circular overhangs collapsing into the smaller through-bore |
| **Horizontal bores (`> Ø4 mm`)** | Add teardrop (`45°` peak) or diamond crown | Eliminates sagging bore crowns without supports |
| **Min structural wall** | `>= 1.6 mm` (critical load `>= 2.0 mm`; local non-load floor `>= 0.85 mm`) | Align multiples to `0.4 mm` nozzle perimeters |
| **Sliding / slip / seam clearance** | `0.15 – 0.25 mm` per side (`0.20 mm` default for PA6-CF moisture swell) | Verify numerically with `sdk.assert_clearance()`—`0.00 mm` fuses solid! |
| **Counterbores & captive hex pockets** | CB `>= head_OD + 0.30 mm`; hex pocket `>= nut_AF + 0.25–0.35 mm` | Never model nominal-on-nominal (`Ø9.0` on `Ø9.0` or `7.00` on `7.00` won't assemble!) |
| **Heat-set inserts** | Size bore from **measured** insert OD minus `0.1–0.3 mm` interference; depth `insert_len + 1.0 mm`; boss radial wall `>= 1.6 mm` | **Pull-out direction:** bolt MUST pull insert **into** the plastic boss (from opposite side of insertion face), never out of it. Provide `~Ø10 mm` tapered clearance cone for soldering-iron tip |
| **Self-tapping into plastic** | M2.5 `Ø2.20–2.25 mm`; M3 `Ø2.70–2.80 mm`; engagement `>= 2.5× D` | Prefer heat-set inserts for anything disassembled repeatedly |
| **Clearance holes (SHCS)** | M2.5 `Ø2.8–3.0 mm`; M3 `Ø3.3–3.5 mm` (`Ø3.8 mm` long stacks); M4 `Ø4.4–4.5 mm` | Match head CB depth `head_h + 0.3–0.5 mm` |
| **Material HDT & wear** | Assign calibrated material density (e.g., `PA6-CF 50% 6-wall` ~`1.0–1.2 g/cm³`, not default Steel); `PETG-CF` softens ~75 °C near hot motors | Use `PA12-CF` / `PET-CF` near hot BLDC stators; pair CF housings with POM bushings or unfilled gears (avoid CF-on-CF dry wear) |

---

## 3. CNC Milling & Turning (Aluminum 6061/7075, Steel, Delrin/POM, Brass)

| Feature | Recommended Standard | Notes |
|---|---|---|
| **Internal vertical pocket corners** | Fillet `R >= tool_radius + 0.25 mm` (typical `R >= 1.75–3.2 mm` for 1/8"–1/4" endmills) | Never model sharp 90° internal vertical corners; add dogbone/T-bone reliefs if square mating part must seat flush |
| **Pocket depth-to-radius & hole L/D** | Pocket depth `<= 4× R` (`6×` max); hole depth `<= 5× D` standard (`> 8× D` expensive) | Prevents endmill chatter and drill wander |
| **Floor & external bottom edges** | Internal floor-to-wall corners sharp (standard flat endmill); **NO convex external bottom fillets** | External bottom fillets force costly 3D ball-endmill surfacing—use `0.5 mm` chamfer or flat vise seat |
| **Min wall thickness** | Aluminum `>= 1.0 mm` (structural `>= 1.5 mm`); POM `>= 1.5 mm` | Avoid tall unsupported thin ribs |
| **Deburr & lead-in chamfers** | **Apply LAST (grouped by setup face)** — `0.5 mm` edge break; `0.5–1.0 mm` bore lead-in | Keeps 2D CAM chamfer contour chains intact |
| **Bearing fits & shaft shoulders** | Bore H7 / Shaft g6 or k5 (`±0.01–0.02 mm` nominal); `0.5 mm` shoulder relief undercut | Add DIN 471/472 retaining-ring grooves or D-flats/keyways per datasheet |
| **Tapped holes** | Engagement `>= 1.5× D` (Al), `>= 1.0× D` (Steel); blind bottom clearance `>= 2–3` pitches past thread | Keep setups to `1–2` primary axes (`+Z`/`-Z`) unless 5-axis confirmed |

---

## 4. SLS / MJF (PA12) & SLA Resin

- **Min wall:** SLS/MJF `>= 1.0 mm` (structural `>= 1.5 mm`); SLA `>= 1.2 mm`; uniform wall via `ShellFeature` prevents warp.
- **Moving clearances:** SLS/MJF `0.25–0.35 mm`; SLA `0.15–0.25 mm`; include `>= Ø4 mm` powder/resin drain holes on hollow cavities.
- **Threads:** Use heat-set or pressed inserts in SLA (brittle under thread hoop stress).

---

## 5. Sheet Metal & Laser / Waterjet Cut Plate

- **Modeling:** Always use a Fusion **Sheet Metal** component + Sheet Metal Rule (`t`, `R_bend`, `K-factor`) and verify **Flat Pattern** export.
- **Inside bend radius:** `>= 1.0× t` (steel), `>= 1.5× t` (6061 Al; prefer 5052 for tight bends); keep one radius per part.
- **Distances:** Hole/slot to edge `>= 1.5× t` (`>= 2× t` loaded); hole to bend line `>= 2× t + R_bend`; min flange `>= 4× t`; bend relief width `>= t`, depth `>= t + R_bend`.
- **Hardware & kerf:** Laser kerf `0.1–0.3 mm`; tab-and-slot `slot = tab + 0.1–0.2 mm`; use PEM nuts/studs when sheet `< 2×` thread pitch.

---

## 6. Injection Molding & Die Casting

- **Draft FIRST:** Apply `>= 1–2°` draft (`+1°` per `0.025 mm` texture depth) along the declared Mold Pull Axis **before** Tier-1/2 fillets and `Shell`.
- **Uniform wall & sink prevention:** Nominal wall `1.5–3.0 mm` (`Shell`); internal ribs `<= 0.5–0.6×` nominal wall; boss OD `2.0–2.5×` screw/insert OD; base root fillets `0.25–0.5× t`.
- **Parting line:** Keep parting-line perimeter **sharp (zero Tier-3 chamfer)** for clean mold shutoff without flash traps.

---

## 7. Bearings, 3-2-1 Exact Constraint & Bolted Joint Mechanics

- **Fixed–Floating Bearing Retention (CRITICAL):** On any two-bearing shaft, **NEVER capture both bearings axially in both directions** (thermal expansion and axial tolerance stack-up will brinell and seize the bearings!).
  - **Fixed (locating) bearing:** Captured axially in `±axis` on both inner and outer races.
  - **Floating (non-locating) bearing:** Captured on one race (typically inner on shaft) and free to slide axially on the mating race (outer in housing)—*OR* use an explicitly preloaded O/X angular-contact pair with defined shim/wave-washer preload.
  - Always maintain `>= 0.15–0.20 mm` radial clearance from rubber bearing seals and respect datasheet shoulder diameters.
- **3-2-1 Exact Constraint:** Never double-locate a mating interface (e.g., tight circular spigot + 2 dowels + tight bolts). Declare Primary Plane `A` (3 DOF), Secondary Axis/Spigot `B` (2 DOF), Tertiary Clocking Pin/Flat `C` (1 DOF), and put clearance everywhere else.
- **Shear vs. Bolt Preload:** Threaded screws clamp; they should **not** carry primary shear/torque. Transfer shear via **locating spigots, dowel pins, precision shoulder screws + flanged bushings (double-shear clevis!), or interlocking keys**.
- **Plastic Preload & Creep:** Structural bolted joints clamping thermoplastics need washers or brass/steel **compression limiters** to prevent viscoelastic creep and preload loss.
- **Stocked Lengths & Tool Access:** Pick stocked metric lengths (M3×6, 8, 10, 12, 14, 16, 20, 25, 30, 35…), verify `>= 1.5–2.0 mm` blind-hole tip clearance, straight-line hex-key access, `>= 1.2×` screw-length axial drop-in space, and wrench swing arcs.

---

## 8. Tolerance Stack-Up, Kinematics, Thermal & Cable Packaging

- **1D Axial/Radial Stack-Up:** Write explicit parametric stack-up formulas (e.g., `clevis_gap = t_center + 2*t_flange + clr_axial`)—never hand-typed arithmetic. For `N >= 3` stacked FDM parts (`±0.15 mm` each), include compliance (wave washer/shim/single-part datum) so stack-up neither binds nor rattles.
- **Hybrid Interfaces:** Size every cross-process fit for the **looser** process; datum the assembly on the most accurate (machined/sheet-metal) part.
- **Kinematics & Toggle Guards:** Check transmission angle across full stroke; whenever `μ < 25°`, add a dedicated compliant mechanical hard stop (e.g., `TPU 95A` bumper) that arrests motion safely before dead-center or rigid collision. Verify across **5 poses (`0/25/50/75/100%`)**.
- **Electrical & Thermal Keep-Outs:** Model lightweight `KEEP_OUT_*` bodies for mated connectors (XT30/JST), unplug pull room (`+8–15 mm`), cable bend radii (`>= 5×` cable OD), zip-tie/strain-relief anchors, and hot motor/FET surfaces vs. polymer HDT.
