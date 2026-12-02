# Purchased-Hardware Review Checklist – Pan-Tilt Rev B.2

**Status: open.** The physical motors, camera and fasteners have not been measured yet, so this review (item 8 of the
Rev B final corrections) cannot be closed. Rev B.2 printed parts are exported for the **first physical prototype**
(`Manufacturing/RevB2_Prototype/`); that prototype is the means to check the items below. Rev B.1 version of this
sheet: `Baseline_RevB1/`. This sheet lists:
* every purchased-part dimension the design depends on;
* the value assumed today and its source;
* how to measure it, and the acceptance limit;
* which model parameter to update, and what to re-run.

**The Rev B.2 prototype files are for the first prototype only. No production release until this sheet is complete and
the results are reviewed.**

How to apply a measurement:
1. Enter the value in the `PARAMS` table of a **new revision's** generator (copy of `Generate_PanTilt_RevB2.py`);
   Rev B.2 stays frozen.
2. Rebuild with `AUTO_BALANCE = True` (Rev B.2 runs with the balance frozen at the Rev B.1 values). The stops are
   re-solved automatically.
3. Re-run the listed analyses (`PanTilt_Analysis_RevB2.py` copy) and the wall-thickness check
   (`Analysis/WallThickness_RevB2/`).

Use a calibrated caliper (0.01 mm) and a 0.01 g scale. Measure at least 2 motors.

## A. GM2804 with encoder (×2)

| # | Item | Assumed now | Source | How to measure | Accept if | Parameter → re-run |
|---|---|---|---|---|---|---|
| A1 | Rotor-face thread depth (4 × M2.5) | 2.5 | DWG | depth gauge or pin in each hole | ≥ 2.3 (screw engagement 2.0 + 0.3) | `RotorThreadDepth` → screw table |
| A2 | **Encoder-end (stator) thread depth** | 2.5 | **PLACEHOLDER** | as A1 | ≥ 2.3; if less, use M2.5 × 5 | `StatorThreadDepth`, screw length → screw table, BOM |
| A3 | Thread size / pitch-circle diameter, rotor and stator | M2.5 on Ø19 / Ø20 | DWG | thread gauge; measure across opposite holes | ±0.1 | `RotorPCD`, `StatorPCD` → hole check |
| A4 | Outer diameter (34 or 35) | 35 | SPEC vs DWG | caliper on the rotor bell and the encoder housing | ≤ 35.1 | `MotorD` → collision sweeps |
| A5 | Rotor length, air gap, encoder length | 10.45 / 0.4 / 10 | SCALED / DWG | caliper; turn the rotor and check for axial play | ±0.3 | `RotorL`, `AirGap`, `EncoderL` → sweeps (pad gap to the rotor 1.0) |
| A6 | **Cover-screw head height and diameter; screw radius and angles (B.2)** | ≤ 1.2 / 5.0; r 14.5 on the 45° radials (same as the Ø20 holes) | SCALED | caliper; measure across opposite screws; note the angle to the M2.5 holes | ≤ 1.1 / ≤ 5.4 (relief 1.2 × Ø5.6); r 14.5 ± 0.3; heads inside the Ø5.6 reliefs | `CoverReliefDepth`, `CoverReliefD`, `CoverScrewR` → reliefs + C1/C2 notches, wall-thickness check |
| A7 | **Connector type and orientation** at the encoder end | 3-pin, 270°, axial mating | DWG (ambiguous) | photograph it; identify the header and pitch; note the mating direction | plug and bend fit the 10 × 6.5 × 10 keep-out | `ConnW/Radial/Axial`, `PlugKeep*` → windows, tail tie |
| A8 | Phase lead length, gauge, OD; plug type | 60 mm, 24 AWG, PH3P | SPEC | caliper on the insulation; read the housing marking | — | channel check (`pan_channel_b1`), splice zone |
| A9 | Encoder interface (wire count, gauge, connector) | 5 × ≤ 28 AWG | assumed | datasheet or continuity check | bundle ≤ 8 mm flat-taped | `LeadBundleW`, `LeadOD` → channel check |
| A10 | Motor mass, and the rotor / stator split if a motor can be opened | 51 / ≈ 16–22 g rotor | SPEC / estimate | scale | ±1 g | `MotorMass`, `ROTOR_SCENARIOS` → balance, torque, Simulink export |
| A11 | Rotor inertia, friction, cogging | 4.2–7.3 × 10⁻⁶ kg·m², not known | estimate | run-down or pendulum test; torque-ripple sweep | — | `ROTOR_SCENARIOS` → torque budget, braking, Simulink |
| A12 | Bearing axial / radial play and ratings | unknown | – | dial gauge; vendor | — | stop-impact bearing load (Verification §7.4) |

## B. Raspberry Pi Camera Module 3 (standard)

| # | Item | Assumed now | Source | How to measure | Accept if | Parameter → re-run |
|---|---|---|---|---|---|---|
| B1 | **Mass** (bare board, without the cable) | 4.0 g | **PLACEHOLDER** | scale | — | `CamMass` → `balance()`, sensitivity, Simulink export |
| B2 | PCB thickness | 0.74 (STEP) vs 1.12 (drawing) | STEP / RPI | caliper away from components | — | `CamPCBT` → front-screw engagement |
| B3 | Rear component height (FFC connector) | 2.60 | STEP | caliper | ≤ 3.0 (2.4 mm rear clearance with the 5 mm standoff) | standoff length |
| B4 | Hole positions and diameter | 21 × 12.5, Ø2.2 | RPI + STEP | caliper | ±0.1 | `CamHole*` |
| B5 | FFC thickness, width and stiffener length (camera cable) | 0.15 / 16 / – | **PLACEHOLDER** | caliper or micrometer | 0.10–0.20 | `FFCT` → `ffc_fixed_length()`, channel check |
| B6 | FFC bending stiffness EI | 10 N·mm² (5–20) | estimate | cantilever test: 20 mm free length, 0.1 g tip weight, measure deflection | — | `FFC_EI` → FFC analysis, disturbance torque |

## C. Fasteners, standoffs, washers

| # | Item | Assumed now | How to measure | Accept if | Effect |
|---|---|---|---|---|---|
| C1 | M2.5 × 6 ISO 7380 head height / diameter | 1.3 / 4.7 | caliper | head ≤ 1.3 at the bracket and adapter (1.7 mm to the tilt motor, 1.2 mm to the camera edge); Ø ≥ 4.5 (head bearing on PETG, 11.2 mm²) | sweeps, local hole FEM |
| C2 | M2 × 6 / M2 × 3 pan-head height / diameter | 1.6 / 4.0 | caliper | Ø ≤ 4.5 (camera front) | sweeps, tool access |
| C3 | **Standoff width across flats** and length | 4.0 AF × 5.0 | caliper | AF ≤ 4.5 (1.8 mm rear clearance); L = 5.0 ± 0.1 | `StandoffAF`, `StandoffH` |
| C4 | **Washer thickness** / OD | 0.3 / 5.0 | micrometer | 0.3–0.5; OD ≥ 4.8 (bridges the 2.4 mm slot) | `WasherT` → rear screw engagement |
| C5 | Brass vs nylon standoffs (mass) | brass 0.46 g each | scale | – | balance (4 × 0.4 g) |
| C6 | Cable tie width / thickness | 2.5 / 1.1 | caliper | ≤ 2.5 / ≤ 1.2 (tie slots 2 × 4, slits 1.8) | `TieW`, `TieT` |
| C7 | PTFE tape and polyimide tape thickness | 0.10 / 0.10 | micrometer | ≤ 0.12 | `PTFET`, `TapeT` → channel radii |

## D. After the measurements

1. Build the next revision from Rev B.2 with the measured values.
2. Re-run `verify()` (collision sweeps, FOV, tool access) and the analyses listed above.
3. Update `Mechanical_Parameters.md`, `Verification_Report.md` and `Mechanical_BOM.md`. Change the status of every
   PLACEHOLDER item.
4. On the Rev B.2 prototype: check the fit of the motors, plugs and cables; tap-test the bracket and compare with the
   modal FEM (Verification §5); check the M2.5 head seats for creep after a few days.
5. Only then release production files, after review and approval.
