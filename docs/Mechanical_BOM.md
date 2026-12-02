# Mechanical BOM – 2-DOF BLDC Pan-Tilt, Revision B.2

Status: **prototype.** Rev B.2 printed parts are exported for the first physical prototype
(`Manufacturing/RevB2_Prototype/`). Purchased-part dimensions are still to be confirmed
(`Hardware_Measurement_Checklist.md`). Quantities are per assembly.
* **Masses:**
  * printed parts: FreeCAD volume at PETG 1.27 g/cm³, solid (upper bound);
  * fasteners: modelled geometry (steel 7.9 / brass 8.5 g/cm³);
  * cable accessories: modelled proxies (nylon 1.14, PTFE 2.2, polyimide 1.42, cable 2.5 g/cm³ effective).
* Rev B.1 is frozen in `Baseline_RevB1/Mechanical_BOM.md`, Rev B in `Baseline_RevB/`. Rev B.2 changes are marked
  **(B.2)**; Rev B.1 changes **(B.1)**.
* **(B.2)** The only design changes from Rev B.1 are the five minimum-wall-thickness corrections C1–C5 in A1–A3
  (`Manufacturing/RevB2_Prototype/RevB2_Manufacturing_Revision_Report.md`). Purchased parts are unchanged.

## A. Custom printed parts (PETG, FDM)

| # | Part (FreeCAD body) | Qty | Mass [g] | Min. wall [mm] | Function | Print orientation |
|---|---|---|---|---|---|---|
| A1 | `Base` → `Base_RevB2.stl/.step` | 1 | 40.4 | 1.32 | Pedestal Ø42 × 35, rolling-U cable channel (r 21–33, wall to Z 22), exit slot and 2 tie slits, underside cable groove, 70 × 70 flange (4 × M3 on 60). **(B.1)** Pan stop block Z 35–43 with an R5 root fillet. **(B.2)** C1: 4 notches 2.4 × 1.2 deep join the cover-screw reliefs to the M2.5 seat holes. C3: tie slits start at r 31.5 (clean cut). C4: plug-window outer corners R1.0. | flange down |
| A2 | `PanTiltBracket` → `PanTiltBracket_RevB2.stl/.step` | 1 | 15.3 | 1.20 | L-bracket, tilt stop pads, FFC saddle. **(B.1)** Drop arm r 24–27.5, ending at Z 24; R3 and 2 × R2.5 root fillets. **(B.2)** C2: 4 notches 2.4 × 1.2 deep in the upright (motor side). | on its side, +X side on the bed |
| A3 | `CameraAdapter` → `CameraAdapter_RevB2.stl/.step` | 1 | 5.9 | 1.30 | Flange on the tilt rotor, back plate with 4 × M2 slots (±1.5), trim boss. **(B.1)** 4 × R1.5 dog root fillets; CamSideGap 4.0. **(B.2)** C5: centre hole Ø6.5 through the flange only, so the back-plate face is flat (no groove). | flange down |
| A4 | Bumper pads (optional) | 2 | < 0.1 | – | 1 mm TPU 95A on the tilt stop pads. They add little (Verification §4.3). | – |

## B. Purchased components (unchanged from Rev B.1)

| # | Item | Qty | Specification | Used at | Notes |
|---|---|---|---|---|---|
| B1 | BLDC gimbal motor | 2 | iPower GM2804 with encoder, 51 g | pan, tilt | dimensions to confirm: checklist A1–A12 |
| B2 | Camera | 1 | Raspberry Pi Camera Module 3, standard | tilt stage | weigh it; 4 g placeholder |
| B3 | Screw | 4 | M2.5 × 6 ISO 7380, hex 1.5 | pan motor → base deck (from below) | stator thread depth unknown (A2). **(B.2)** Tighten ≤ 0.1 N·m. |
| B4 | Screw | 4 | M2.5 × 6 ISO 7380, head ≤ 1.3 mm | bracket → pan rotor | 1.7 mm under the tilt motor |
| B5 | Screw | 4 | M2.5 × 6 ISO 7380 | upright → tilt encoder face (from behind) | **(B.2)** Tighten ≤ 0.1 N·m. |
| B6 | Screw | 4 | M2.5 × 6 ISO 7380, head ≤ 1.3 mm | adapter → tilt rotor | |
| B7 | Hex standoff | 4 | M2 × 5 F-F, 4 AF, brass | back plate → camera | AF ≤ 4.5 (C3) |
| B8 | Screw | 4 | M2 × 6 DIN 7985 pan head PH1 | rear, through the slots | |
| B9 | Washer | 4 | M2, ISO 7089 5 × 0.3 | under B8 | thickness 0.3–0.5 (C4) |
| B10 | Screw | 4 | M2 × 3 DIN 7985 pan head, head Ø ≤ 4.5 | camera front | |
| B11 | Trim set (optional) | 0–1 | M3 × 12 ISO 7380 + 0–3 M3 nuts | rear trim boss | not fitted at nominal balance |
| B12 | Screw | 4 | M3, length to suit, + washers | base → surface | reachable at pan 0° / 90° / 180° |
| B13 | Cable tie **(B.1)** | 5 | 2.5 × 1.1 mm (PA66) | 1 bracket tail (through both slots), 2 drop arm (Z 25.75 and Z 52.5), 2 channel wall slits | |
| B14 | PTFE tape | 1 strip | 0.1 mm, 15 × 140 mm | pedestal wall in the channel (full ring); a second strip on the channel floor is recommended | the inner U leg slides on it |
| B15 | Polyimide tape + double-sided adhesive **(B.1)** | 1 + 1 | 0.1 mm, about 4 × 18 mm; thin acrylic transfer tape | FFC on the saddle bar | |
| B16 | Thread-locker | – | low strength (222 class) | all M2.5 motor screws | |
| B17 | Camera FFC **(B.1)** | 1 | 15-way, 1.0 mm pitch, high-flex, thickness ≤ 0.17 mm. Lengths: 65 tilt loop (fixed), about 20 saddle → 45° fold, about 50 drop to the channel, 16 second fold, about 175 in the channel, plus the external run. | camera → Pi | Free length between the connector exit and the saddle edge: **65 ± 5 mm** |
| B18 | Tilt-motor extension leads **(B.1)** | 1 set | 3 phases + up to 5 encoder wires, 28 AWG high-flex silicone (30 AWG preferred for flex life), flat-taped ≤ 8 mm wide; about 165 mm in the channel, plus 40 mm on the arm and plate, plus the external run | spliced to the motor pigtail at the bracket tail | The 24 AWG pigtail must not enter the channel |
| B19 | Pan-motor extension leads **(B.1)** | 1 set | 28 AWG; splice inside the base cavity | out through the underside groove | |
| B20 | Heat-shrink sleeves **(B.1)** | 16 | Ø1.6–2.0 recovered, about 7 mm long | lead splices | stagger the splices |

## C. Not included / to decide after the prototype

* Floating pan stop ring – only needed for more than ±168° pan.
* Slip ring – not suitable for the CSI camera signal.
* Heat-set inserts – optional for the trim boss.
* M2.5 washers under the motor-screw heads (B3, B5) – optional, if the head bearing on PETG (≈ 18 MPa at 200 N
  preload) shows creep on the prototype.

## D. Mass summary (estimated, Rev B.2)

| Group | Mass [g] |
|---|---|
| Printed parts (A1–A3) | 61.7 (solid, upper bound; Rev B.1 61.6) |
| Motors | 102 |
| Camera (placeholder) | 4.0 |
| Fasteners and standoffs | 10.7 |
| Modelled cable accessories (ties, tapes, FFC and lead sections on the pan stage) | 2.0 |
| Cables not modelled (channel and external) | ≈ 2 |
| **Total** | **≈ 182 g** |
| Pan payload (above the pan rotor, incl. tilt motor and cable accessories) | 86.8 |
| Tilt payload (adapter + camera + hardware, excl. tilt rotor) | 15.7 |
