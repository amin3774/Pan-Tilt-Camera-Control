# PanTilt Rev B.2 – Printing Instructions / Druckanleitung

> **PROTOTYPE MANUFACTURING FILES – REV B.2 – FOR THE FIRST PHYSICAL PROTOTYPE ONLY.**
> **PROTOTYPEN-FERTIGUNGSDATEIEN – REV B.2 – NUR FÜR DEN ERSTEN PHYSISCHEN PROTOTYP.**
>
> These parts check fit and function. Several purchased-part dimensions are still assumptions (section 6), so the
> geometry may change after the prototype has been measured.
>
> Rev B.2 replaces Rev B.1. PCBWay rejected the Rev B.1 files for walls below 0.8 mm; those are corrected here.
> **Minimum wall thickness of all three parts: ≥ 1.2 mm** (section 1).

---

## English

### 1. Files (one of each)

| File | Part | Size X × Y × Z [mm] | Volume [cm³] | Mass, PETG 100 % [g] | Min. wall [mm] |
|---|---|---|---|---|---|
| `Base_RevB2.stl` / `.step` | Base (stationary pedestal, cable channel, flange) | 70.0 × 70.0 × 43.0 | 31.84 | 40.4 (≈ 38.4–40.4 printed) | 1.32 |
| `PanTiltBracket_RevB2.stl` / `.step` | Pan-tilt bracket (L-bracket, drop arm, stop pads, FFC saddle) | 43.8 × 67.0 × 79.0 | 12.05 | 15.3 (≈ 14.5–15.3) | 1.20 |
| `CameraAdapter_RevB2.stl` / `.step` | Camera adapter (flange, back plate, stop dogs) | 27.0 × 33.5 × 30.3 | 4.66 | 5.9 (≈ 5.6–5.9) | 1.30 |

* **Units:** millimetres, 1:1. Do not scale.
* **Frame:** each file uses its CAD frame. Place it on the bed as described in section 3.
* **Source:** `PanTilt_Assembly_RevB2.FCStd`, exported read-only. Script: `export_prototype_files.py`. Results:
  `export_report.json`.
* **Mesh:** max. linear deviation 0.05 mm, angular deviation 5°, binary STL. The STL header and the STEP description
  carry the text "PROTOTYPE - PanTilt Rev B.2".
* **Checks passed** for all three parts:
  * watertight (0 open edges), manifold (0 non-manifold edges or vertices);
  * exactly 1 connected solid, consistent outward normals, no self-intersections;
  * STL volume within 0.02 % of the CAD body; bounding box within 0.0002 mm;
  * STEP re-imports as 1 valid solid, in mm, with identical volume and bounding box.
* **Wall thickness:** re-analysed on the Rev B.2 CAD (`Analysis/WallThickness_RevB2/`). Nothing is thinner than
  1.2 mm, apart from legitimate edges: convex edges and the 0.06 mm micro step described in the revision report.
* **Changes from Rev B.1** (only these): see `RevB2_Manufacturing_Revision_Report.md`.
  * Base: 4 notches joining the cover-screw reliefs to the M2.5 holes; tie slits cut cleanly through the wall;
    plug-window outer corners rounded R1.0.
  * Bracket: 4 notches in the upright.
  * Adapter: centre hole through the flange only, so the back-plate face is flat.

### 2. Print settings

| Setting | Value |
|---|---|
| Material / process | PETG, FDM, dried filament |
| Nozzle / layer height | 0.4 mm / 0.2 mm |
| Walls | 4–5 (5 preferred) |
| Top / bottom layers | ≥ 5 / ≥ 5 |
| Infill | 100 % (rectilinear / aligned) |
| Temperatures | nozzle 235–245 °C, bed 75–85 °C (follow the filament data sheet) |
| Part cooling | 30–50 %; lower cooling improves layer adhesion |
| Elephant-foot compensation | 0.1–0.2 mm (base flange) |
| Shrinkage compensation | none (expect 0.3–0.5 % shrinkage; the fit is checked after printing) |
| Quantity | 1 × each part |

### 3. Orientation and supports

Same as Rev B.1. The corrections do not change the overhang analysis: Base 1 078 mm², Bracket 727 mm²,
Adapter 125 mm² in the orientations below (`export_report.json`).

| Part | Orientation | Supports | Reason |
|---|---|---|---|
| **Base** | **Flange down** (mounting face on the bed). Height 43 mm. | Tree supports **inside the cavity only**, under the 4 mm motor deck; remove through the open bottom. No supports in the underside groove (10 mm bridge) or under the stop block (the R5 fillet is self-supporting). | Lowest overhang and largest bed contact (3 537 mm²). Motor torque loads stay in the layer plane. |
| **PanTiltBracket** | **On its side: the +X side (the side opposite the drop arm) on the bed.** The drop arm is on top. Height 43.8 mm. | Tree supports under the drop arm, the FFC saddle and the stop pads; support interface layer. Brim 5 mm (narrow contact edges, 262 mm²). | Lowest overhang and height. All main stresses lie in the layer plane (L-joint, drop arm, stop pads). |
| **CameraAdapter** | **Flange down** (motor-side face of the flange on the bed). The back plate stands vertically. Height 33.5 mm. | Small support under the Ø7 trim boss only (optional). | Lowest overhang. The stop dogs print flat (strongest direction for stop impacts). |

### 4. Post-processing and assembly notes

* Remove the supports. Remove stringing from the cable channel, the tie slots and the wall slits.
* **Drill or ream** the holes printed at nominal size:
  * M2.5 clearance holes Ø2.8 (motor screws, 16 holes). Eight of them are joined to a relief by a 2.4 mm notch on the
    motor side; this is intended. Drill from the screw-head side.
  * M3 clearance holes Ø3.4 (base mounting, 4 holes);
  * camera slots 2.4 mm wide (file lightly);
  * trim-boss pilot Ø2.5.
* Break sharp edges by about 0.3 mm. Do not sand the motor seat faces.
* **M2.5 motor screws:** tighten to **≤ 0.1 N·m** (firm by hand with a precision hex driver), with low-strength
  thread-locker. About 200 N of preload already gives about 18 MPa under the Ø4.7 button head in PETG.

### 5. Check after printing (record the values)

| Check | Nominal |
|---|---|
| Overall dimensions | table in section 1, ±0.3 mm |
| Motor hole patterns | Ø20 (encoder end, 45° positions); Ø19 (rotor face, 0° positions) |
| Relief notches (base deck top, bracket upright motor face) | 4 + 4, 2.4 wide × 1.2 deep, between each Ø2.8 hole and its Ø5.6 relief |
| Plug windows (base deck, bracket upright) | 12 × 8.5 mm (base: outer corners R1.0); plug must pass |
| Pedestal OD / channel bore | Ø42 / Ø66 |
| Tie slots (bracket tail) / wall slits | 2 × 4 mm / 1.8 mm, slits open through the full wall; a 2.5 × 1.1 tie must pass |
| Adapter back-plate front face | flat (no groove) |
| Gap tilt-stop pads → tilt rotor face (assembled) | 1.0 mm |
| Free rotation | pan to ±168°, tilt to ±95° by hand, without the cables first |

### 6. Outstanding hardware assumptions (not yet confirmed)

The prototype is used to check these. Details: `Hardware_Measurement_Checklist.md`.

* **GM2804 motor:**
  * outer diameter 35 mm (drawing text says 34);
  * rotor length 10.45 mm (scaled);
  * encoder-end thread depth (2.5 mm assumed);
  * **cover-screw radius (14.5 mm) and angles (45° radials, the same as the M2.5 holes), head Ø (5.0 mm) and height
    (≤ 1.2 mm).** These are scaled from the drawing. The relief pockets and the Rev B.2 notches are based on them.
  * connector type and mating direction (10 × 6.5 × 10 mm plug keep-out assumed);
  * lead gauge and length (24 AWG, 60 mm);
  * encoder wire count;
  * bearing ratings, rotor inertia.
* **Camera Module 3:**
  * mass (4 g placeholder; balance slots ±1.5 mm);
  * PCB thickness (0.74 vs 1.12 mm);
  * rear component height (2.6 mm).
* **Purchased parts:**
  * standoff across-flats (4 mm) and length (5 mm);
  * washer thickness (0.3 mm);
  * screw-head sizes (M2.5 ISO 7380 head Ø4.7 × 1.3 mm; M2 pan head Ø ≤ 4.5 mm).
* **Cables:**
  * camera FFC thickness (≤ 0.17 mm required) and stiffness;
  * extension lead OD (28 AWG high-flex, 1.0 mm);
  * cable tie 2.5 × 1.1 mm;
  * PTFE / polyimide tape 0.1 mm.
* **PETG:** strength and stiffness of the actual print (E 1 800 MPa, 20 MPa interlayer assumed).

---

## Deutsch

### 1. Dateien (je 1 Stück)

| Datei | Bauteil | Abmessungen X × Y × Z [mm] | Volumen [cm³] | Masse, PETG 100 % [g] | Min. Wandstärke [mm] |
|---|---|---|---|---|---|
| `Base_RevB2.stl` / `.step` | Sockel (feststehend, Kabelkanal, Flansch) | 70,0 × 70,0 × 43,0 | 31,84 | 40,4 (gedruckt ≈ 38,4–40,4) | 1,32 |
| `PanTiltBracket_RevB2.stl` / `.step` | Pan-Tilt-Halter (L-Winkel, Mitnehmerarm, Anschlagklötze, FFC-Sattel) | 43,8 × 67,0 × 79,0 | 12,05 | 15,3 (≈ 14,5–15,3) | 1,20 |
| `CameraAdapter_RevB2.stl` / `.step` | Kamera-Adapter (Flansch, Rückplatte, Anschlagnocken) | 27,0 × 33,5 × 30,3 | 4,66 | 5,9 (≈ 5,6–5,9) | 1,30 |

* **Einheiten:** Millimeter, Maßstab 1:1. Nicht skalieren.
* **Koordinaten:** CAD-Koordinatensystem des jeweiligen Bauteils. Ausrichtung auf dem Druckbett siehe Abschnitt 3.
* **Quelle:** `PanTilt_Assembly_RevB2.FCStd` (nur gelesen). Skript: `export_prototype_files.py`. Ergebnisse:
  `export_report.json`.
* **Netz:** max. lineare Abweichung 0,05 mm, Winkelabweichung 5°, binäres STL. STL-Header und STEP-Beschreibung
  enthalten „PROTOTYPE - PanTilt Rev B.2".
* **Prüfungen bestanden** (alle drei Teile):
  * wasserdicht, mannigfaltig;
  * genau 1 zusammenhängender Körper, Normalen konsistent nach außen, keine Selbstdurchdringungen;
  * STL-Volumen ≤ 0,02 % Abweichung zum CAD; Bounding-Box ≤ 0,0002 mm;
  * STEP lässt sich als 1 gültiger Körper in mm wieder einlesen.
* **Wandstärke:** am Rev-B.2-CAD neu analysiert (`Analysis/WallThickness_RevB2/`). Keine Wand ist dünner als
  1,2 mm, ausgenommen echte Kanten (konvexe Kanten und die im Revisionsbericht beschriebene 0,06-mm-Mikrostufe).
* **Änderungen gegenüber Rev B.1** (nur diese): siehe `RevB2_Manufacturing_Revision_Report.md`.
  * Sockel: 4 Verbindungsnuten zwischen den Freistichen der Deckelschrauben und den M2,5-Bohrungen;
    Kabelbinderschlitze sauber durch die Wand geschnitten; äußere Ecken des Steckerfensters mit R1,0 verrundet.
  * Halter: 4 Nuten im Steg.
  * Adapter: Mittelbohrung nur durch den Flansch, die Rückplattenfläche ist eben.

### 2. Druckeinstellungen

| Parameter | Wert |
|---|---|
| Material / Verfahren | PETG, FDM, getrocknetes Filament |
| Düse / Schichthöhe | 0,4 mm / 0,2 mm |
| Wände (Perimeter) | 4–5 (bevorzugt 5) |
| Decke / Boden | ≥ 5 / ≥ 5 Schichten |
| Füllung | 100 % (rechtlinig / ausgerichtet) |
| Temperaturen | Düse 235–245 °C, Bett 75–85 °C (Datenblatt beachten) |
| Bauteilkühlung | 30–50 %; weniger Kühlung verbessert die Lagenhaftung |
| Elefantenfuß-Kompensation | 0,1–0,2 mm (Sockelflansch) |
| Schwindungskompensation | keine (0,3–0,5 % erwartet; Passung wird nach dem Druck geprüft) |
| Stückzahl | je Bauteil 1 Stück |

### 3. Ausrichtung und Stützstrukturen

Wie bei Rev B.1. Die Korrekturen ändern die Überhanganalyse nicht: Sockel 1 078 mm², Halter 727 mm²,
Adapter 125 mm² in den unten genannten Lagen.

| Bauteil | Ausrichtung | Stützen | Begründung |
|---|---|---|---|
| **Sockel** | **Flansch nach unten** (Montagefläche auf dem Bett). Höhe 43 mm. | Baumstützen **nur im Hohlraum** unter dem 4-mm-Motordeck; Entfernung durch die offene Unterseite. Keine Stützen in der Kabelnut und unter dem Anschlagklotz (R5-Verrundung trägt sich selbst). | Geringster Überhang, größte Auflagefläche (3 537 mm²). Motormoment wirkt in der Schichtebene. |
| **PanTiltBracket** | **Seitlich: die +X-Seite (gegenüber dem Mitnehmerarm) auf dem Bett;** Mitnehmerarm oben. Höhe 43,8 mm. | Baumstützen unter Mitnehmerarm, FFC-Sattel und Anschlagklötzen; Stützen-Interface. 5-mm-Brim (schmale Auflagekanten, 262 mm²). | Geringster Überhang und geringste Höhe. Alle Hauptspannungen liegen in der Schichtebene. |
| **CameraAdapter** | **Flansch nach unten** (motorseitige Flanschfläche auf dem Bett); Rückplatte senkrecht. Höhe 33,5 mm. | Nur eine kleine Stütze unter dem Ø7-Trimmzapfen (optional). | Geringster Überhang. Die Anschlagnocken liegen flach (günstigste Richtung für Anschlagstöße). |

### 4. Nachbearbeitung und Montagehinweise

* Stützen entfernen; Fäden aus Kabelkanal, Kabelbinderschlitzen und Wandschlitzen entfernen.
* Nominal gedruckte Bohrungen **aufbohren bzw. reiben:**
  * M2,5-Durchgangslöcher Ø2,8 (Motorschrauben, 16 Löcher). Acht davon sind motorseitig über eine 2,4-mm-Nut mit
    einem Freistich verbunden; das ist beabsichtigt. Von der Schraubenkopfseite bohren.
  * M3-Durchgangslöcher Ø3,4 (Sockelbefestigung, 4 Löcher);
  * Kamera-Langlöcher 2,4 mm (leicht nachfeilen);
  * Vorbohrung Trimmzapfen Ø2,5.
* Scharfe Kanten ca. 0,3 mm brechen. Motorauflageflächen nicht schleifen.
* **M2,5-Motorschrauben:** mit **≤ 0,1 N·m** anziehen (handfest mit Präzisions-Innensechskantschlüssel), mit
  niedrigfester Schraubensicherung (Klasse 222). Bereits etwa 200 N Vorspannung ergeben ca. 18 MPa unter dem
  Ø4,7-Linsenkopf in PETG.

### 5. Prüfung nach dem Druck (Werte protokollieren)

| Prüfung | Sollwert |
|---|---|
| Außenmaße | Tabelle Abschnitt 1, ±0,3 mm |
| Motor-Lochbilder | Ø20 (Encoderseite, 45°-Lagen); Ø19 (Rotorseite, 0°-Lagen) |
| Freistich-Nuten (Sockeldeck oben, Halter-Steg motorseitig) | 4 + 4, 2,4 breit × 1,2 tief, zwischen jeder Ø2,8-Bohrung und ihrem Ø5,6-Freistich |
| Steckerfenster (Sockeldeck, Halter-Steg) | 12 × 8,5 mm (Sockel: äußere Ecken R1,0); Stecker muss durchpassen |
| Sockel-Außendurchmesser / Kanalbohrung | Ø42 / Ø66 |
| Kabelbinderschlitze (Halter-Ende) / Wandschlitze | 2 × 4 mm / 1,8 mm, Wandschlitze durchgehend offen; Kabelbinder 2,5 × 1,1 muss durchpassen |
| Vorderseite der Adapter-Rückplatte | eben (keine Nut) |
| Spalt Tilt-Anschlagklötze → Tilt-Rotorfläche (montiert) | 1,0 mm |
| Freigängigkeit | von Hand Pan bis ±168°, Tilt bis ±95°, zunächst ohne Kabel |

### 6. Offene Annahmen zu Zukaufteilen (noch nicht bestätigt)

Der Prototyp dient zur Überprüfung dieser Werte. Details: `Hardware_Measurement_Checklist.md`.

* **GM2804-Motor:**
  * Außendurchmesser 35 mm (Zeichnungstext 34);
  * Rotorlänge 10,45 mm (abgegriffen);
  * Gewindetiefe Encoderseite (2,5 mm angenommen);
  * **Radius der Deckelschrauben (14,5 mm) und ihre Winkellage (45°, wie die M2,5-Bohrungen), Kopf-Ø (5,0 mm) und
    Kopfhöhe (≤ 1,2 mm).** Diese Werte sind aus der Zeichnung abgegriffen. Freistiche und Rev-B.2-Nuten beruhen darauf.
  * Steckertyp und Steckrichtung (Freiraum 10 × 6,5 × 10 mm angenommen);
  * Litzenquerschnitt und -länge (24 AWG, 60 mm);
  * Anzahl der Encoderadern;
  * Lagerdaten, Rotorträgheit.
* **Kameramodul 3:**
  * Masse (Platzhalter 4 g; Ausgleichs-Langlöcher ±1,5 mm);
  * Leiterplattendicke (0,74 vs. 1,12 mm);
  * Bauteilhöhe Rückseite (2,6 mm).
* **Zukaufteile:**
  * Abstandsbolzen Schlüsselweite (4 mm) und Länge (5 mm);
  * Scheibendicke (0,3 mm);
  * Schraubenkopfmaße (M2,5 ISO 7380 Kopf Ø4,7 × 1,3 mm; M2 Linsenkopf Ø ≤ 4,5 mm).
* **Kabel:**
  * Dicke des Kamera-FFC (≤ 0,17 mm erforderlich) und Steifigkeit;
  * Außendurchmesser der Verlängerungslitzen (28 AWG hochflexibel, 1,0 mm);
  * Kabelbinder 2,5 × 1,1 mm;
  * PTFE- / Polyimidband 0,1 mm.
* **PETG:** Festigkeit und Steifigkeit des tatsächlichen Drucks (angenommen E 1 800 MPa, 20 MPa zwischen den
  Schichten).
