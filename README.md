# Pan-Tilt Camera Control

A 2-axis (pan / tilt) camera mount driven by two brushless gimbal motors, built to **track an object
with a camera**. A Raspberry Pi detects a predefined object, for example a red ball, in the camera image.
An STM32 microcontroller drives the two motors so that the camera follows the object's movement.

<p align="center">
  <img src="docs/images/pantilt_isometric.png" width="45%" alt="Pan-tilt assembly, home position">
  &nbsp;
  <img src="docs/images/pantilt_pan35_tilt30.png" width="40%" alt="Pan-tilt assembly at pan 35°, tilt 30°">
</p>

## Project goal

1. Design a compact pan-tilt mechanism, 3D-printable, that carries a Raspberry Pi camera on two direct-drive
   gimbal motors.
2. Process the camera image on a Raspberry Pi and recognise a defined object (first target: a red ball).
3. Close the loop: send the object's position error from the Pi to an STM32, which controls the pan and tilt
   motors so that the object stays in the centre of the image.

```mermaid
flowchart LR
    CAM["Raspberry Pi<br/>Camera Module 3"] -- "CSI / FFC" --> PI["Raspberry Pi<br/>image processing<br/>(object detection)"]
    PI -- "target / position error" --> MCU["STM32<br/>motor control"]
    MCU -- "3-phase drive" --> PAN["GM2804 pan motor"]
    MCU -- "3-phase drive" --> TILT["GM2804 tilt motor"]
    PAN -- "encoder angle" --> MCU
    TILT -- "encoder angle" --> MCU
```

## Hardware

| Component | Model | Role | Key data |
|---|---|---|---|
| Camera | **Raspberry Pi Camera Module 3** (standard lens) | image acquisition | 12 MP Sony IMX708, autofocus, field of view 66° × 41°, PCB 25 × 23.9 mm, connected to the Pi by FFC |
| Motors (×2) | **iPower GM2804 brushless gimbal motor with encoder** | pan axis and tilt axis, direct drive (no gearbox) | outer Ø35 mm, length 25 mm incl. encoder, 51 g, hollow shaft, 4 × M2.5 mounting holes on Ø19 mm (rotor) and Ø20 mm (stator) |
| Encoders (×2) | magnetic absolute encoder in the motor's encoder housing; iFlight lists it as the **AS5048A** (14-bit) | rotor angle feedback for each axis | interface and pin-out to be confirmed on the hardware |
| Image processing | **Raspberry Pi** | camera interface (CSI), object detection | – |
| Motor control | **STM32** microcontroller with a 3-phase BLDC driver stage | motor commutation (FOC) and position / speed control | – |
| Printed parts (×3) | Base, PanTiltBracket, CameraAdapter | structure, end stops, cable guidance | PETG, FDM, 100 % infill |

Official hardware references (not included in this repository):

* GM2804 with encoder: [iFlight Europe product page](https://iflight-rc.eu/products/ipower-gm2804-gimbal-motor-w-encoder)
  · [iFlight shop](https://shop.iflight.com/ipower-gm2804-gimbal-motor-with-as5048a-encoder-pro288)
* Camera Module 3: [product page](https://www.raspberrypi.com/products/camera-module-3/)
  · [documentation](https://www.raspberrypi.com/documentation/accessories/camera.html)
  · [mechanical drawing](https://datasheets.raspberrypi.com/camera/camera-module-3-standard-mechanical-drawing.pdf)
  · [STEP model and design files (Product Information Portal)](https://pip.raspberrypi.com/categories/786-raspberry-pi-camera-module-3)

## Mechanical design

<p align="center">
  <img src="docs/images/pantilt_exploded.png" width="45%" alt="Exploded view">
  &nbsp;
  <img src="docs/images/pantilt_side_tilt_stop.png" width="30%" alt="Side view at the tilt end stop">
</p>

* **Direct drive on both axes.** The pan and tilt axes intersect in one point, 84.5 mm above the mounting face.
  The camera is balanced on both axes, so gravity barely loads the motors.
* **Range:** pan ±168°, tilt ±95° (mechanical end stops). Planned software limits: ±155° / ±85°.
* **Cabling:** the camera FFC runs in a defined free loop across the tilt joint. Across the pan joint, the FFC
  and the tilt-motor leads roll in a U-shaped cable channel in the base.
* **Size and mass:** 70 × 70 mm base with 4 × M3 mounting holes on a 60 mm square. About 182 g in total; the
  three printed parts weigh about 62 g.
* **Printed parts:** minimum wall thickness ≥ 1.2 mm. Print settings and orientation are in
  [manufacturing/Printing_Instructions.md](manufacturing/Printing_Instructions.md).

The 3D model was designed in **[FreeCAD](https://www.freecad.org/) 1.1** together with **Claude** (Anthropic),
which worked directly in a live FreeCAD session through the
[FreeCAD MCP Server](https://github.com/theosib/FreeCAD-MCP-Server). The model is fully parametric: a Python
generator builds the whole assembly from one parameter spreadsheet. The design was also checked in FreeCAD:
* collision sweeps over the full motion range;
* camera field of view;
* tool access;
* FEM (CalculiX);
* cable bending.

## Repository contents

```
cad/
  PanTilt_Assembly_RevB2.FCStd     FreeCAD assembly (motors, camera, printed parts, hardware, cables)
  Generate_PanTilt_RevB2.py        parametric generator of the assembly
  PanTilt_Analysis_RevB2.py        analyses (FEM, cables, braking, Simulink parameter export)
manufacturing/
  *_RevB2.stl / *_RevB2.step       the three printed parts (mm, 1:1)
  Printing_Instructions.md         print settings, orientation, post-processing (EN / DE)
simulink/
  PanTilt_Params_RevB2.m / .json   mechanical parameters in SI units for Simulink / Simscape
docs/
  Mechanical_Parameters.md         dimensions, masses, inertias, design parameters
  Mechanical_BOM.md                bill of materials
  Verification_Report.md           verification results
  Hardware_Measurement_Checklist.md  purchased-part dimensions still to be measured
  images/                          renders used in this README
```

The documents in `docs/` are the engineering records of the design. They refer to some internal work folders
(raw analysis results, FEM runs) that are not part of this repository.

**Opening the model:** open `cad/PanTilt_Assembly_RevB2.FCStd` in FreeCAD 1.1. To regenerate it from the
script, download the Camera Module 3 STEP model (link above), save it as
`cad/Camera_module_3_std_model_simple.stp` and run `Generate_PanTilt_RevB2.py` as a macro in the FreeCAD GUI.

## Status

* Mechanical design complete; the printed parts are exported for the first physical prototype.
* Several purchased-part dimensions (motor details, camera mass, cable data) are still taken from drawings and
  datasheets. They will be measured on the real hardware
  ([checklist](docs/Hardware_Measurement_Checklist.md)).

## Next steps

1. **Simulink / Simscape model of the system:** pan and tilt bodies, inertias, joint limits, end-stop stiffness and
   cable disturbance torques, starting from [`simulink/PanTilt_Params_RevB2.m`](simulink/PanTilt_Params_RevB2.m).
   Add motor, driver, encoder and camera / image-processing delay models.
2. **Controller design:**
   * current / FOC loop and position / speed loops on the STM32;
   * a visual-servo outer loop that turns the object's pixel error into pan / tilt commands;
   * speed limits near the end stops.
3. **Identification on the hardware:** rotor inertia, friction and cogging, structural resonance (tap test).
4. **Image processing on the Raspberry Pi:** object detection (red ball), and communication with the STM32.
5. **Integration and tests** of the complete tracking system.
