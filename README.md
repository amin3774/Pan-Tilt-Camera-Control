# Pan-Tilt Camera Control

This is my pan-tilt camera project. The idea is simple: point a camera at a red ball and have the camera
follow it around on its own. A Raspberry Pi looks at the image and finds the ball, an STM32 drives two
gimbal motors, and the camera turns to keep the ball in the middle of the frame.

You can buy ready-made pan-tilt units. I wanted as much freedom as possible in designing the controllers,
though, down to the motor control loops themselves, and a closed off-the-shelf unit doesn't give you that.
So I decided to build the whole thing myself.

Right now the mechanical design is done and the first set of parts is ready to be printed. The control side
is what I'm working on next.

<p align="center">
  <img src="docs/images/pantilt_isometric.png" width="45%" alt="Pan-tilt assembly, home position">
  &nbsp;
  <img src="docs/images/pantilt_pan35_tilt30.png" width="40%" alt="Pan-tilt assembly at pan 35°, tilt 30°">
</p>

## How it's supposed to work

The camera streams to the Raspberry Pi over its ribbon cable. On the Pi I detect the target object (a red
ball to start with, other objects later) and work out how far it is from the image centre. That error goes
to the STM32, which runs the motor control and moves the pan and tilt axes until the ball is centred again.
Each motor has its own encoder, so the STM32 always knows where both axes are.

```mermaid
flowchart LR
    CAM["Raspberry Pi<br/>Camera Module 3"] -- "CSI / FFC" --> PI["Raspberry Pi<br/>object detection"]
    PI -- "target / position error" --> MCU["STM32<br/>motor control"]
    MCU -- "3-phase drive" --> PAN["GM2804 pan motor"]
    MCU -- "3-phase drive" --> TILT["GM2804 tilt motor"]
    PAN -- "encoder angle" --> MCU
    TILT -- "encoder angle" --> MCU
```

## Hardware

| Part | What I'm using | Job | Numbers worth knowing |
|---|---|---|---|
| Camera | Raspberry Pi Camera Module 3 (standard lens) | sees the scene | 12 MP Sony IMX708 with autofocus, 66° × 41° field of view, 25 × 23.9 mm board, FFC to the Pi |
| Motors (2) | iPower GM2804 brushless gimbal motor with encoder | pan and tilt, direct drive, no gearbox | Ø35 × 25 mm including the encoder, 51 g, hollow shaft, 4 × M2.5 holes on Ø19 mm (rotor) and Ø20 mm (stator) |
| Encoders (2) | magnetic absolute encoder built into each motor; iFlight lists it as an AS5048A (14-bit) | rotor angle for each axis | I still have to check the interface and pin-out on the real motor |
| Vision | Raspberry Pi | runs the camera and the object detection | – |
| Motor control | STM32 with a 3-phase BLDC driver | field-oriented control plus the position and speed loops | – |
| Printed parts (3) | Base, PanTiltBracket, CameraAdapter | the structure, end stops and cable guides | PETG, FDM, 100 % infill |

I haven't put the datasheets in the repo. These are the official pages:

* GM2804 with encoder: [iFlight Europe](https://iflight-rc.eu/products/ipower-gm2804-gimbal-motor-w-encoder),
  [iFlight shop](https://shop.iflight.com/ipower-gm2804-gimbal-motor-with-as5048a-encoder-pro288)
* Camera Module 3: [product page](https://www.raspberrypi.com/products/camera-module-3/),
  [documentation](https://www.raspberrypi.com/documentation/accessories/camera.html),
  [mechanical drawing](https://datasheets.raspberrypi.com/camera/camera-module-3-standard-mechanical-drawing.pdf),
  [STEP model and other design files](https://pip.raspberrypi.com/categories/786-raspberry-pi-camera-module-3)

## The mechanical design

<p align="center">
  <img src="docs/images/pantilt_exploded.png" width="45%" alt="Exploded view">
  &nbsp;
  <img src="docs/images/pantilt_side_tilt_stop.png" width="30%" alt="Side view at the tilt end stop">
</p>

I went with direct drive on both axes. The motors sit right on the joints, so there are no gears to add
backlash. The pan and tilt axes cross at one point, 84.5 mm above the base. The camera is balanced on both
axes, which means the motors hardly have to hold anything up against gravity.

* Pan turns ±168° and tilt ±95° before they hit the mechanical stops. In software I plan to limit them to
  ±155° and ±85°.
* The cables took more thought than I expected. The camera ribbon has a fixed loop across the tilt joint.
  Across the pan joint, the ribbon and the tilt-motor wires roll in a U-shaped channel inside the base.
* The base is 70 × 70 mm with four M3 holes on a 60 mm square. The whole thing weighs about 182 g, and about
  62 g of that is printed PETG.
* The printed parts have no wall thinner than 1.2 mm. How to print them is in
  [manufacturing/Printing_Instructions.md](manufacturing/Printing_Instructions.md).

I designed the 3D model in [FreeCAD](https://www.freecad.org/) 1.1 together with Claude (Anthropic). Claude
worked directly in my running FreeCAD session through the
[FreeCAD MCP Server](https://github.com/theosib/FreeCAD-MCP-Server). The model is fully parametric: a Python
script builds the whole assembly from one parameter spreadsheet. That made changes easy, and it meant we could
check the design properly inside FreeCAD:
* collisions over the whole range of motion;
* the camera's field of view;
* whether a screwdriver can reach every screw;
* FEM with CalculiX;
* how far the cables bend.

## What's in the repo

```
cad/
  PanTilt_Assembly_RevB2.FCStd     FreeCAD assembly (motors, camera, printed parts, screws, cables)
  Generate_PanTilt_RevB2.py        script that builds the assembly from the parameters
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
  Hardware_Measurement_Checklist.md  purchased-part dimensions I still need to measure
  images/                          the pictures in this README
```

The files in `docs/` are my engineering notes from the design work. They mention a few internal work folders
(raw analysis results, FEM runs) that I didn't upload.

To open the model, load `cad/PanTilt_Assembly_RevB2.FCStd` in FreeCAD 1.1. If you want to rebuild it from the
script, download the Camera Module 3 STEP file (link above), save it as
`cad/Camera_module_3_std_model_simple.stp` and run `Generate_PanTilt_RevB2.py` as a macro in the FreeCAD GUI.

## Where it stands

The mechanics are finished and the parts are exported for the first prototype print. Some of the
purchased-part dimensions still come from drawings and datasheets rather than from my own measurements:
motor details, the camera's weight and the cable thickness. I'll measure them once everything is on my desk.
The [checklist](docs/Hardware_Measurement_Checklist.md) keeps track of them.

## What's next

1. **A Simulink / Simscape model of the system.** The pan and tilt bodies, inertias, joint limits, end-stop
   stiffness and cable torques are all in
   [`simulink/PanTilt_Params_RevB2.m`](simulink/PanTilt_Params_RevB2.m). That's my starting point. On top of
   that I need models for the motors, the driver, the encoders and the camera and vision delay.
2. **The controllers:**
   * current (FOC), speed and position loops on the STM32;
   * an outer visual-servo loop that turns the ball's pixel error into pan and tilt commands;
   * a speed limit near the end stops so the axes never crash into them.
3. **Measurements on the real hardware:** rotor inertia, friction, cogging, and a tap test to find the
   bracket's resonance.
4. **The vision side on the Raspberry Pi:** detecting the red ball, and the link to the STM32.
5. **Putting it all together** and seeing how well it actually follows the ball.
