# -*- coding: utf-8 -*-
"""
Generate_PanTilt_RevB2.py   (design revision B.2)
=================================================
Parametric generator for a 2-DOF direct-drive BLDC pan-tilt camera mechanism.
Revision B.2 = Revision B.1 (frozen: Generate_PanTilt.py / PanTilt_Assembly_RevB1.FCStd,
copy in Baseline_RevB1/) plus the five approved minimum-wall-thickness corrections
(Analysis/WallThickness_RevB1/WallThickness_Report_RevB1.md), nothing else:
  * C1 Base: cover-screw reliefs joined to the motor-seat M2.5 holes (notch ReliefNotchW x CoverReliefDepth);
  * C2 PanTiltBracket: the same notches in the upright (tilt-stator holes);
  * C3 Base: channel-wall tie slits start TieSlitInset (1.5) inside the wall (was 0.5) - no remnant sliver;
  * C4 Base: plug window outer corners rounded ConnWinCornerR (1.0);
  * C5 CameraAdapter: centre / rotor holes pocketed through the flange only (was through all -> groove).
  Balance values are frozen at the Rev B.1 result (TiltEncY, CamTopZ, TrimFitted, TrimNuts) and
  AUTO_BALANCE defaults to False, so that no interface dimension moves; the balance residual is verified.
Revision B.1 = Revision B (frozen: Generate_PanTilt_RevB.py / PanTilt_Assembly_RevB.FCStd)
plus targeted corrections:
  * root fillets on the drop arm, the pan stop block and the tilt stop dogs;
  * cable route fixed in 3-D: FFC band clear of the saddle post (CamSideGap 2.5 -> 4.0),
    FFC drop sheet outside the stop block (r 28 at 110 deg), tilt leads on the drop arm's
    outer face, arm moved out 1.5 mm and ended above the channel (tie clearance);
  * modelled cable accessories (CB_*): ties, PTFE tape, FFC transfer/drop, lead bundle,
    lead splice keep-out - included in mass properties and collision checks.
Rev A: Generate_PanTilt_RevA.py / PanTilt_Assembly.FCStd (unchanged).

  * 2 x iPower GM2804 gimbal motor WITH ENCODER  (drawing "GM2804 Encoder.pdf",
    spec "GM2804 Encoder EN.pdf")
  * Raspberry Pi Camera Module 3 Standard        (official simplified STEP model,
    drawing RP-008153-DS-1)

Usage (inside FreeCAD 1.x, GUI recommended for colours / views):
    path = r"C:/.../PanTilt/Generate_PanTilt.py"
    exec(open(path, encoding="utf-8").read(), {"__file__": path, "__name__": "__main__"})
or open it as a macro and run it.

Optional globals that can be injected before exec():
    RUN_BUILD (default True), RUN_VERIFY (True), RUN_VIEWS (True), SAVE (True),
    AUTO_BALANCE (True), RESULTS_JSON (None -> no json written)

Conventions
-----------
  * Units: mm, deg, g.  Everything driven from the spreadsheet "Params".
  * World frame: origin on the pan axis at the bottom (mounting) face of the base,
    +Z up.  At PanAngle = TiltAngle = 0 the camera looks along +X, the tilt axis
    is parallel to Y.
  * PanAngle  > 0 : counter-clockwise seen from above (about +Z).
  * TiltAngle > 0 : camera nose up (rotation about -Y).
  * Hierarchy:
        PanTiltAssembly (App::Part)
          Base, PanMotor_Stationary{EncoderHousing, Stator, PlugKeepout}, PanAxis
          PanStage (rotates PanAngle about Z)
             PanMotor_Rotor, PanTiltBracket,
             TiltMotor_Stationary{EncoderHousing, Stator, PlugKeepout}, TiltAxis
             TiltStage (rotates TiltAngle about the tilt axis)
                TiltMotor_Rotor, CameraAdapter, HW_* (screws, washers, standoffs,
                trim weight), Camera, Camera_Envelope (hidden), Camera_FOV (hidden)
        stationary fasteners HW_PanStatorScrew* live in PanTiltAssembly.

This is a PROTOTYPE model.  Several motor dimensions are scaled from the drawing
or are placeholders - see Mechanical_Parameters.md.  Do not treat as
manufacturing-ready.
"""
import os
import re
import math
import json
import time

import FreeCAD as App
import Part
import Sketcher

V = App.Vector

# ----------------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------------
_G = globals()
if '__file__' in _G and _G['__file__']:
    PROJECT_DIR = os.path.dirname(os.path.abspath(_G['__file__']))
else:
    PROJECT_DIR = os.getcwd()
CAMERA_STEP = os.path.join(PROJECT_DIR, 'Camera_module_3_std_model_simple.stp')
OUT_FCSTD = os.path.join(PROJECT_DIR, 'PanTilt_Assembly_RevB2.FCStd')
VIEW_DIR = os.path.join(PROJECT_DIR, 'Views', 'RevB2')
DOC_NAME = 'PanTilt_Assembly_RevB2'
REV = 'RevB2'

RUN_BUILD = _G.get('RUN_BUILD', True)
RUN_VERIFY = _G.get('RUN_VERIFY', True)
RUN_VIEWS = _G.get('RUN_VIEWS', True)
SAVE = _G.get('SAVE', True)
AUTO_BALANCE = _G.get('AUTO_BALANCE', False)     # RevB2: balance frozen at the Rev B.1 values
RESULTS_JSON = _G.get('RESULTS_JSON', None)

try:
    import FreeCADGui as Gui
    HAVE_GUI = App.GuiUp
except Exception:  # pragma: no cover
    Gui = None
    HAVE_GUI = False

# Colours
C_ROTOR = (0.30, 0.30, 0.30)      # dark grey
C_STATOR = (0.04, 0.04, 0.04)     # black
C_BRACKET = (0.82, 0.82, 0.84)    # light grey
C_KEEPOUT = (1.00, 0.55, 0.00)    # orange (transparent)
C_FFC = (0.95, 0.85, 0.20)
C_BRASS = (0.80, 0.65, 0.30)
C_PAN_AXIS = (0.90, 0.10, 0.10)   # red
C_TILT_AXIS = (0.10, 0.35, 1.00)  # blue
C_FOV = (0.20, 0.80, 0.30)

# ----------------------------------------------------------------------------
# Parameter table:  alias, value or '=formula', unit, description, source
#   source tags: DWG  = dimensioned on GM2804 Encoder drawing
#                SPEC = GM2804 Encoder specification sheet
#                SCALED = measured from drawing geometry (not dimensioned)
#                RPI  = RPi CM3 mechanical drawing,  STEP = official CM3 STEP
#                DESIGN = design choice (editable)
#                PLACEHOLDER = unverified assumption, must be confirmed
#                DERIVED = computed from other parameters
# ----------------------------------------------------------------------------
PARAMS = [
    # --- Kinematics / display -------------------------------------------------
    ('PanAngle', 0, 'deg', 'Pan joint angle (CCW from above)', 'DESIGN'),
    ('TiltAngle', 0, 'deg', 'Tilt joint angle (+ = camera nose up)', 'DESIGN'),
    ('PanMin', -180, 'deg', 'Target pan range minimum', 'DESIGN'),
    ('PanMax', 180, 'deg', 'Target pan range maximum', 'DESIGN'),
    ('TiltMin', -90, 'deg', 'Target tilt range minimum', 'DESIGN'),
    ('TiltMax', 90, 'deg', 'Target tilt range maximum', 'DESIGN'),
    ('Explode', 0, 'mm', 'Exploded-view offset (0 = assembled)', 'DESIGN'),
    # --- GM2804 with encoder ------------------------------------------------
    ('MotorD', 35, 'mm', 'Motor envelope diameter (spec 35; drawing text 34, drawn outline ~35) - conservative', 'SPEC'),
    ('MotorL', 25, 'mm', 'Overall motor length incl. encoder (25 +/-0.2)', 'DWG'),
    ('RotorToEncL', 15, 'mm', 'Rotor face to encoder-housing joint (15 +/-0.2)', 'DWG'),
    ('AirGap', 0.4, 'mm', 'Axial gap rotor bell / stator (0.4 +/-0.1)', 'DWG'),
    ('RotorL', 10.45, 'mm', 'Rotating bell axial length (scaled from section view)', 'SCALED'),
    ('StatorFlangeL', '=RotorToEncL - RotorL - AirGap', 'mm', 'Stationary stator flange length', 'DERIVED'),
    ('EncoderL', '=MotorL - RotorToEncL', 'mm', 'Encoder housing length', 'DERIVED'),
    ('RotorPCD', 19, 'mm', 'Rotor face 4 x M2.5 pitch circle (0/90/180/270 deg)', 'DWG'),
    ('RotorThreadD', 2.5, 'mm', 'Rotor thread nominal diameter (M2.5)', 'DWG'),
    ('RotorThreadDepth', 2.5, 'mm', 'Rotor thread depth (M2.5 x 2.5 deep) = max. screw insertion', 'DWG'),
    ('StatorPCD', 20, 'mm', 'Encoder-end 4 x M2.5 pitch circle (45/135/225/315 deg)', 'DWG'),
    ('StatorThreadD', 2.5, 'mm', 'Stator thread nominal diameter (M2.5)', 'DWG'),
    ('StatorThreadDepth', 2.5, 'mm', 'Stator thread depth - NOT SPECIFIED, placeholder', 'PLACEHOLDER'),
    ('MotorBore', 6, 'mm', 'Hollow shaft bore at rotor face (drawing 6 +0.05; spec 6.5)', 'DWG'),
    ('CoverScrewR', 14.5, 'mm', 'Radius of the 4 encoder cover screws (scaled)', 'SCALED'),
    ('CoverScrewHeadD', 5.0, 'mm', 'Encoder cover screw head diameter (scaled)', 'SCALED'),
    ('ConnW', 9, 'mm', 'Encoder-end connector width', 'DWG'),
    ('ConnRadial', 5.5, 'mm', 'Connector radial extent from motor OD', 'DWG'),
    ('ConnAxial', 4, 'mm', 'Connector axial length at encoder end', 'DWG'),
    ('PlugKeepW', 10, 'mm', 'Mating plug keep-out width (plug type/direction unverified)', 'PLACEHOLDER'),
    ('PlugKeepRadial', 6.5, 'mm', 'Mating plug keep-out radial size', 'PLACEHOLDER'),
    ('PlugKeepL', 10, 'mm', 'Mating plug + wire bend keep-out beyond encoder face (axial mating assumed)', 'PLACEHOLDER'),
    ('MotorMass', 51, 'g', 'Motor mass (51 +/-0.2 g)', 'SPEC'),
    # --- Raspberry Pi Camera Module 3 standard -----------------------------------
    ('CamW', 25, 'mm', 'Camera PCB width (horizontal, along tilt axis)', 'RPI'),
    ('CamH', 23.862, 'mm', 'Camera PCB height', 'RPI'),
    ('CamHoleD', 2.2, 'mm', 'Camera mounting hole diameter (M2)', 'RPI'),
    ('CamHoleX1', 2, 'mm', 'Hole row 1 distance from PCB edge opposite FFC connector', 'STEP'),
    ('CamHoleX2', 14.5, 'mm', 'Hole row 2 distance from same edge (12.5 pitch)', 'STEP'),
    ('CamHoleY1', 2, 'mm', 'Hole column 1 from PCB side edge', 'STEP'),
    ('CamHoleY2', 23, 'mm', 'Hole column 2 from PCB side edge (21 pitch)', 'STEP'),
    ('CamHFOV', 66, 'deg', 'Horizontal field of view', 'RPI'),
    ('CamVFOV', 41, 'deg', 'Vertical field of view', 'RPI'),
    ('CamMass', 4, 'g', 'Camera module mass - NOT in supplied files, weigh actual unit', 'PLACEHOLDER'),
    # --- General design / manufacturing -------------------------------------------
    ('BracketT', 4, 'mm', 'Nominal wall / plate thickness (PETG)', 'DESIGN'),
    ('RibT', 3.5, 'mm', 'Reinforcement rib thickness', 'DESIGN'),
    ('ClearM25', 2.8, 'mm', 'M2.5 clearance hole', 'DESIGN'),
    ('ClearM2', 2.4, 'mm', 'M2 clearance hole / slot width', 'DESIGN'),
    ('ClearM3', 3.4, 'mm', 'M3 clearance hole (base to external surface)', 'DESIGN'),
    ('FilletR', 2.5, 'mm', 'Bracket inner-corner fillet radius', 'DESIGN'),
    ('ScrewLenMotor', 6, 'mm', 'M2.5 screw length into motor threads (ISO 7380 / ISO 14580)', 'DESIGN'),
    ('ScrewEngageMotor', '=ScrewLenMotor - BracketT', 'mm', 'Thread engagement into motor (must be <= thread depth)', 'DERIVED'),
    ('PETGDensity', 1.27, 'g/cm3', 'PETG density', 'DESIGN'),
    ('PrintFill', 1.0, '-', 'Effective fill factor for mass estimate (1 = solid, upper bound)', 'DESIGN'),
    # --- Base --------------------------------------------------------------------
    ('BaseFlangeW', 70, 'mm', 'Base mounting flange (square) - RevB 66->70 for cable channel', 'DESIGN'),
    ('BaseCornerR', 6, 'mm', 'Flange corner radius', 'DESIGN'),
    ('BaseFlangeT', 4, 'mm', 'Flange thickness', 'DESIGN'),
    ('BaseOD', 42, 'mm', 'Pedestal outer diameter (= cable channel inner wall) - RevB 46->42', 'DESIGN'),
    ('BaseCavityD', 38, 'mm', 'Cable / plug cavity diameter', 'DESIGN'),
    ('BaseH', 35, 'mm', 'Pedestal height (motor seat height) - RevB 20->35 for the downward FOV', 'DESIGN'),
    ('BaseDeckT', 4, 'mm', 'Motor seat deck thickness', 'DESIGN'),
    ('BaseMountPitch', 60, 'mm', '4 x M3 mounting holes, square pitch - RevB 56->60', 'DESIGN'),
    ('BaseCenterHoleD', 12, 'mm', 'Deck centre relief (encoder end centre feature)', 'DESIGN'),
    ('GrooveW', 10, 'mm', 'Pan-motor cable groove in base underside (width)', 'DESIGN'),
    ('GrooveD', 2.5, 'mm', 'Pan-motor cable groove depth', 'DESIGN'),
    ('ConnWinW', 12, 'mm', 'Connector / plug window width', 'DESIGN'),
    ('ConnWinR0', 10.5, 'mm', 'Connector window inner radius', 'DESIGN'),
    ('ConnWinR1', 19, 'mm', 'Connector window outer radius', 'DESIGN'),
    ('CoverReliefD', 5.6, 'mm', 'Relief pocket for encoder cover screw heads', 'DESIGN'),
    ('CoverReliefDepth', 1.2, 'mm', 'Relief pocket depth (head height unknown)', 'DESIGN'),
    ('TieSlotW', 2, 'mm', 'Cable-tie slot width', 'DESIGN'),
    ('TieSlotL', 4, 'mm', 'Cable-tie slot length', 'DESIGN'),
    ('TieSlotSpacing', 12, 'mm', 'Cable-tie slot spacing', 'DESIGN'),
    ('ReliefNotchW', 2.4, 'mm', 'RevB2 C1/C2: notch joining each cover-screw relief to its M2.5 hole (width; depth = CoverReliefDepth)', 'DESIGN'),
    ('TieSlitInset', 1.5, 'mm', 'RevB2 C3: channel-wall tie slits start this far inside the wall inner radius (B.1: 0.5)', 'DESIGN'),
    ('ConnWinCornerR', 1.0, 'mm', 'RevB2 C4: plan-view radius of the 2 outer plug-window corners (B.1: sharp)', 'DESIGN'),
    # --- Pan-to-tilt bracket -----------------------------------------------------
    ('TiltEncY', -16.61, 'mm', 'Y of tilt-motor encoder face (= upright inner face); Rev B.1 pan-balance result, frozen in B.2', 'DESIGN'),
    ('TiltClearZ', 3, 'mm', 'Gap between plate top and tilt motor OD', 'DESIGN'),
    ('BrkHalfW', 18.5, 'mm', 'Half width of plate / upright', 'DESIGN'),
    ('TailL', 8, 'mm', 'Plate extension behind upright (gussets, cable tie)', 'DESIGN'),
    ('GussetL', 8, 'mm', 'Gusset length along plate', 'DESIGN'),
    ('GussetH', 16, 'mm', 'Gusset height along upright', 'DESIGN'),
    ('BrkCenterHoleD', 8, 'mm', 'Plate centre hole', 'DESIGN'),
    ('UprightCenterHoleD', 12, 'mm', 'Upright centre relief', 'DESIGN'),
    ('PlateZ', '=BaseH + MotorL', 'mm', 'Z of plate underside (= pan rotor face)', 'DERIVED'),
    ('Zt', '=PlateZ + BracketT + TiltClearZ + MotorD / 2', 'mm', 'Tilt axis height', 'DERIVED'),
    # --- Camera adapter ------------------------------------------------------------
    ('FlangeR', 13.5, 'mm', 'Adapter flange radius', 'DESIGN'),
    ('AdapterCenterHoleD', 6.5, 'mm', 'Adapter flange centre hole', 'DESIGN'),
    ('CamSideGap', 4.0, 'mm', 'Gap flange face -> camera PCB side edge - RevB1 2.5->4.0: FFC band >= 0.5 mm clear of the saddle post', 'DESIGN'),
    ('StandoffH', 5, 'mm', 'M2 F-F hex standoff length (purchased)', 'DESIGN'),
    ('StandoffD', 4, 'mm', 'Standoff envelope diameter (hex 3.5-4 AF)', 'DESIGN'),
    ('BPFrontX', -2.5, 'mm', 'Back-plate front face X (screw-driver clearance limit)', 'DESIGN'),
    ('SlotAdjust', 1.5, 'mm', 'Vertical balance adjustment of camera (+/-)', 'DESIGN'),
    ('BPMargin', 2.6, 'mm', 'Back-plate margin around slots', 'DESIGN'),
    ('TrimBossD', 7, 'mm', 'Balance trim boss diameter', 'DESIGN'),
    ('TrimBossL', 5, 'mm', 'Balance trim boss length', 'DESIGN'),
    ('TrimHoleD', 2.5, 'mm', 'Trim boss hole (M3 self-tap / heat insert pilot)', 'DESIGN'),
    ('TrimBossZ', 6, 'mm', 'Trim boss height above tilt axis', 'DESIGN'),
    ('TrimFitted', 0, '-', 'Balance trim screw fitted (1) or not (0) - Rev B.1 balancer result (0), frozen in B.2', 'DESIGN'),
    ('TrimNuts', 0, '-', 'Number of M3 nuts stacked under the trim screw head (balance) - Rev B.1 result (0)', 'DESIGN'),
    ('Yr', '=TiltEncY + MotorL', 'mm', 'Y of tilt rotor face', 'DERIVED'),
    # --- RevB: upright window (tilt plug + camera FFC) ---------------------------
    ('UprightWinW', '=ConnWinW', 'mm', 'Upright window width (tilt plug only)', 'DERIVED'),
    ('UprightWinZ0', '=Zt - ConnWinR1', 'mm', 'Upright window bottom', 'DERIVED'),
    ('UprightWinZ1', '=Zt - ConnWinR0', 'mm', 'Upright window top', 'DERIVED'),
    # --- RevB: rolling-U cable channel (pan joint) --------------------------------
    ('ChanRIn', '=BaseOD / 2', 'mm', 'Cable channel inner wall radius (pedestal + inner ring)', 'DERIVED'),
    ('InnerRingT', 1.5, 'mm', 'Inner channel ring wall thickness above the pedestal', 'DESIGN'),
    ('ChanROut', 33, 'mm', 'Cable channel outer wall inner radius', 'DESIGN'),
    ('ChanWallT', 1.6, 'mm', 'Outer channel wall thickness', 'DESIGN'),
    ('ChanTopZ', 22, 'mm', 'Top of channel outer wall (FFC + leads in one 2-layer U, 16 mm tall)', 'DESIGN'),
    ('ChanExitW', 4, 'mm', 'Cable exit slot width in outer wall (-Y)', 'DESIGN'),
    # --- RevB: drop arm (cable carrier + pan stop dog) ------------------------------
    ('ArmAngle', 150, 'deg', 'Drop arm polar angle (outside the FFC band, away from the mount holes)', 'DESIGN'),
    ('ArmW', 6, 'mm', 'Drop arm width (tangential)', 'DESIGN'),
    ('ArmR0', 24.0, 'mm', 'Drop arm inner radius - RevB1 22.5->24 (tie strap clearance to the pedestal)', 'DESIGN'),
    ('ArmR1', 27.5, 'mm', 'Drop arm outer radius - RevB1 26->27.5', 'DESIGN'),
    ('ArmBotZ', 24, 'mm', 'Drop arm bottom Z - RevB1 6->24: ends above the channel, cables enter below it', 'DESIGN'),
    # --- RevB: pan end stop block (on base, +Y) --------------------------------------
    ('PanStopW', 4, 'mm', 'Pan stop block width (tangential)', 'DESIGN'),
    ('PanStopR0', 19.5, 'mm', 'Pan stop block inner radius', 'DESIGN'),
    ('PanStopR1', 26.5, 'mm', 'Pan stop block outer radius - RevB1 25.5->26.5 (1.0 below the arm outer face)', 'DESIGN'),
    ('PanStopZ0', '=BaseH', 'mm', 'Pan stop block bottom (on the pedestal top ledge)', 'DERIVED'),
    ('PanStopZ1', '=BaseH + 8', 'mm', 'Pan stop block top - RevB1 BaseH+13 -> BaseH+8: >= 3 mm below the free-hanging FFC loop', 'DERIVED'),
    # --- RevB: FFC shelf on bracket (+Y, below camera) --------------------------------
    ('FFCW', 16, 'mm', 'Camera FFC width (15-way, 1.0 mm pitch)', 'RPI'),
    ('SaddleTopRel', 30.5, 'mm', 'FFC saddle clamp top, distance below the tilt axis (Dubins-verified)', 'DESIGN'),
    ('SaddleW', 3, 'mm', 'FFC saddle bar width (X)', 'DESIGN'),
    ('SaddleH', 3, 'mm', 'FFC saddle bar height', 'DESIGN'),
    ('PadSupT', 2, 'mm', 'Plate extension under the tilt stop pads', 'DESIGN'),
    # --- RevB: tilt end stops ---------------------------------------------------------
    ('TiltPadX0', 9.5, 'mm', 'Tilt stop pad inner |X|', 'DESIGN'),
    ('TiltPadX1', 13.5, 'mm', 'Tilt stop pad outer |X|', 'DESIGN'),
    ('TiltPadH', 6, 'mm', 'Tilt stop pad height above plate', 'DESIGN'),
    ('TiltPadGap', 1.0, 'mm', 'Axial gap tilt rotor face -> stop pads (RevB fix: 0.3 -> 1.0)', 'DESIGN'),
    ('TiltDogR0', 12.5, 'mm', 'Tilt stop dog inner radius', 'DESIGN'),
    ('TiltDogR1', 19.5, 'mm', 'Tilt stop dog outer radius', 'DESIGN'),
    ('TiltDogW', 4, 'mm', 'Tilt stop dog width', 'DESIGN'),
    ('TiltStopTarget', 95, 'deg', 'Tilt angle at which the dogs touch the pads', 'DESIGN'),
    ('TiltDogA1', 152, 'deg', 'Dog 1 angle (XZ, from +X toward +Z) - solved for +TiltStopTarget', 'DERIVED'),
    ('TiltDogA2', 28, 'deg', 'Dog 2 angle - solved for -TiltStopTarget', 'DERIVED'),
    # --- RevB: hardware ----------------------------------------------------------------
    ('CamPCBT', 0.74, 'mm', 'Camera PCB thickness (STEP; drawing says 1.12)', 'STEP'),
    ('StandoffAF', 4, 'mm', 'M2 standoff hex across flats', 'DESIGN'),
    ('WasherT', 0.3, 'mm', 'M2 washer thickness (ISO 7089 5 x 0.3)', 'DESIGN'),
    ('SteelDensity', 7.9, 'g/cm3', 'Fastener density (A2 stainless / steel)', 'DESIGN'),
    ('BrassDensity', 8.5, 'g/cm3', 'Standoff density (brass; nylon = 1.14)', 'DESIGN'),
    ('CamX', '=BPFrontX + StandoffH', 'mm', 'X of camera PCB rear face (tilt frame)', 'DERIVED'),
    ('CamY', '=Yr + BracketT + CamSideGap + CamW', 'mm', 'Y of camera PCB far edge (tilt frame)', 'DERIVED'),
    ('CamTopZ', 9.96, 'mm', 'Z of camera PCB edge opposite FFC (tilt frame); Rev B.1 tilt-balance result, frozen in B.2', 'DESIGN'),
    ('SaddleY1', '=CamY - CamW / 2 + FFCW / 2 + 1.5', 'mm', 'FFC saddle bar end (Y)', 'DERIVED'),
    # --- RevB1: root fillets ---------------------------------------------------------
    ('PanStopFilletR', 5.0, 'mm', 'Fillet block underside -> pedestal wall (supports the 5.5 mm overhang)', 'DESIGN'),
    ('ArmRootFilletR', 3.0, 'mm', 'Fillet drop-arm inner face -> arm bridge underside', 'DESIGN'),
    ('ArmBridgeFilletR', 2.5, 'mm', 'Plan-view fillets arm bridge -> plate rim', 'DESIGN'),
    ('TiltDogFilletR', 1.5, 'mm', 'Fillets tilt stop dog -> adapter flange rim', 'DESIGN'),
    # --- RevB1: cables and cable accessories (CB_*) ------------------------------------
    ('FFCT', 0.15, 'mm', 'Camera FFC thickness (0.10-0.20 typical; measure)', 'PLACEHOLDER'),
    ('LeadOD', 1.0, 'mm', 'Tilt-motor extension lead OD (28 AWG high-flex silicone; motor pigtail is 24 AWG)', 'DESIGN'),
    ('LeadBundleW', 8.0, 'mm', 'Flat-taped tilt lead bundle width (3 phases + up to 5 encoder wires)', 'DESIGN'),
    ('LeadStackT', '=LeadOD + 0.1', 'mm', 'Lead bundle thickness incl. 2 x 0.05 polyimide tape', 'DERIVED'),
    ('TieW', 2.5, 'mm', 'Cable tie width', 'DESIGN'),
    ('TieT', 1.1, 'mm', 'Cable tie strap thickness', 'DESIGN'),
    ('NylonDensity', 1.14, 'g/cm3', 'Cable tie density (PA66)', 'DESIGN'),
    ('CableDensity', 2.5, 'g/cm3', 'Effective density of FFC / taped lead bundle proxies', 'PLACEHOLDER'),
    ('PTFEDensity', 2.2, 'g/cm3', 'PTFE tape density', 'DESIGN'),
    ('PolyimideDensity', 1.42, 'g/cm3', 'Polyimide (Kapton) tape density', 'DESIGN'),
    ('TapeT', 0.1, 'mm', 'Polyimide tape over the FFC at the saddle (incl. adhesive)', 'DESIGN'),
    ('PTFET', 0.1, 'mm', 'PTFE tape thickness (pedestal wall in the channel)', 'DESIGN'),
    ('PTFEW', 15, 'mm', 'PTFE tape width', 'DESIGN'),
    ('ArmTieZ0', 25.75, 'mm', 'Lower arm tie centre Z (between channel top and stop-block fillet)', 'DESIGN'),
    ('ArmTieZ1', 52.5, 'mm', 'Upper arm tie centre Z (above the pan stator, below the plate)', 'DESIGN'),
    ('TailTieGap', 1.5, 'mm', 'Bundle space under the tail tie', 'DESIGN'),
    ('FFCDropAngle', 110, 'deg', 'FFC drop sheet centre angle (pan stage)', 'DESIGN'),
    ('FFCDropR', 28, 'mm', 'FFC drop sheet inner face radius (between stop block and channel wall)', 'DESIGN'),
    ('FFCTransferX0', -18, 'mm', 'FFC transfer / 45-deg fold region rear end X', 'DESIGN'),
    ('SpliceH', 4, 'mm', 'Tilt lead splice keep-out height on the bracket tail', 'DESIGN'),
]

# Camera STEP facts (verified from the STEP geometry)
STEP_LENS_CENTER = (14.4, 12.5)      # (x_s, y_s) of lens axis
STEP_LENS_FRONT_Z = -7.65            # lens front face (z_s)
STEP_FFC = dict(x0=16.95, x1=23.49, y0=1.04, y1=23.96, z1=2.60)   # FFC connector (rear side)

P = {}       # numeric parameter values (python mirror of the spreadsheet)
FORM = {}    # formulas of derived parameters

# ----------------------------------------------------------------------------
# Expression helpers
# ----------------------------------------------------------------------------
_IDENT = re.compile(r'\b([A-Za-z_][A-Za-z0-9_]*)\b')


def _py(s):
    s = re.sub(r'\b([A-Za-z_][A-Za-z0-9_]*)\s+deg\b', r'radians(\1)', str(s))
    return re.sub(r'(?<![A-Za-z0-9_.])(\d+(?:\.\d+)?)\s*deg\b', r'radians(\1)', s)


def val(s):
    """Numeric value of a bare-alias expression."""
    env = dict(P)
    env.update(cos=math.cos, sin=math.sin, radians=math.radians, sqrt=math.sqrt, abs=abs)
    return float(eval(_py(s), {'__builtins__': {}}, env))


def fx(s):
    """Convert bare-alias expression to a FreeCAD expression referencing Params."""
    return _IDENT.sub(lambda m: 'Params.' + m.group(1) if m.group(1) in P else m.group(1), str(s))


def isconst(s):
    try:
        float(s)
        return True
    except Exception:
        return False


def rot_expr(rot):
    ax = rot.Axis
    ang = math.degrees(rot.Angle)
    if abs(ang) < 1e-9:
        ax = V(0, 0, 1)
    return 'rotation(vector(%.12g; %.12g; %.12g); %.12g)' % (ax.x, ax.y, ax.z, ang)


def place_expr(obj, x, y, z, rot=None, rot_axis=None, rot_angle=None):
    """Bind the complete Placement of obj to an expression."""
    if rot_axis is not None:
        r = 'rotation(vector(%g; %g; %g); %s)' % (rot_axis[0], rot_axis[1], rot_axis[2], fx(rot_angle))
    else:
        r = rot_expr(rot if rot is not None else App.Rotation())
    e = 'placement(vector(%s; %s; %s); %s)' % (fx(x), fx(y), fx(z), r)
    obj.setExpression('Placement', e)


# Fixed orientations
R_TILT_MOTOR = App.Rotation(App.Matrix(-1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1))
"""motor local z -> +Y (rotor face toward camera), local -y (connector) -> -Z, local x -> -X"""
R_CAM = App.Rotation(App.Matrix(0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, 0, 0, 0, 0, 1))
"""STEP x_s -> -Z (FFC edge down), y_s -> -Y, z_s (rear) -> -X  => lens looks along +X"""
R_STANDOFF = App.Rotation(V(0, 1, 0), 90)   # cylinder Z -> +X

SK_ROT = {
    'XY': App.Rotation(),                                   # x->X, y->Y, normal +Z
    'XZ': App.Rotation(V(1, 0, 0), 90),                     # x->X, y->Z, normal -Y
    'YZ': App.Rotation(App.Matrix(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1)),  # x->Y, y->Z, normal +X
}
SK_AXIS = {'XY': 'z', 'XZ': 'y', 'YZ': 'x'}


# ----------------------------------------------------------------------------
# Constrained sketch helper
# ----------------------------------------------------------------------------
class Sk(object):
    def __init__(self, body, name, frame, offset='0', rot_z=None):
        self.body = body
        self.s = body.newObject('Sketcher::SketchObject', name)
        xy = [f for f in body.Origin.OriginFeatures if f.Role == 'XY_Plane'][0]
        self.s.AttachmentSupport = [(xy, '')]
        self.s.MapMode = 'FlatFace'
        ax = SK_AXIS[frame]
        base = V(0, 0, 0)
        setattr(base, ax, val(offset))
        rot = SK_ROT[frame] if rot_z is None else App.Rotation(V(0, 0, 1), val(rot_z)).multiply(SK_ROT[frame])
        self.s.AttachmentOffset = App.Placement(base, rot)
        if not isconst(offset):
            self.s.setExpression('AttachmentOffset.Base.' + ax, fx(offset))

    # -- constraints
    def con(self, ctype, *args, **kw):
        expr = kw.get('expr')
        if expr is not None:
            c = Sketcher.Constraint(ctype, *(list(args) + [val(expr)]))
        else:
            c = Sketcher.Constraint(ctype, *args)
        i = self.s.addConstraint(c)
        if expr is not None and not isconst(expr):
            self.s.setExpression('Constraints[%d]' % i, fx(expr))
        return i

    def fixpt(self, g, p, x, y):
        if isconst(x) and abs(float(x)) < 1e-12:
            self.con('PointOnObject', g, p, -2)
        else:
            self.con('DistanceX', -1, 1, g, p, expr=x)
        if isconst(y) and abs(float(y)) < 1e-12:
            self.con('PointOnObject', g, p, -1)
        else:
            self.con('DistanceY', -1, 1, g, p, expr=y)

    def line(self, p0, p1):
        return self.s.addGeometry(Part.LineSegment(V(p0[0], p0[1], 0), V(p1[0], p1[1], 0)), False)

    def arc(self, c, r, a0, a1):
        return self.s.addGeometry(Part.ArcOfCircle(Part.Circle(V(c[0], c[1], 0), V(0, 0, 1), r), a0, a1), False)

    # -- primitives
    def circle(self, x, y, d):
        g = self.s.addGeometry(Part.Circle(V(val(x), val(y), 0), V(0, 0, 1), val(d) / 2.0), False)
        self.con('Diameter', g, expr=d)
        self.fixpt(g, 3, x, y)
        return g

    def rect(self, x0, y0, x1, y1):
        X0, Y0, X1, Y1 = val(x0), val(y0), val(x1), val(y1)
        pts = [(X0, Y0), (X1, Y0), (X1, Y1), (X0, Y1)]
        gs = [self.line(pts[i], pts[(i + 1) % 4]) for i in range(4)]
        for i in range(4):
            self.con('Coincident', gs[i], 2, gs[(i + 1) % 4], 1)
        self.con('Horizontal', gs[0])
        self.con('Horizontal', gs[2])
        self.con('Vertical', gs[1])
        self.con('Vertical', gs[3])
        self.fixpt(gs[0], 1, x0, y0)
        self.con('DistanceX', gs[0], 1, gs[0], 2, expr='(%s) - (%s)' % (x1, x0))
        self.con('DistanceY', gs[1], 1, gs[1], 2, expr='(%s) - (%s)' % (y1, y0))
        return gs

    def rect_r2(self, x0, y0, x1, y1, r):
        """RevB2: rectangle x0..x1, y0..y1 with the two corners at y = y0 rounded (radius r), fully constrained."""
        X0, Y0, X1, Y1, R = val(x0), val(y0), val(x1), val(y1), val(r)
        pi = math.pi
        L0 = self.line((X0 + R, Y0), (X1 - R, Y0))
        A0 = self.arc((X1 - R, Y0 + R), R, -pi / 2, 0)
        L1 = self.line((X1, Y0 + R), (X1, Y1))
        L2 = self.line((X1, Y1), (X0, Y1))
        L3 = self.line((X0, Y1), (X0, Y0 + R))
        A3 = self.arc((X0 + R, Y0 + R), R, pi, 1.5 * pi)
        self.con('Tangent', L0, 2, A0, 1)
        self.con('Tangent', A0, 2, L1, 1)
        self.con('Coincident', L1, 2, L2, 1)
        self.con('Coincident', L2, 2, L3, 1)
        self.con('Tangent', L3, 2, A3, 1)
        self.con('Tangent', A3, 2, L0, 1)
        self.con('Horizontal', L0)
        self.con('Horizontal', L2)
        self.con('Vertical', L1)
        self.con('Vertical', L3)
        self.con('Equal', A0, A3)
        self.con('Radius', A0, expr=r)
        self.con('DistanceX', L3, 1, L1, 1, expr='(%s) - (%s)' % (x1, x0))
        self.con('DistanceY', L0, 1, L2, 1, expr='(%s) - (%s)' % (y1, y0))
        self.con('DistanceX', -1, 1, L3, 1, expr=x0)
        self.con('DistanceY', -1, 1, L0, 1, expr=y0)

    def poly(self, pts):
        n = len(pts)
        num = [(val(x), val(y)) for x, y in pts]
        gs = [self.line(num[i], num[(i + 1) % n]) for i in range(n)]
        for i in range(n):
            self.con('Coincident', gs[i], 2, gs[(i + 1) % n], 1)
        for i in range(n):
            self.fixpt(gs[i], 1, pts[i][0], pts[i][1])
        return gs

    def rrect(self, cx, cy, w, h, r):
        """Rounded rectangle centred at (cx, cy)."""
        CX, CY, W, H, R = val(cx), val(cy), val(w), val(h), val(r)
        x0, x1, y0, y1 = CX - W / 2, CX + W / 2, CY - H / 2, CY + H / 2
        L0 = self.line((x0 + R, y0), (x1 - R, y0))
        L1 = self.line((x1, y0 + R), (x1, y1 - R))
        L2 = self.line((x1 - R, y1), (x0 + R, y1))
        L3 = self.line((x0, y1 - R), (x0, y0 + R))
        pi = math.pi
        A0 = self.arc((x1 - R, y0 + R), R, -pi / 2, 0)
        A1 = self.arc((x1 - R, y1 - R), R, 0, pi / 2)
        A2 = self.arc((x0 + R, y1 - R), R, pi / 2, pi)
        A3 = self.arc((x0 + R, y0 + R), R, pi, 1.5 * pi)
        for (l, a, l2) in ((L0, A0, L1), (L1, A1, L2), (L2, A2, L3), (L3, A3, L0)):
            self.con('Tangent', l, 2, a, 1)
            self.con('Tangent', a, 2, l2, 1)
        self.con('Horizontal', L0)
        self.con('Horizontal', L2)
        self.con('Vertical', L1)
        self.con('Vertical', L3)
        self.con('Equal', A0, A1)
        self.con('Equal', A0, A2)
        self.con('Equal', A0, A3)
        self.con('Radius', A0, expr=r)
        self.con('DistanceX', L3, 1, L1, 1, expr=w)
        self.con('DistanceY', L0, 1, L2, 1, expr=h)
        self.con('DistanceX', -1, 1, L3, 1, expr='(%s) - (%s) / 2' % (cx, w))
        self.con('DistanceY', -1, 1, L0, 1, expr='(%s) - (%s) / 2' % (cy, h))

    def ushape(self, cx, cy, r, base):
        """Semicircle (centre cx,cy radius r) on top, straight sides down to y = base."""
        CX, CY, R, B = val(cx), val(cy), val(r), val(base)
        a = self.arc((CX, CY), R, 0, math.pi)
        lr = self.line((CX + R, CY), (CX + R, B))
        lb = self.line((CX + R, B), (CX - R, B))
        ll = self.line((CX - R, B), (CX - R, CY))
        self.con('Tangent', a, 1, lr, 1)
        self.con('Tangent', a, 2, ll, 2)
        self.con('Coincident', lr, 2, lb, 1)
        self.con('Coincident', lb, 2, ll, 1)
        self.con('Vertical', lr)
        self.con('Vertical', ll)
        self.con('Horizontal', lb)
        self.con('Radius', a, expr=r)
        self.fixpt(a, 3, cx, cy)
        self.con('DistanceY', -1, 1, lb, 1, expr=base)

    def slotv(self, cx, cy, length, w):
        """Obround slot, long axis along sketch y. length = centre distance."""
        CX, CY, L, W = val(cx), val(cy), val(length), val(w)
        r = W / 2
        pi = math.pi
        top = self.arc((CX, CY + L / 2), r, 0, pi)
        bot = self.arc((CX, CY - L / 2), r, pi, 2 * pi)
        rl = self.line((CX + r, CY - L / 2), (CX + r, CY + L / 2))
        ll = self.line((CX - r, CY + L / 2), (CX - r, CY - L / 2))
        self.con('Tangent', top, 1, rl, 2)
        self.con('Tangent', top, 2, ll, 1)
        self.con('Tangent', bot, 1, ll, 2)
        self.con('Tangent', bot, 2, rl, 1)
        self.con('Equal', top, bot)
        self.con('Radius', top, expr='(%s) / 2' % w)
        self.fixpt(top, 3, cx, '(%s) + (%s) / 2' % (cy, length))
        self.fixpt(bot, 3, cx, '(%s) - (%s) / 2' % (cy, length))

    def fillet_q4(self, cx, cy, r, embed):
        """Concave fillet filling the +x/-y corner at (cx, cy) (wall x = cx below, ceiling y = cy to +x),
        embedded 'embed' into the wall so that it fuses."""
        CX, CY, R, E = val(cx), val(cy), val(r), val(embed)
        pi = math.pi
        l1 = self.line((CX - E, CY), (CX + R, CY))
        a = self.arc((CX + R, CY - R), R, pi / 2, pi)
        l2 = self.line((CX, CY - R), (CX - E, CY - R))
        l3 = self.line((CX - E, CY - R), (CX - E, CY))
        self.fixpt(l1, 1, '(%s) - (%s)' % (cx, embed), cy)
        self.con('Horizontal', l1)
        self.con('Tangent', l1, 2, a, 1)
        self.con('Radius', a, expr=r)
        self.con('DistanceX', -1, 1, a, 3, expr='(%s) + (%s)' % (cx, r))
        self.con('DistanceY', -1, 1, a, 2, expr='(%s) - (%s)' % (cy, r))
        self.con('Coincident', a, 2, l2, 1)
        self.con('Horizontal', l2)
        self.con('Coincident', l2, 2, l3, 1)
        self.con('Vertical', l3)
        self.con('Coincident', l3, 2, l1, 1)

    def fillet(self, cx, cy, r):
        """Concave fillet filling the +x/+y corner at (cx, cy)."""
        CX, CY, R = val(cx), val(cy), val(r)
        pi = math.pi
        l1 = self.line((CX, CY), (CX + R, CY))
        a = self.arc((CX + R, CY + R), R, pi, 1.5 * pi)
        l2 = self.line((CX, CY + R), (CX, CY))
        self.fixpt(l1, 1, cx, cy)
        self.con('Horizontal', l1)
        self.con('Tangent', l1, 2, a, 2)
        self.con('Tangent', a, 1, l2, 1)
        self.con('Coincident', l2, 2, l1, 1)
        self.con('Vertical', l2)
        self.con('Radius', a, expr=r)


def _length(feat, length):
    feat.Length = val(length)
    if not isconst(length):
        feat.setExpression('Length', fx(length))


def polar_rect(r0, r1, c0, c1, ang):
    """Corner expressions of a rectangle in polar-aligned coordinates (radial r, tangential c) at angle ang."""
    pts = []
    for r, c in ((r0, c0), (r1, c0), (r1, c1), (r0, c1)):
        pts.append(('(%s) * cos((%s) * 1 deg) - (%s) * sin((%s) * 1 deg)' % (r, ang, c, ang),
                    '(%s) * sin((%s) * 1 deg) + (%s) * cos((%s) * 1 deg)' % (r, ang, c, ang)))
    return pts


def pad(body, sk, name, length, reverse=False, symmetric=False):
    f = body.newObject('PartDesign::Pad', name)
    f.Profile = sk.s
    _length(f, length)
    f.Reversed = reverse
    if symmetric:
        f.SideType = 'Symmetric'
    f.Refine = True
    sk.s.Visibility = False
    return f


def pocket(body, sk, name, length=None, reverse=False, through=False, symmetric=False):
    f = body.newObject('PartDesign::Pocket', name)
    f.Profile = sk.s
    if through:
        f.Type = 'ThroughAll'
    else:
        _length(f, length)
    f.Reversed = reverse
    if symmetric:
        f.SideType = 'Symmetric'
    f.Refine = True
    sk.s.Visibility = False
    return f


FILLETS = []      # build log of root fillets


def _root_fillet(doc, body, name, radius, pick):
    """PartDesign fillet on the edges of the body's current tip selected by pick(edge).
    Edges are chosen geometrically at build time; all are tried together, then one by one
    if the combined fillet fails.  Raises if no edge can be filleted."""
    doc.recompute()
    tip = body.Tip
    S = tip.Shape
    cand = ['Edge%d' % (i + 1) for i, e in enumerate(S.Edges) if pick(e)]
    if not cand:
        raise RuntimeError('%s: no root edges found' % name)

    def attempt(edges):
        f = body.newObject('PartDesign::Fillet', name)
        f.Base = (tip, edges)
        f.Radius = val(radius)
        if not isconst(radius):
            f.setExpression('Radius', fx(radius))
        f.Refine = True
        doc.recompute()
        ok = ('Invalid' not in f.State) and f.Shape.isValid() and len(f.Shape.Solids) == 1 and             f.Shape.Volume > S.Volume + 1e-6
        if not ok:
            body.removeObject(f)
            doc.removeObject(f.Name)
            body.Tip = tip
            doc.recompute()
            return None
        return f
    f = attempt(cand)
    used = cand
    if f is None:
        used = []
        for e in cand:
            g = attempt([e])
            if g is not None:
                body.removeObject(g)
                doc.removeObject(g.Name)
                body.Tip = tip
                doc.recompute()
                used.append(e)
        f = attempt(used) if used else None
    FILLETS.append(dict(feature=name, body=body.Name, candidates=cand, used=used, radius=val(radius),
                        ok=f is not None, added_volume=(f.Shape.Volume - S.Volume) if f is not None else 0.0))
    if f is None:
        raise RuntimeError('%s: fillet failed on all candidate edges %s' % (name, cand))
    return f


def _is_line(e):
    return 'Line' in type(e.Curve).__name__


def _ends(e):
    return e.Vertexes[0].Point, e.Vertexes[-1].Point


def polar(pcd, ang_deg):
    """bare-alias expressions for a point on a pitch circle."""
    return ('(%s) / 2 * cos(%s deg)' % (pcd, ang_deg), '(%s) / 2 * sin(%s deg)' % (pcd, ang_deg))


def set_color(obj, rgb, transparency=0):
    if not HAVE_GUI or obj.ViewObject is None:
        return
    vo = obj.ViewObject
    try:
        vo.ShapeColor = rgb
    except Exception:
        pass
    if transparency:
        vo.Transparency = transparency


# ----------------------------------------------------------------------------
# Builders
# ----------------------------------------------------------------------------
def make_params(doc):
    sh = doc.addObject('Spreadsheet::Sheet', 'Params')
    sh.Label = 'Params'
    for col, txt in zip('ABCDE', ('Alias', 'Value', 'Unit', 'Description', 'Source')):
        sh.set('%s1' % col, txt)
    row = 2
    for alias, value, unit, desc, src in PARAMS:
        sh.set('A%d' % row, alias)
        if isinstance(value, str) and value.startswith('='):
            FORM[alias] = value[1:]
            P[alias] = val(value[1:])
            sh.set('B%d' % row, value)
        else:
            P[alias] = float(value)
            sh.set('B%d' % row, '%r' % value)
        sh.setAlias('B%d' % row, alias)
        sh.set('C%d' % row, "'" + unit)
        sh.set('D%d' % row, "'" + desc)
        sh.set('E%d' % row, "'" + src)
        row += 1
    sh.setColumnWidth('A', 140)
    sh.setColumnWidth('D', 520)
    return sh


def set_param(doc, alias, value):
    """Change a base parameter value (python mirror + spreadsheet)."""
    sh = doc.getObject('Params')
    cell = sh.getCellFromAlias(alias)
    sh.set(cell, '%r' % float(value))
    P[alias] = float(value)
    for a, f in FORM.items():
        P[a] = val(f)


BODY_COLORS = {}


def new_body(doc, parent, name, color):
    b = doc.addObject('PartDesign::Body', name)
    parent.addObject(b)
    BODY_COLORS[name] = color
    return b


def apply_body_colors(doc):
    """PartDesign shows the Tip feature, so colour the body and all its features."""
    for name, rgb in BODY_COLORS.items():
        b = doc.getObject(name)
        if b is None:
            continue
        set_color(b, rgb)
        for f in b.Group:
            if f.TypeId.startswith('PartDesign::') and hasattr(f, 'Shape'):
                set_color(f, rgb)


def build_motor(doc, parent, prefix, rotor_parent):
    """GM2804-with-encoder model in motor-local frame:
    origin on axis at encoder end face, +z toward rotor face; connector at -y (270 deg)."""
    stat = doc.addObject('App::Part', prefix + '_Stationary')
    parent.addObject(stat)

    enc = new_body(doc, stat, prefix + '_EncoderHousing', C_STATOR)
    s = Sk(enc, 'EncoderOutline', 'XY', '0')
    s.circle('0', '0', 'MotorD')
    pad(enc, s, 'EncoderPad', 'EncoderL')
    s = Sk(enc, 'StatorThreadSketch', 'XY', '0')
    for k in range(4):
        x, y = polar('StatorPCD', 45 + 90 * k)
        s.circle(x, y, 'StatorThreadD')
    pocket(enc, s, 'StatorThreads', 'StatorThreadDepth', reverse=True)

    sta = new_body(doc, stat, prefix + '_Stator', C_STATOR)
    s = Sk(sta, 'StatorOutline', 'XY', 'EncoderL')
    s.circle('0', '0', 'MotorD')
    pad(sta, s, 'StatorPad', 'StatorFlangeL')

    keep = doc.addObject('Part::Box', prefix + '_PlugKeepout')
    stat.addObject(keep)
    keep.setExpression('Length', fx('PlugKeepW'))
    keep.setExpression('Width', fx('PlugKeepRadial'))
    keep.setExpression('Height', fx('PlugKeepL'))
    place_expr(keep, '-PlugKeepW / 2', '-MotorD / 2 - 0.5', '-PlugKeepL')
    set_color(keep, C_KEEPOUT, 70)

    rot = new_body(doc, rotor_parent, prefix + '_Rotor', C_ROTOR)
    s = Sk(rot, 'RotorOutline', 'XY', 'EncoderL + StatorFlangeL + AirGap')
    s.circle('0', '0', 'MotorD')
    pad(rot, s, 'RotorPad', 'RotorL')
    s = Sk(rot, 'RotorThreadSketch', 'XY', 'MotorL')
    for k in range(4):
        x, y = polar('RotorPCD', 90 * k)
        s.circle(x, y, 'RotorThreadD')
    pocket(rot, s, 'RotorThreads', 'RotorThreadDepth')
    s = Sk(rot, 'BoreSketch', 'XY', 'MotorL')
    s.circle('0', '0', 'MotorBore')
    pocket(rot, s, 'HollowShaftBore', 'RotorL')
    return stat, rot, keep


def build_base(doc, parent):
    """RevB base: pedestal (motor seat + plug cavity), rolling-U cable channel
    (inner ring + outer wall), underside groove for the pan-motor cable, pan stop block."""
    b = new_body(doc, parent, 'Base', C_BRACKET)
    s = Sk(b, 'FlangeSketch', 'XY', '0')
    s.rrect('0', '0', 'BaseFlangeW', 'BaseFlangeW', 'BaseCornerR')
    pad(b, s, 'Flange', 'BaseFlangeT')
    s = Sk(b, 'PedestalSketch', 'XY', '0')
    s.circle('0', '0', 'BaseOD')
    pad(b, s, 'Pedestal', 'BaseH')
    if P['ChanTopZ'] > P['BaseH'] + 0.5:          # pedestal lower than the channel: add an inner ring
        s = Sk(b, 'InnerRingSketch', 'XY', 'BaseH')
        s.circle('0', '0', '2 * ChanRIn')
        s.circle('0', '0', '2 * (ChanRIn - InnerRingT)')
        pad(b, s, 'ChannelInnerRing', 'ChanTopZ - BaseH')
    s = Sk(b, 'OuterWallSketch', 'XY', 'BaseFlangeT')
    s.circle('0', '0', '2 * (ChanROut + ChanWallT)')
    s.circle('0', '0', '2 * ChanROut')
    pad(b, s, 'ChannelOuterWall', 'ChanTopZ - BaseFlangeT')
    s = Sk(b, 'PanStopSketch', 'XY', 'PanStopZ0')
    s.poly(polar_rect('PanStopR0', 'PanStopR1', '-PanStopW / 2', 'PanStopW / 2', 'ArmAngle - 180'))
    pad(b, s, 'PanStopBlock', 'PanStopZ1 - PanStopZ0')
    s = Sk(b, 'CavitySketch', 'XY', 'BaseH - BaseDeckT')
    s.circle('0', '0', 'BaseCavityD')
    pocket(b, s, 'Cavity', 'BaseH - BaseDeckT')
    s = Sk(b, 'MotorSeatHolesSketch', 'XY', 'BaseH')
    for k in range(4):
        x, y = polar('StatorPCD', 45 + 90 * k)
        s.circle(x, y, 'ClearM25')
    s.circle('0', '0', 'BaseCenterHoleD')
    s.rect_r2('-ConnWinW / 2', '-ConnWinR1', 'ConnWinW / 2', '-ConnWinR0', 'ConnWinCornerR')   # RevB2 C4
    pocket(b, s, 'MotorSeatHoles', 'BaseDeckT + 0.5')
    s = Sk(b, 'CoverReliefSketch', 'XY', 'BaseH')
    for k in range(4):
        x, y = polar('2 * CoverScrewR', 45 + 90 * k)
        s.circle(x, y, 'CoverReliefD')
    pocket(b, s, 'CoverScrewReliefs', 'CoverReliefDepth')
    # RevB2 C1: join each cover-screw relief to its M2.5 seat hole (removes the 0.30 mm sliver)
    s = Sk(b, 'CoverReliefNotchSketch', 'XY', 'BaseH')
    for k in range(4):
        s.poly(polar_rect('StatorPCD / 2', 'CoverScrewR', '-ReliefNotchW / 2', 'ReliefNotchW / 2', str(45 + 90 * k)))
    pocket(b, s, 'CoverReliefNotches', 'CoverReliefDepth')
    s = Sk(b, 'MountHolesSketch', 'XY', '0')
    for sx in (1, -1):
        for sy in (1, -1):
            s.circle('%d * BaseMountPitch / 2' % sx, '%d * BaseMountPitch / 2' % sy, 'ClearM3')
    pocket(b, s, 'MountHoles', through=True, symmetric=True)
    s = Sk(b, 'CableGrooveSketch', 'XY', '0')
    s.rect('-GrooveW / 2', '-BaseFlangeW / 2 - 1', 'GrooveW / 2', '-BaseCavityD / 2 + 2')
    pocket(b, s, 'PanCableGroove', 'GrooveD', reverse=True)
    s = Sk(b, 'ChannelExitSketch', 'XY', 'BaseFlangeT + 0.5')
    s.poly(polar_rect('ChanROut - 0.5', 'ChanROut + ChanWallT + 1', '-ChanExitW / 2', 'ChanExitW / 2', 'ArmAngle'))
    pocket(b, s, 'ChannelExitSlot', 'ChanTopZ - BaseFlangeT', reverse=True)
    s = Sk(b, 'WallTieSlotSketch', 'XY', 'ChanTopZ')
    for sx in (1, -1):
        cm = '%d * (ChanExitW / 2 + 3.5)' % sx
        s.poly(polar_rect('ChanROut - TieSlitInset', 'ChanROut + ChanWallT + 1', '(%s) - 0.9' % cm,
                          '(%s) + 0.9' % cm, 'ArmAngle'))         # RevB2 C3: inner end ChanROut - 0.5 -> - TieSlitInset
    pocket(b, s, 'WallTieSlits', '8')
    # RevB1: root fillet under the overhanging pan stop block (block underside -> pedestal wall).
    # A dress-up fillet on the pedestal/underside edge gives an invalid OCC result, so the fillet is
    # a sketched concave profile in the block's radial plane, padded over the block width.
    s = Sk(b, 'PanStopFilletSketch', 'XZ', '0', rot_z='ArmAngle - 180')
    s.fillet_q4('BaseOD / 2', 'PanStopZ0', 'PanStopFilletR', '1')
    f = pad(b, s, 'PanStopRootFillet', 'PanStopW', symmetric=True)
    doc.recompute()
    FILLETS.append(dict(feature='PanStopRootFillet', body='Base', radius=P['PanStopFilletR'], ok=f.Shape.isValid(),
                        method='sketched profile, padded symmetric over PanStopW'))
    return b


def build_bracket(doc, parent):
    b = new_body(doc, parent, 'PanTiltBracket', C_BRACKET)
    tail = 'TiltEncY - BracketT - TailL'
    s = Sk(b, 'PlateSketch', 'XY', 'PlateZ')
    s.ushape('0', '0', 'BrkHalfW', tail)
    pad(b, s, 'Plate', 'BracketT')
    s = Sk(b, 'UprightSketch', 'XZ', 'TiltEncY')
    s.ushape('0', 'Zt', 'BrkHalfW', 'PlateZ')
    pad(b, s, 'Upright', 'BracketT')                     # XZ normal is -Y -> pads toward -Y
    s = Sk(b, 'InnerFilletSketch', 'YZ', '-BrkHalfW')
    s.fillet('TiltEncY', 'PlateZ + BracketT', 'FilletR')
    pad(b, s, 'InnerFillet', '2 * BrkHalfW')
    for side, xoff in (('R', 'BrkHalfW - RibT'), ('L', '-BrkHalfW')):
        s = Sk(b, 'Gusset%sSketch' % side, 'YZ', xoff)
        y0 = 'TiltEncY - BracketT'
        z0 = 'PlateZ + BracketT'
        s.poly([(y0, z0), ('%s - GussetL' % y0, z0), (y0, '%s + GussetH' % z0)])
        pad(b, s, 'Gusset' + side, 'RibT')
    # RevB: drop arm (cable carrier for the pan service loop + pan end-stop dog)
    s = Sk(b, 'DropArmSketch', 'XY', 'ArmBotZ')
    s.poly(polar_rect('ArmR0', 'ArmR1', '-ArmW / 2', 'ArmW / 2', 'ArmAngle'))
    pad(b, s, 'DropArm', 'PlateZ - ArmBotZ + 0.5')
    s = Sk(b, 'ArmBridgeSketch', 'XY', 'PlateZ')
    s.poly(polar_rect('BrkHalfW - 1.5', 'ArmR1', '-ArmW / 2', 'ArmW / 2', 'ArmAngle'))
    pad(b, s, 'ArmBridge', 'BracketT')
    # RevB: FFC saddle clamp (P1 of the tilt FFC loop) below the camera
    zs = 'Zt - SaddleTopRel - SaddleH'
    s = Sk(b, 'SaddleBridgeSketch', 'XY', 'PlateZ')      # ties the post into the plate (plate edge is round)
    s.rect('-SaddleW / 2 - 0.5', 'BrkHalfW - 1.5', 'SaddleW / 2 + 0.5', 'BrkHalfW + 1.8')
    pad(b, s, 'FFCSaddleBridge', 'BracketT')
    s = Sk(b, 'SaddlePostSketch', 'XY', zs)
    s.rect('-SaddleW / 2 - 0.5', 'BrkHalfW', 'SaddleW / 2 + 0.5', 'BrkHalfW + 1.8')   # wider than the bar: no coplanar fuse
    pad(b, s, 'FFCSaddlePost', 'PlateZ + 0.5 - (%s)' % zs)
    s = Sk(b, 'SaddleBarSketch', 'XY', zs)
    s.rect('-SaddleW / 2', 'BrkHalfW + 1.0', 'SaddleW / 2', 'SaddleY1')
    pad(b, s, 'FFCSaddleBar', 'SaddleH')
    s = Sk(b, 'PadSupportSketch', 'XY', 'PlateZ + BracketT - PadSupT')
    s.rect('TiltPadX0 - 0.5', 'Yr', 'TiltPadX1 + 0.5', 'Yr + BracketT + 0.8')
    s.rect('-TiltPadX1 - 0.5', 'Yr', '-TiltPadX0 + 0.5', 'Yr + BracketT + 0.8')
    pad(b, s, 'TiltPadSupport', 'PadSupT')
    # RevB: tilt end-stop pads (TPU bumper recommended on top)
    s = Sk(b, 'TiltStopPadSketch', 'XY', 'PlateZ + BracketT')
    s.rect('TiltPadX0', 'Yr + TiltPadGap', 'TiltPadX1', 'Yr + BracketT + 0.8')
    s.rect('-TiltPadX1', 'Yr + TiltPadGap', '-TiltPadX0', 'Yr + BracketT + 0.8')
    pad(b, s, 'TiltStopPads', 'TiltPadH')
    s = Sk(b, 'PanRotorHolesSketch', 'XY', 'PlateZ')
    for k in range(4):
        x, y = polar('RotorPCD', 90 * k)
        s.circle(x, y, 'ClearM25')
    s.circle('0', '0', 'BrkCenterHoleD')
    for sx in (1, -1):
        cxs = '%d * TieSlotSpacing / 2' % sx
        cy = 'TiltEncY - BracketT - TailL / 2'
        s.rect('(%s) - TieSlotW / 2' % cxs, '(%s) - TieSlotL / 2' % cy,
               '(%s) + TieSlotW / 2' % cxs, '(%s) + TieSlotL / 2' % cy)
    pocket(b, s, 'PanRotorHoles', through=True, symmetric=True)
    s = Sk(b, 'TiltStatorHolesSketch', 'XZ', 'TiltEncY + FilletR + 0.5')
    for k in range(4):
        x, z = polar('StatorPCD', 45 + 90 * k)
        s.circle(x, 'Zt + ' + z, 'ClearM25')
    s.circle('0', 'Zt', 'UprightCenterHoleD')
    s.rect('-UprightWinW / 2', 'UprightWinZ0', 'UprightWinW / 2', 'UprightWinZ1')
    pocket(b, s, 'TiltStatorHoles', 'BracketT + FilletR + 2.5', reverse=True)
    s = Sk(b, 'UprightReliefSketch', 'XZ', 'TiltEncY')
    for k in range(4):
        x, z = polar('2 * CoverScrewR', 45 + 90 * k)
        s.circle(x, 'Zt + ' + z, 'CoverReliefD')
    pocket(b, s, 'CoverScrewReliefs', 'CoverReliefDepth', reverse=True)
    # RevB2 C2: join each cover-screw relief to its tilt-stator M2.5 hole (removes the 0.30 mm sliver)
    s = Sk(b, 'UprightReliefNotchSketch', 'XZ', 'TiltEncY')
    for k in range(4):
        a = '%d' % (45 + 90 * k)
        pts = []
        for r_, c_ in (('StatorPCD / 2', '-ReliefNotchW / 2'), ('CoverScrewR', '-ReliefNotchW / 2'),
                       ('CoverScrewR', 'ReliefNotchW / 2'), ('StatorPCD / 2', 'ReliefNotchW / 2')):
            pts.append(('(%s) * cos(%s * 1 deg) - (%s) * sin(%s * 1 deg)' % (r_, a, c_, a),
                        'Zt + (%s) * sin(%s * 1 deg) + (%s) * cos(%s * 1 deg)' % (r_, a, c_, a)))
        s.poly(pts)
    pocket(b, s, 'CoverReliefNotches001', 'CoverReliefDepth', reverse=True)
    # RevB1: root fillets of the drop arm (inner corner under the bridge; bridge -> plate rim)
    a = math.radians(P['ArmAngle'])
    u, t = V(math.cos(a), math.sin(a), 0), V(-math.sin(a), math.cos(a), 0)
    pz, hw = P['PlateZ'], P['ArmW'] / 2.0

    def pick_arm_root(e):
        if not _is_line(e):
            return False
        p0, p1 = _ends(e)
        return (abs(p0.z - pz) < 1e-3 and abs(p1.z - pz) < 1e-3 and abs(p0.dot(u) - P['ArmR0']) < 1e-3 and
                abs(p1.dot(u) - P['ArmR0']) < 1e-3 and abs(p0.dot(t)) <= hw + 1e-3 and abs(p1.dot(t)) <= hw + 1e-3)

    def pick_bridge_root(e):
        if not _is_line(e):
            return False
        p0, p1 = _ends(e)
        return (abs(p0.x - p1.x) < 1e-6 and abs(p0.y - p1.y) < 1e-6 and abs(abs(p1.z - p0.z) - P['BracketT']) < 1e-3 and
                abs(min(p0.z, p1.z) - pz) < 1e-3 and abs(abs(p0.dot(t)) - hw) < 1e-3 and
                p0.dot(u) < P['BrkHalfW'] + 0.5)
    _root_fillet(doc, b, 'ArmRootFillet', 'ArmRootFilletR', pick_arm_root)
    _root_fillet(doc, b, 'ArmBridgeFillets', 'ArmBridgeFilletR', pick_bridge_root)
    return b


def build_adapter(doc, parent):
    b = new_body(doc, parent, 'CameraAdapter', C_BRACKET)
    s = Sk(b, 'FlangeSketch', 'XZ', 'Yr')
    s.circle('0', '0', '2 * FlangeR')
    pad(b, s, 'Flange', 'BracketT', reverse=True)        # toward +Y
    # RevB: tilt end-stop dogs (radial lugs on the flange)
    s = Sk(b, 'TiltDogSketch', 'XZ', 'Yr')
    for a in ('TiltDogA1', 'TiltDogA2'):
        pts = []
        for r, side in (('TiltDogR0', -1), ('TiltDogR1', -1), ('TiltDogR1', 1), ('TiltDogR0', 1)):
            pts.append(('%s * cos(%s * 1 deg) %s TiltDogW / 2 * sin(%s * 1 deg)' % (r, a, '+' if side < 0 else '-', a),
                        '%s * sin(%s * 1 deg) %s TiltDogW / 2 * cos(%s * 1 deg)' % (r, a, '-' if side < 0 else '+', a)))
        s.poly(pts)
    pad(b, s, 'TiltStopDogs', 'BracketT', reverse=True)
    zb = 'CamTopZ - CamHoleX2 - SlotAdjust - BPMargin'
    zt = 'CamTopZ - CamHoleX1 + SlotAdjust + BPMargin'
    s = Sk(b, 'BackPlateSketch', 'YZ', 'BPFrontX')
    s.rect('Yr', zb, 'CamY + 0.5', zt)
    pad(b, s, 'BackPlate', 'BracketT', reverse=True)     # toward -X
    s = Sk(b, 'TrimBossSketch', 'YZ', 'BPFrontX - BracketT')
    s.circle('CamY - CamW / 2', 'TrimBossZ', 'TrimBossD')
    pad(b, s, 'BalanceTrimBoss', 'TrimBossL', reverse=True)
    s = Sk(b, 'TrimHoleSketch', 'YZ', 'BPFrontX - BracketT')
    s.circle('CamY - CamW / 2', 'TrimBossZ', 'TrimHoleD')
    pocket(b, s, 'BalanceTrimHole', through=True, symmetric=True)
    s = Sk(b, 'CameraSlotsSketch', 'YZ', 'BPFrontX')
    for hy in ('CamHoleY1', 'CamHoleY2'):
        for hx in ('CamHoleX1', 'CamHoleX2'):
            s.slotv('CamY - ' + hy, 'CamTopZ - ' + hx, '2 * SlotAdjust', 'ClearM2')
    pocket(b, s, 'CameraAdjustSlots', through=True, symmetric=True)
    s = Sk(b, 'RotorHolesSketch', 'XZ', 'Yr')
    for k in range(4):
        x, z = polar('RotorPCD', 90 * k)
        s.circle(x, z, 'ClearM25')
    s.circle('0', '0', 'AdapterCenterHoleD')
    pocket(b, s, 'RotorHoles', 'BracketT')      # RevB2 C5: exactly through the flange (B.1: through all, symmetric -> groove)
    return b


def add_dog_fillets(doc):
    """RevB1: root fillets of the tilt stop dogs (dog side faces -> flange rim), tilt-frame coordinates.
    Added after balancing: the balance loop changes the adapter topology (CamTopZ, Yr) and would
    invalidate the fillet's edge references."""
    b = doc.getObject('CameraAdapter')
    dogs = [math.radians(P['TiltDogA1']), math.radians(P['TiltDogA2'])]

    def pick_dog(e):
        if not _is_line(e):
            return False
        p0, p1 = _ends(e)
        if abs(p0.x - p1.x) > 1e-6 or abs(p0.z - p1.z) > 1e-6:
            return False
        if abs(min(p0.y, p1.y) - P['Yr']) > 1e-3 or abs(abs(p1.y - p0.y) - P['BracketT']) > 1e-3:
            return False
        if abs(math.hypot(p0.x, p0.z) - P['FlangeR']) > 1e-3:
            return False
        ang = math.atan2(p0.z, p0.x)
        return any(abs(math.atan2(math.sin(ang - d), math.cos(ang - d))) < math.radians(15) for d in dogs)
    f = _root_fillet(doc, b, 'TiltDogRootFillets', 'TiltDogFilletR', pick_dog)
    apply_body_colors(doc)
    return f


def import_camera(doc, parent):
    """Import the official CM3 STEP and merge it into one feature keeping colours."""
    import ImportGui
    tmp = App.newDocument('CamImportTmp')
    ImportGui.insert(CAMERA_STEP, tmp.Name)
    shapes, colors = [], []
    for o in tmp.Objects:
        if o.TypeId != 'Part::Feature' or o.Shape.isNull():
            continue
        sh = o.Shape.copy()
        sh.Placement = o.getGlobalPlacement()
        nf = len(sh.Faces)
        dc = []
        if HAVE_GUI and o.ViewObject is not None:
            dc = list(o.ViewObject.DiffuseColor)
        if len(dc) != nf:
            c = dc[0] if dc else (0.5, 0.5, 0.5, 0.0)
            dc = [c] * nf
        shapes.append(sh)
        colors.extend(dc)
    App.closeDocument(tmp.Name)
    comp = Part.makeCompound(shapes)
    cam = doc.addObject('Part::Feature', 'Camera')
    cam.Label = 'Camera_RPi_CM3_std'
    cam.Shape = comp
    parent.addObject(cam)
    if HAVE_GUI:
        try:
            cam.ViewObject.DiffuseColor = colors
        except Exception:
            pass
    App.setActiveDocument(doc.Name)
    return cam


def make_camera_envelope(doc, cam, parent, min_vol=0.05):
    """Conservative, light-weight collision proxy of the camera: the axis-aligned
    bounding box (in STEP coordinates) of every camera solid larger than min_vol."""
    s = cam.Shape.copy()
    s.Placement = App.Placement()
    boxes = []
    for so in s.Solids:
        if so.Volume < min_vol:
            continue
        bb = so.BoundBox
        boxes.append(Part.makeBox(max(bb.XLength, 0.01), max(bb.YLength, 0.01), max(bb.ZLength, 0.01),
                                  V(bb.XMin, bb.YMin, bb.ZMin)))
    env = doc.addObject('Part::Feature', 'Camera_Envelope')
    env.Shape = Part.makeCompound(boxes)
    parent.addObject(env)
    if HAVE_GUI:
        env.ViewObject.Visibility = False
    return env


def make_fov_shape(length=150.0):
    """Viewing frustum in STEP coordinates (apex at lens front centre)."""
    hx = math.radians(P['CamVFOV'] / 2.0)   # vertical FOV along STEP x
    hy = math.radians(P['CamHFOV'] / 2.0)   # horizontal FOV along STEP y
    ax, ay = STEP_LENS_CENTER
    apex = V(ax, ay, STEP_LENS_FRONT_Z)
    z = STEP_LENS_FRONT_Z - length
    dx, dy = length * math.tan(hx), length * math.tan(hy)
    c = [V(ax - dx, ay - dy, z), V(ax + dx, ay - dy, z), V(ax + dx, ay + dy, z), V(ax - dx, ay + dy, z)]
    faces = [Part.Face(Part.makePolygon([c[0], c[1], c[2], c[3], c[0]]))]
    for i in range(4):
        faces.append(Part.Face(Part.makePolygon([apex, c[i], c[(i + 1) % 4], apex])))
    return Part.makeSolid(Part.makeShell(faces))


# ----------------------------------------------------------------------------
# RevB hardware (catalogue-nominal geometry, simplified: heads as cylinders,
# threads at nominal major diameter).  Masses = volume x density.
# ----------------------------------------------------------------------------
HW_SPECS = {
    # name: (description, d, L, dk, k)
    'M2.5x6_ISO7380': ('M2.5 x 6 button head ISO 7380 (hex 1.5)', 2.5, 6.0, 4.7, 1.3),
    'M2x6_DIN7985': ('M2 x 6 pan head DIN 7985 / ISO 7045 (PH1)', 2.0, 6.0, 4.0, 1.6),
    'M2x3_DIN7985': ('M2 x 3 pan head DIN 7985 / ISO 7045 (PH1)', 2.0, 3.0, 4.0, 1.6),
    'M3x12_ISO7380': ('M3 x 12 button head ISO 7380 (hex 2.0)', 3.0, 12.0, 5.7, 1.65),
}
HW = {}            # object name -> dict(kind, density alias, partners)
INS = {            # local +Z (shank direction) -> insertion direction
    '+Z': App.Rotation(), '-Z': App.Rotation(V(1, 0, 0), 180),
    '+Y': App.Rotation(V(1, 0, 0), -90), '-Y': App.Rotation(V(1, 0, 0), 90),
    '+X': App.Rotation(V(0, 1, 0), 90), '-X': App.Rotation(V(0, 1, 0), -90),
}
PAIR_TOL = {}      # frozenset(pair) -> tolerated overlap volume [mm^3] for designed contacts


def shp_screw(spec, under_head=0.0):
    d, L, dk, k = HW_SPECS[spec][1:]
    head = Part.makeCylinder(dk / 2.0, k, V(0, 0, -k - under_head))
    shank = Part.makeCylinder(d / 2.0, L, V(0, 0, -under_head))
    return head.fuse(shank).removeSplitter()


def shp_washer(d1=2.2, d2=5.0, h=0.3):
    return Part.makeCylinder(d2 / 2.0, h, V(0, 0, -h)).cut(Part.makeCylinder(d1 / 2.0, h, V(0, 0, -h)))


def shp_hex(af, L, d_hole, z0=0.0):
    R = af / math.sqrt(3.0)
    pts = [V(R * math.cos(math.radians(30 + 60 * i)), R * math.sin(math.radians(30 + 60 * i)), z0) for i in range(6)]
    face = Part.Face(Part.makePolygon(pts + [pts[0]]))
    prism = face.extrude(V(0, 0, L))
    return prism.cut(Part.makeCylinder(d_hole / 2.0, L, V(0, 0, z0)))


def add_hw(doc, parent, name, shape, kind, density, x, y, z, ins, partners, color=(0.62, 0.62, 0.66), tol=None):
    o = doc.addObject('Part::Feature', name)
    o.Shape = shape
    parent.addObject(o)
    place_expr(o, x, y, z, rot=INS[ins])
    set_color(o, color)
    HW[name] = dict(kind=kind, density=density, partners=partners)
    for pn in partners:
        PAIR_TOL[frozenset((name, pn))] = tol if tol is not None else 0.5
    return o


def build_hardware(doc, root, pan_stage, tilt_stage):
    P_ = P
    st, br = 'SteelDensity', 'BrassDensity'
    for k in range(4):
        x, y = polar('StatorPCD', 45 + 90 * k)
        add_hw(doc, root, 'HW_PanStatorScrew%d' % k, shp_screw('M2.5x6_ISO7380'), 'M2.5x6_ISO7380', st,
               x, y, 'BaseH - BaseDeckT - Explode', '+Z', ['Base', 'PanMotor_EncoderHousing'])
        x, y = polar('RotorPCD', 90 * k)
        add_hw(doc, pan_stage, 'HW_PanRotorScrew%d' % k, shp_screw('M2.5x6_ISO7380'), 'M2.5x6_ISO7380', st,
               x, y, 'PlateZ + BracketT + Explode', '-Z', ['PanTiltBracket', 'PanMotor_Rotor'])
        x, z = polar('StatorPCD', 45 + 90 * k)
        add_hw(doc, pan_stage, 'HW_TiltStatorScrew%d' % k, shp_screw('M2.5x6_ISO7380'), 'M2.5x6_ISO7380', st,
               x, 'TiltEncY - BracketT', 'Zt + %s + Explode' % z, '+Y', ['PanTiltBracket', 'TiltMotor_EncoderHousing'])
        x, z = polar('RotorPCD', 90 * k)
        add_hw(doc, tilt_stage, 'HW_AdapterScrew%d' % k, shp_screw('M2.5x6_ISO7380'), 'M2.5x6_ISO7380', st,
               x, 'Yr + BracketT + 2 * Explode', z, '-Y', ['CameraAdapter', 'TiltMotor_Rotor'])
    k = 0
    for hy in ('CamHoleY1', 'CamHoleY2'):
        for hx in ('CamHoleX1', 'CamHoleX2'):
            y = 'CamY - %s + 2 * Explode' % hy
            z = 'CamTopZ - %s' % hx
            add_hw(doc, tilt_stage, 'HW_Standoff%d' % k, shp_hex(P_['StandoffAF'], P_['StandoffH'], 2.0),
                   'M2x5_FF_standoff', br, 'BPFrontX + 0.75 * Explode', y, z, '+X',
                   ['CameraAdapter', 'Camera_Envelope', 'HW_RearScrew%d' % k, 'HW_FrontScrew%d' % k],
                   color=C_BRASS)
            add_hw(doc, tilt_stage, 'HW_RearWasher%d' % k, shp_washer(), 'M2_washer_5x0.3', st,
                   'BPFrontX - BracketT', y, z, '+X', ['CameraAdapter', 'HW_RearScrew%d' % k])
            add_hw(doc, tilt_stage, 'HW_RearScrew%d' % k, shp_screw('M2x6_DIN7985'), 'M2x6_DIN7985', st,
                   'BPFrontX - BracketT - WasherT', y, z, '+X', ['HW_Standoff%d' % k, 'CameraAdapter'])
            add_hw(doc, tilt_stage, 'HW_FrontScrew%d' % k, shp_screw('M2x3_DIN7985'), 'M2x3_DIN7985', st,
                   'CamX + CamPCBT + 1.5 * Explode', y, z, '-X', ['HW_Standoff%d' % k, 'Camera_Envelope'], tol=3.0)
            k += 1
    nuts = int(round(P_['TrimNuts']))
    trim = shp_screw('M3x12_ISO7380', under_head=nuts * 2.4)
    for i in range(nuts):
        trim = trim.fuse(shp_hex(5.5, 2.4, 3.0, z0=-(i + 1) * 2.4))
    add_hw(doc, tilt_stage, 'HW_TrimScrew', trim.removeSplitter(), 'M3x12_ISO7380+%dxM3nut' % nuts, st,
           'BPFrontX - BracketT - TrimBossL', 'CamY - CamW / 2 + 2 * Explode', 'TrimBossZ', '+X',
           ['CameraAdapter'], tol=40.0)   # self-tapping into the 2.5 mm pilot: designed overlap


# ----------------------------------------------------------------------------
# RevB1: cable accessories and cable proxies (CB_*), rebuilt from the parameters
# ----------------------------------------------------------------------------
C_TIE = (0.93, 0.93, 0.88)
C_LEADS = (0.75, 0.15, 0.15)
C_TAPE = (0.85, 0.85, 0.95)
# name: (stage, density alias or None for a keep-out, designed contacts {partner: tolerated overlap mm^3}, colour)
CB_RULES = {
    'CB_PTFETape': ('stationary', 'PTFEDensity', {'Base': 0.5}, C_TAPE),
    'CB_TieTail': ('pan', 'NylonDensity', {'PanTiltBracket': 1.0, 'TiltMotor_PlugKeepout': 5.0}, C_TIE),
    'CB_SpliceKeepout': ('pan', None, {'PanTiltBracket': 0.5}, C_KEEPOUT),
    'CB_LeadsArm': ('pan', 'CableDensity', {'PanTiltBracket': 0.5, 'CB_TieArmUpper': 1.0, 'CB_TieArmLower': 1.0},
                    C_LEADS),
    'CB_TieArmUpper': ('pan', 'NylonDensity', {'PanTiltBracket': 1.0, 'CB_LeadsArm': 1.0}, C_TIE),
    'CB_TieArmLower': ('pan', 'NylonDensity', {'PanTiltBracket': 1.0, 'CB_LeadsArm': 1.0}, C_TIE),
    'CB_SaddleTape': ('pan', 'PolyimideDensity', {'CB_FFCTransfer': 0.5, 'PanTiltBracket': 0.5}, C_TAPE),
    'CB_FFCTransfer': ('pan', 'CableDensity', {'PanTiltBracket': 0.5, 'CB_SaddleTape': 0.5, 'CB_FFCDrop': 0.5}, C_FFC),
    'CB_FFCDrop': ('pan', 'CableDensity', {'CB_FFCTransfer': 0.5}, C_FFC),
}


def _pbox(r0, r1, t0, t1, z0, z1, ang_deg):
    """Prism with a polar-aligned rectangular section (radial r0..r1, tangential t0..t1) at ang_deg.
    The rotation is built into the geometry (object placements are expression-driven)."""
    c, s_ = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
    pts = [V(r * c - t * s_, r * s_ + t * c, z0) for r, t in ((r0, t0), (r1, t0), (r1, t1), (r0, t1))]
    return Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, z1 - z0))


def _pring(outer, inner, z0, z1, ang_deg):
    """Rectangular strap ring in polar-aligned coordinates: outer/inner = (r0, r1, t0, t1)."""
    return _pbox(outer[0], outer[1], outer[2], outer[3], z0, z1, ang_deg).cut(
        _pbox(inner[0], inner[1], inner[2], inner[3], z0, z1, ang_deg))


def _xz_ring(xo, zo, xi, zi, y0, w):
    """Strap ring in the XZ plane, width w along Y: xo/zo outer (min, max), xi/zi inner."""
    o = Part.makeBox(xo[1] - xo[0], w, zo[1] - zo[0], V(xo[0], y0, zo[0]))
    i = Part.makeBox(xi[1] - xi[0], w, zi[1] - zi[0], V(xi[0], y0, zi[0]))
    return o.cut(i)


def ffc_band():
    yc = P['CamY'] - P['CamW'] / 2.0
    return yc - P['FFCW'] / 2.0, yc + P['FFCW'] / 2.0


def saddle_top_z():
    return P['Zt'] - P['SaddleTopRel']


def cb_shapes():
    """All CB_ shapes in their stage frame (pan stage frame = world at PanAngle 0)."""
    sh = {}
    r_in = P['ChanRIn']
    z0 = P['BaseFlangeT'] + 1.0
    sh['CB_PTFETape'] = Part.makeCylinder(r_in + P['PTFET'], P['PTFEW'], V(0, 0, z0)).cut(
        Part.makeCylinder(r_in, P['PTFEW'], V(0, 0, z0)))
    # tail tie through the two plate slots (loop in the XZ plane)
    yc = P['TiltEncY'] - P['BracketT'] - P['TailL'] / 2.0
    xs, tt, pz = P['TieSlotSpacing'] / 2.0, P['TieT'], P['PlateZ']
    ztop = pz + P['BracketT'] + P['TailTieGap']
    sh['CB_TieTail'] = _xz_ring((-xs - tt / 2, xs + tt / 2), (pz - tt, ztop + tt), (-xs + tt / 2, xs - tt / 2),
                                (pz, ztop), yc - P['TieW'] / 2.0, P['TieW'])
    ya, yb = P['TiltEncY'] - P['BracketT'] - P['TailL'] + 0.3, P['TiltEncY'] - P['BracketT'] - 0.3
    xa, xb = -(P['BrkHalfW'] - P['RibT']) + 0.2, -(xs + P['TieSlotW'] / 2.0) - 0.4
    sh['CB_SpliceKeepout'] = Part.makeBox(xb - xa, yb - ya, P['SpliceH'], V(xa, ya, pz + P['BracketT']))
    # tilt leads on the drop arm's outer face + 2 ties around arm and bundle
    a, r0, r1, st = P['ArmAngle'], P['ArmR0'], P['ArmR1'], P['LeadStackT']
    hw = max(P['ArmW'], P['LeadBundleW']) / 2.0
    sh['CB_LeadsArm'] = _pbox(r1, r1 + st, -P['LeadBundleW'] / 2.0, P['LeadBundleW'] / 2.0, P['ArmBotZ'], pz, a)
    for nm, zc in (('CB_TieArmLower', P['ArmTieZ0']), ('CB_TieArmUpper', P['ArmTieZ1'])):
        sh[nm] = _pring((r0 - tt, r1 + st + tt, -hw - tt, hw + tt), (r0, r1 + st, -hw, hw),
                        zc - P['TieW'] / 2.0, zc + P['TieW'] / 2.0, a)
    # FFC: on the saddle top (clamped by a tie), transfer / 45-deg fold region, drop sheet to the channel
    y0, y1 = ffc_band()
    zt, sw = saddle_top_z(), P['SaddleW'] / 2.0
    # the FFC crosses the bar, so a tie cannot clamp it: bonded (double-sided tape) + polyimide tape over it
    sh['CB_SaddleTape'] = Part.makeBox(2 * sw, y1 - y0 + 0.8, P['TapeT'], V(-sw, y0 - 0.4, zt + P['FFCT']))
    sh['CB_FFCTransfer'] = Part.makeBox(sw - P['FFCTransferX0'], y1 - y0, P['FFCT'], V(P['FFCTransferX0'], y0, zt))
    sh['CB_FFCDrop'] = _pbox(P['FFCDropR'], P['FFCDropR'] + P['FFCT'], -P['FFCW'] / 2.0, P['FFCW'] / 2.0,
                             P['BaseFlangeT'] + 0.5, zt, P['FFCDropAngle'])
    return sh


def build_cable_accessories(doc, root, pan_stage):
    for name, (stage, dens, partners, col) in CB_RULES.items():
        o = doc.addObject('Part::Feature', name)
        (root if stage == 'stationary' else pan_stage).addObject(o)
        place_expr(o, '0', '0', '-Explode' if stage == 'stationary' else 'Explode')
        set_color(o, col, 60 if dens is None else (30 if name == 'CB_PTFETape' else 0))
    update_cable_accessories(doc)


def update_cable_accessories(doc):
    for name, shape in cb_shapes().items():
        o = doc.getObject(name)
        if o is not None:
            o.Shape = shape
    doc.recompute()


def build(doc):
    sh = make_params(doc)
    doc.recompute()
    solve_tilt_dogs(doc)
    doc.recompute()
    root = doc.addObject('App::Part', 'PanTiltAssembly')

    # --- stationary side
    base = build_base(doc, root)
    place_expr(base, '0', '0', '-Explode')
    pan_stage = doc.addObject('App::Part', 'PanStage')
    root.addObject(pan_stage)
    place_expr(pan_stage, '0', '0', '0', rot_axis=(0, 0, 1), rot_angle='PanAngle')
    pstat, prot, pkeep = build_motor(doc, root, 'PanMotor', pan_stage)
    place_expr(pstat, '0', '0', 'BaseH')
    place_expr(prot, '0', '0', 'BaseH')

    pan_axis = doc.addObject('Part::Line', 'PanAxis')
    root.addObject(pan_axis)
    for prop, e in (('X1', '0'), ('Y1', '0'), ('Z1', '-10'), ('X2', '0'), ('Y2', '0'), ('Z2', 'Zt + MotorD / 2 + 15')):
        pan_axis.setExpression(prop, fx(e))
    set_color(pan_axis, C_PAN_AXIS)
    if HAVE_GUI:
        pan_axis.ViewObject.LineColor = C_PAN_AXIS
        pan_axis.ViewObject.LineWidth = 3

    # --- pan stage
    brk = build_bracket(doc, pan_stage)
    place_expr(brk, '0', '0', 'Explode')
    tilt_stage = doc.addObject('App::Part', 'TiltStage')
    pan_stage.addObject(tilt_stage)
    place_expr(tilt_stage, '0', '0', 'Zt + Explode', rot_axis=(0, -1, 0), rot_angle='TiltAngle')
    tstat, trot, tkeep = build_motor(doc, pan_stage, 'TiltMotor', tilt_stage)
    place_expr(tstat, '0', 'TiltEncY + Explode', 'Zt + Explode', rot=R_TILT_MOTOR)
    place_expr(trot, '0', 'TiltEncY + Explode', '0', rot=R_TILT_MOTOR)

    tilt_axis = doc.addObject('Part::Line', 'TiltAxis')
    pan_stage.addObject(tilt_axis)
    for prop, e in (('X1', '0'), ('Y1', 'TiltEncY - BracketT - 12'), ('Z1', 'Zt + Explode'),
                    ('X2', '0'), ('Y2', 'CamY + 12 + 2 * Explode'), ('Z2', 'Zt + Explode')):
        tilt_axis.setExpression(prop, fx(e))
    if HAVE_GUI:
        tilt_axis.ViewObject.LineColor = C_TILT_AXIS
        tilt_axis.ViewObject.LineWidth = 3

    # --- tilt stage
    adp = build_adapter(doc, tilt_stage)
    place_expr(adp, '0', '2 * Explode', '0')
    cam = import_camera(doc, tilt_stage)
    place_expr(cam, 'CamX + 1.5 * Explode', 'CamY + 2 * Explode', 'CamTopZ', rot=R_CAM)
    env = make_camera_envelope(doc, cam, tilt_stage)
    place_expr(env, 'CamX + 1.5 * Explode', 'CamY + 2 * Explode', 'CamTopZ', rot=R_CAM)

    build_hardware(doc, root, pan_stage, tilt_stage)
    build_cable_accessories(doc, root, pan_stage)

    fov = doc.addObject('Part::Feature', 'Camera_FOV')
    fov.Shape = make_fov_shape()
    tilt_stage.addObject(fov)
    place_expr(fov, 'CamX + 1.5 * Explode', 'CamY + 2 * Explode', 'CamTopZ', rot=R_CAM)
    set_color(fov, C_FOV, 85)
    if HAVE_GUI:
        fov.ViewObject.Visibility = False

    doc.recompute()
    apply_body_colors(doc)
    return doc


# ----------------------------------------------------------------------------
# Geometry utilities
# ----------------------------------------------------------------------------
def gshape(o):
    s = o.Shape.copy()
    s.Placement = o.getGlobalPlacement()
    return s


def shape_cg(s):
    sols = s.Solids
    vol = sum(x.Volume for x in sols)
    c = V(0, 0, 0)
    for x in sols:
        c += x.CenterOfMass * x.Volume
    return c * (1.0 / vol)


def camera_solids(doc, min_vol=0.05):
    cam = gshape(doc.getObject('Camera'))      # sub-solids inherit the global location
    sols = [so for so in cam.Solids if so.Volume > min_vol]
    return Part.makeCompound(sols)


def set_angles(doc, pan, tilt):
    set_param(doc, 'PanAngle', pan)
    set_param(doc, 'TiltAngle', tilt)
    doc.recompute()


# ----------------------------------------------------------------------------
# End stops (2-D, exact for the prismatic dog / block geometry)
# ----------------------------------------------------------------------------
def _poly_overlap(A, B):
    """Separating-axis test for two convex polygons [(x, y), ...]."""
    for poly in (A, B):
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            nx, ny = y2 - y1, x1 - x2
            a = [nx * x + ny * y for x, y in A]
            b = [nx * x + ny * y for x, y in B]
            if max(a) < min(b) - 1e-9 or max(b) < min(a) - 1e-9:
                return False
    return True


def _rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _rot2(pts, deg):
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(c * x - s_ * y, s_ * x + c * y) for x, y in pts]


def tilt_dog_poly(a_deg):
    """Dog outline in the XZ plane of the tilt frame (origin on tilt axis), dog centre-line at a_deg."""
    a = math.radians(a_deg)
    w = P['TiltDogW'] / 2.0
    pts = []
    for r, side in ((P['TiltDogR0'], -1), (P['TiltDogR1'], -1), (P['TiltDogR1'], 1), (P['TiltDogR0'], 1)):
        pts.append((r * math.cos(a) - side * w * math.sin(a), r * math.sin(a) + side * w * math.cos(a)))
    return pts


def tilt_pad_polys():
    z0 = -(P['Zt'] - P['PlateZ'] - P['BracketT'])
    z1 = z0 + P['TiltPadH']
    return [_rect(P['TiltPadX0'], z0, P['TiltPadX1'], z1), _rect(-P['TiltPadX1'], z0, -P['TiltPadX0'], z1)]


def _first_contact(poly_at, start, direction, obstacles, step=0.02, span=360.0):
    t = 0.0
    while t <= span:
        if any(_poly_overlap(poly_at(start + direction * t), ob) for ob in obstacles):
            return start + direction * t
        t += step
    return None


def solve_tilt_dogs(doc):
    """Place the two tilt dogs so that they touch the pads at exactly +/- TiltStopTarget."""
    pads = tilt_pad_polys()
    tgt = P['TiltStopTarget']
    c1 = _first_contact(tilt_dog_poly, 180.0, +1, pads)       # dog 1 moves CCW (+tilt) into the rear pad
    c2 = _first_contact(tilt_dog_poly, 360.0, -1, pads)       # dog 2 moves CW (-tilt) into the front pad
    a1, a2 = c1 - tgt, (c2 + tgt) % 360.0
    set_param(doc, 'TiltDogA1', round(a1, 3))
    set_param(doc, 'TiltDogA2', round(a2, 3))
    return dict(contact_abs_deg=(c1, c2), TiltDogA1=a1, TiltDogA2=a2)


def tilt_stop_angles():
    """Tilt angles at which either dog first touches a pad (from 0 in both directions)."""
    pads = tilt_pad_polys()
    res = {}
    for sgn in (+1, -1):
        hits = []
        for a in (P['TiltDogA1'], P['TiltDogA2']):
            c = _first_contact(lambda t, a=a: tilt_dog_poly(a + t), 0.0, sgn, pads, step=0.01, span=200.0)
            if c is not None:
                hits.append(c)
        res['+' if sgn > 0 else '-'] = min(hits, key=abs) if hits else None
    return res


def pan_stop_angles():
    """Pan angles at which the drop arm touches the stop block (XY plane)."""
    arm = _rot2(_rect(P['ArmR0'], -P['ArmW'] / 2, P['ArmR1'], P['ArmW'] / 2), P['ArmAngle'])
    blk = _rot2(_rect(P['PanStopR0'], -P['PanStopW'] / 2, P['PanStopR1'], P['PanStopW'] / 2), P['ArmAngle'] - 180)
    res = {}
    for sgn in (+1, -1):
        res['+' if sgn > 0 else '-'] = _first_contact(lambda t: _rot2(arm, t), 0.0, sgn, [blk],
                                                      step=0.01, span=360.0)
    return res


# ----------------------------------------------------------------------------
# Mass properties (RevB: PETG bodies, fasteners, standoffs, motors, camera)
# ----------------------------------------------------------------------------
PETG_BODIES = ('Base', 'PanTiltBracket', 'CameraAdapter')


def hw_density(name):
    return (P['BrassDensity'] if name.startswith('HW_Standoff') else P['SteelDensity']) * 1e-3


def stage_of(o):
    p = o.getParentGeoFeatureGroup()
    while p is not None:
        if p.Name == 'TiltStage':
            return 'tilt'
        if p.Name == 'PanStage':
            return 'pan'
        p = p.getParentGeoFeatureGroup()
    return 'stationary'


def hw_names(doc):
    return [o.Name for o in doc.Objects if o.Name.startswith('HW_') and
            not (o.Name == 'HW_TrimScrew' and P.get('TrimFitted', 1) < 0.5)]


def cb_names(doc):
    return [o.Name for o in doc.Objects if o.Name in CB_RULES]


def mass_props(doc, cam_mass=None, fill=None, density=None):
    """Masses (g) and global CGs (mm) of all components. Optional overrides for sensitivity runs."""
    fill = P['PrintFill'] if fill is None else fill
    density = P['PETGDensity'] if density is None else density
    cam_mass = P['CamMass'] if cam_mass is None else cam_mass
    out = {}
    for n in PETG_BODIES:
        s = gshape(doc.getObject(n))
        rho = density * 1e-3 * fill
        out[n] = dict(mass=s.Volume * rho, cg=shape_cg(s), parts=list(s.Solids), rho=rho, volume=s.Volume,
                      stage=stage_of(doc.getObject(n)))
    for n in hw_names(doc):
        s = gshape(doc.getObject(n))
        rho = hw_density(n)
        out[n] = dict(mass=s.Volume * rho, cg=shape_cg(s), parts=list(s.Solids), rho=rho, volume=s.Volume,
                      stage=stage_of(doc.getObject(n)))
    for n in cb_names(doc):
        dens = CB_RULES[n][1]
        if dens is None:
            continue
        s = gshape(doc.getObject(n))
        rho = P[dens] * 1e-3
        out[n] = dict(mass=s.Volume * rho, cg=shape_cg(s), parts=list(s.Solids), rho=rho, volume=s.Volume,
                      stage=stage_of(doc.getObject(n)))
    for m in ('PanMotor', 'TiltMotor'):
        shapes = [gshape(doc.getObject(m + x)) for x in ('_EncoderHousing', '_Stator', '_Rotor')]
        vol = sum(s.Volume for s in shapes)
        cg = V(0, 0, 0)
        for s in shapes:
            cg += shape_cg(s) * s.Volume
        out[m] = dict(mass=P['MotorMass'], cg=cg * (1.0 / vol), parts=shapes, rho=P['MotorMass'] / vol,
                      volume=vol, stage='motor')
    cs = camera_solids(doc, 0.0)
    vol = sum(s.Volume for s in cs.Solids)
    cg = V(0, 0, 0)
    for s in cs.Solids:
        cg += s.CenterOfMass * s.Volume
    out['Camera'] = dict(mass=cam_mass, cg=cg * (1.0 / vol), parts=list(cs.Solids), rho=cam_mass / vol,
                         volume=vol, stage='tilt')
    return out


def tilt_payload_names(mp):
    return [n for n, d in mp.items() if d['stage'] == 'tilt']


def pan_payload_names(mp):
    return [n for n, d in mp.items() if d['stage'] in ('pan', 'tilt')] + ['TiltMotor']


def combined_cg(mp, names):
    m = sum(mp[n]['mass'] for n in names)
    c = V(0, 0, 0)
    for n in names:
        c += mp[n]['cg'] * mp[n]['mass']
    return m, c * (1.0 / m)


def inertia_about(mp, names, point, axis):
    """Mass moment of inertia (g mm^2) of components about an axis (uniform density per component)."""
    axis = V(axis).normalize()
    total = 0.0
    for n in names:
        d = mp[n]
        for s in d['parts']:
            sols = s.Solids if s.ShapeType in ('Compound', 'CompSolid') else [s]
            for so in sols:
                if so.Volume < 1e-9:
                    continue
                M = so.MatrixOfInertia
                Iu = (axis.x * (M.A11 * axis.x + M.A12 * axis.y + M.A13 * axis.z) +
                      axis.y * (M.A21 * axis.x + M.A22 * axis.y + M.A23 * axis.z) +
                      axis.z * (M.A31 * axis.x + M.A32 * axis.y + M.A33 * axis.z))
                r = so.CenterOfMass - point
                dperp = (r - axis * r.dot(axis)).Length
                total += Iu * d['rho'] + so.Volume * d['rho'] * dperp ** 2
    return total


def tilt_frame(doc):
    return doc.getObject('TiltStage').getGlobalPlacement()


def tilt_frame_cg(doc, mp, names):
    m, c = combined_cg(mp, names)
    return m, tilt_frame(doc).inverse().multVec(c)


def update_trim(doc):
    """Rebuild the trim screw shape after TrimNuts / TrimFitted changed."""
    o = doc.getObject('HW_TrimScrew')
    if HAVE_GUI and o.ViewObject is not None:
        o.ViewObject.Visibility = P['TrimFitted'] > 0.5
    nuts = int(round(P['TrimNuts']))
    trim = shp_screw('M3x12_ISO7380', under_head=nuts * 2.4)
    for i in range(nuts):
        trim = trim.fuse(shp_hex(5.5, 2.4, 3.0, z0=-(i + 1) * 2.4))
    o.Shape = trim.removeSplitter()
    doc.recompute()


def balance(doc, iterations=6):
    """Tilt: CamTopZ (nominal slot position) -> payload CG on the axis in Z; trim nuts (0..3) -> best X.
    Pan: TiltEncY -> CG of the rotating upper assembly on the pan axis."""
    log = []
    _balance_zy(doc, iterations, log)
    best = None
    for fitted, n_ in ((0, 0), (1, 0), (1, 1), (1, 2), (1, 3)):
        set_param(doc, 'TrimFitted', fitted)
        set_param(doc, 'TrimNuts', n_)
        update_trim(doc)
        mp = mass_props(doc)
        mt, ct = tilt_frame_cg(doc, mp, tilt_payload_names(mp))
        if best is None or abs(ct.x) < best[2]:
            best = (fitted, n_, abs(ct.x), ct.x)
    set_param(doc, 'TrimFitted', best[0])
    set_param(doc, 'TrimNuts', best[1])
    update_trim(doc)
    log.append(dict(trim_fitted=best[0], trim_nuts=best[1], residual_x_before_rebalance=best[3]))
    _balance_zy(doc, iterations, log)
    doc.recompute()
    update_cable_accessories(doc)
    return log


def _balance_zy(doc, iterations, log):
    for it in range(iterations):
        doc.recompute()
        mp = mass_props(doc)
        tn = tilt_payload_names(mp)
        mt, ct = tilt_frame_cg(doc, mp, tn)
        moving = sum(mp[n]['mass'] for n in tn
                     if n == 'Camera' or n.startswith(('HW_Standoff', 'HW_Rear', 'HW_Front')))
        dz = -ct.z * mt / (moving + 0.6 * mp['CameraAdapter']['mass'])
        pn = pan_payload_names(mp)
        mpn, cp = combined_cg(mp, pn)
        dy = -cp.y * mpn / (mpn - 0.5 * mp['PanTiltBracket']['mass'])
        log.append(dict(it=it, tilt_cg_tiltframe=(ct.x, ct.y, ct.z), pan_cg=(cp.x, cp.y, cp.z),
                        CamTopZ=P['CamTopZ'], TiltEncY=P['TiltEncY'], TrimNuts=P['TrimNuts']))
        if abs(ct.z) < 0.02 and abs(cp.y) < 0.05:
            break
        set_param(doc, 'CamTopZ', round(P['CamTopZ'] + dz, 2))
        set_param(doc, 'TiltEncY', round(P['TiltEncY'] + dy, 2))
        solve_tilt_dogs(doc)
        update_cable_accessories(doc)


# ----------------------------------------------------------------------------
# Verification: physical objects, designed contacts, robust pair checks
# ----------------------------------------------------------------------------
EXCLUDE_PHYS = ('Camera', 'Camera_FOV')
BODY_CONTACTS = {frozenset(p) for p in [
    ('Base', 'PanMotor_EncoderHousing'), ('PanMotor_EncoderHousing', 'PanMotor_Stator'),
    ('PanMotor_EncoderHousing', 'PanMotor_PlugKeepout'), ('PanMotor_Rotor', 'PanTiltBracket'),
    ('PanTiltBracket', 'TiltMotor_EncoderHousing'), ('TiltMotor_EncoderHousing', 'TiltMotor_Stator'),
    ('TiltMotor_EncoderHousing', 'TiltMotor_PlugKeepout'), ('TiltMotor_Rotor', 'CameraAdapter'),
]}
MOTOR_INTERNAL = {frozenset(('PanMotor_Stator', 'PanMotor_Rotor')),
                  frozenset(('TiltMotor_Stator', 'TiltMotor_Rotor'))}   # 0.4 mm motor air gap (vendor)
VIRTUAL = ('PanMotor_PlugKeepout', 'TiltMotor_PlugKeepout', 'CB_SpliceKeepout')
TOUCH_TOL = 1e-4        # mm: distance below which non-contact parts are considered touching
COMMON_TOL = 1e-3       # mm^3


def hw_partner_rules(name):
    """Designed contacts of a fastener: {partner: tolerated overlap volume mm^3}."""
    k = name[-1]
    if name.startswith('HW_PanStatorScrew'):
        return {'Base': 0.5, 'PanMotor_EncoderHousing': 0.5}
    if name.startswith('HW_PanRotorScrew'):
        return {'PanTiltBracket': 0.5, 'PanMotor_Rotor': 0.5}
    if name.startswith('HW_TiltStatorScrew'):
        return {'PanTiltBracket': 0.5, 'TiltMotor_EncoderHousing': 0.5}
    if name.startswith('HW_AdapterScrew'):
        return {'CameraAdapter': 0.5, 'TiltMotor_Rotor': 0.5}
    if name.startswith('HW_Standoff'):
        return {'CameraAdapter': 0.5, 'Camera_Envelope': 0.5, 'HW_RearScrew' + k: 0.5, 'HW_FrontScrew' + k: 0.5}
    if name.startswith('HW_RearWasher'):
        return {'CameraAdapter': 0.5, 'HW_RearScrew' + k: 0.5}
    if name.startswith('HW_RearScrew'):
        return {'HW_Standoff' + k: 0.5, 'HW_RearWasher' + k: 0.5}
    if name.startswith('HW_FrontScrew'):
        return {'HW_Standoff' + k: 0.5, 'Camera_Envelope': 3.0}    # shank through the PCB box of the proxy
    if name.startswith('HW_TrimScrew'):
        return {'CameraAdapter': 40.0}                               # self-tapping into the 2.5 mm pilot
    return {}


def contact_tol(a, b):
    """None if (a, b) is not a designed contact, else the tolerated overlap volume."""
    if frozenset((a, b)) in BODY_CONTACTS:
        return 0.5
    for x, y in ((a, b), (b, a)):
        r = hw_partner_rules(x)
        if y in r:
            return r[y]
        if x in CB_RULES and y in CB_RULES[x][2]:
            return CB_RULES[x][2][y]
    return None


def physical_objects(doc):
    out = {}
    for o in doc.Objects:
        if o.Name in EXCLUDE_PHYS or o.Name.startswith('Cable_Ref'):
            continue
        if o.Name == 'HW_TrimScrew' and P.get('TrimFitted', 1) < 0.5:
            continue
        if o.TypeId == 'PartDesign::Body' or o.TypeId in ('Part::Box', 'Part::Cylinder') or \
                (o.TypeId == 'Part::Feature' and (o.Name.startswith('HW_') or o.Name in CB_RULES or
                                                  o.Name == 'Camera_Envelope')):
            out[o.Name] = stage_of(o)
    return out


def bbox_gap(a, b):
    A, B = a.BoundBox, b.BoundBox
    dx = max(0.0, A.XMin - B.XMax, B.XMin - A.XMax)
    dy = max(0.0, A.YMin - B.YMax, B.YMin - A.YMax)
    dz = max(0.0, A.ZMin - B.ZMax, B.ZMin - A.ZMax)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def pair_check(a, b, far=8.0):
    """Robust pair check -> dict(common, dist, method, ok, note).
    ok = False means INCONCLUSIVE (failed / invalid / inconsistent geometric operation).
    A bounding-box gap is a valid LOWER BOUND of the true distance."""
    r = dict(common=0.0, dist=None, method='', ok=True, note='')
    if a.isNull() or b.isNull() or not a.isValid() or not b.isValid():
        r.update(ok=False, note='input shape null/invalid')
        return r
    gap = bbox_gap(a, b)
    if gap > far:
        r.update(dist=gap, method='bbox_lower_bound')
        return r
    if gap == 0.0:
        try:
            c = a.common(b)
            if c.isNull():
                r['common'] = 0.0
            elif not c.isValid():
                r.update(ok=False, note='boolean result invalid')
            else:
                r['common'] = c.Volume
                if r['common'] < -1e-6:
                    r.update(ok=False, note='negative boolean volume')
        except Exception as e:
            r.update(ok=False, note='boolean failed: %s' % str(e)[:80])
    try:
        d = a.distToShape(b)[0]
        r.update(dist=d, method='exact')
    except Exception as e:
        r.update(ok=False, note=(r['note'] + '; distance failed: %s' % str(e)[:80]).strip('; '))
        return r
    if r['ok'] and r['common'] > 0.01 and r['dist'] > 0.01:
        r.update(ok=False, note='inconsistent: overlap volume but positive distance')
    return r


def classify(a, b, r):
    """CLEAR / CONTACT_OK / MOTOR_INTERNAL / TOUCH / INTERFERENCE / INCONCLUSIVE."""
    if not r['ok']:
        return 'INCONCLUSIVE'
    tol = contact_tol(a, b)
    if tol is not None:
        return 'CONTACT_OK' if r['common'] <= tol else 'INTERFERENCE'
    if frozenset((a, b)) in MOTOR_INTERNAL:
        return 'MOTOR_INTERNAL'
    if r['common'] > COMMON_TOL:
        return 'INTERFERENCE'
    if r['dist'] is not None and r['dist'] < TOUCH_TOL:
        return 'TOUCH'
    return 'CLEAR'


def eval_pairs(doc, pairs, far=8.0):
    names = sorted({n for p in pairs for n in p})
    sh = {n: gshape(doc.getObject(n)) for n in names}
    out = []
    for a, b in pairs:
        r = pair_check(sh[a], sh[b], far)
        rec = dict(a=a, b=b)
        rec.update(r)
        rec['status'] = classify(a, b, r)
        out.append(rec)
    return out


def interference_matrix(doc):
    phys = physical_objects(doc)
    names = sorted(phys)
    pairs = [(names[i], names[j]) for i in range(len(names)) for j in range(i + 1, len(names))]
    return eval_pairs(doc, pairs, far=3.0)


def _group_pairs(doc, ga, gbs):
    phys = physical_objects(doc)
    A = [n for n, g in phys.items() if g == ga]
    B = [n for n, g in phys.items() if g in gbs]
    return [(a, b) for a in A for b in B if frozenset((a, b)) not in MOTOR_INTERNAL]


def _frange(a, b, step):
    out, x = [], a
    while x <= b + 1e-9:
        out.append(round(x, 4))
        x += step
    if not out or out[-1] < b - 1e-6:
        out.append(b)
    return out


def sweep_adaptive(doc, mode, coarse=10.0, fine=1.0, crit=4.0, far=8.0):
    """mode 'tilt': pan stage vs tilt stage over the tilt range (pan angle has no influence);
       mode 'pan' : stationary parts vs pan + tilt stage over the pan range at tilt = stop-, 0, stop+.
    Sampling stays 0.5 deg inside the solved end stops.  Pairs whose minimum clearance is
    < crit, and any non-clear finding, are re-sampled at 'fine' steps around the minimum."""
    ts, ps = tilt_stop_angles(), pan_stop_angles()
    tlo, thi = ts['-'] + 0.5, ts['+'] - 0.5
    plo, phi = ps['-'] + 0.5, ps['+'] - 0.5
    if mode == 'tilt':
        pairs = _group_pairs(doc, 'pan', ('tilt',))
        poses = [(0.0, t) for t in _frange(tlo, thi, coarse)]
    else:
        pairs = _group_pairs(doc, 'stationary', ('pan', 'tilt'))
        poses = [(p, t) for p in _frange(plo, phi, coarse) for t in (tlo, 0.0, thi)]
    best, findings, counter = {}, [], [0]

    def run(pose_list):
        for pan, tilt in pose_list:
            set_angles(doc, pan, tilt)
            for rec in eval_pairs(doc, pairs, far):
                counter[0] += 1
                rec.update(pan=pan, tilt=tilt)
                key = (rec['a'], rec['b'])
                if rec['status'] not in ('CLEAR', 'CONTACT_OK'):
                    findings.append(rec)
                if rec['dist'] is not None and (key not in best or rec['dist'] < best[key]['dist']):
                    best[key] = rec
    run(poses)
    refine = set()
    for rec in list(best.values()) + findings:
        if (rec['dist'] is not None and rec['dist'] < crit) or rec['status'] not in ('CLEAR', 'CONTACT_OK'):
            if mode == 'tilt':
                for t in _frange(max(tlo, rec['tilt'] - coarse), min(thi, rec['tilt'] + coarse), fine):
                    refine.add((0.0, round(t, 3)))
            else:
                for p in _frange(max(plo, rec['pan'] - coarse), min(phi, rec['pan'] + coarse), 2 * fine):
                    refine.add((round(p, 3), rec['tilt']))
    refine -= set(poses)
    run(sorted(refine))
    set_angles(doc, 0, 0)
    statuses = {}
    for f in findings:
        statuses[f['status']] = statuses.get(f['status'], 0) + 1
    fails = [f for f in findings if f['status'] in ('INTERFERENCE', 'TOUCH')]
    return dict(mode=mode, range=(tlo, thi) if mode == 'tilt' else (plo, phi), coarse_step=coarse,
                fine_step=fine if mode == 'tilt' else 2 * fine, coarse_poses=len(poses), refined_poses=len(refine),
                pair_evaluations=counter[0], closest=sorted(best.values(), key=lambda r: r['dist'])[:12],
                non_clear=findings[:60], non_clear_count=statuses,
                verdict='FAIL' if fails else ('INCONCLUSIVE' if findings else 'PASS'))


# ----------------------------------------------------------------------------
# Field of view
# ----------------------------------------------------------------------------
FOV_IGNORE = ('Camera_Envelope',) + VIRTUAL


def fov_obstructions(doc, pan, tilt):
    set_angles(doc, pan, tilt)
    fov = gshape(doc.getObject('Camera_FOV'))
    hits, bad = [], []
    for n in physical_objects(doc):
        if n in FOV_IGNORE:
            continue
        s = gshape(doc.getObject(n))
        if bbox_gap(s, fov) > 0:
            continue
        try:
            c = fov.common(s)
            if not c.isNull() and not c.isValid():
                bad.append(n)
            elif not c.isNull() and c.Volume > 1e-2:
                hits.append((n, round(c.Volume, 2)))
        except Exception:
            bad.append(n)
    return hits, bad


def fov_onset(doc, pans, lo=-95.0, hi=0.0, tol=0.25):
    """For each pan angle: the lowest tilt (looking down) at which the frustum is still clear."""
    out = []
    for pan in pans:
        h, b = fov_obstructions(doc, pan, hi)
        if h or b:
            out.append(dict(pan=pan, onset=None, note='obstructed/inconclusive at %g' % hi, hits=h, inconclusive=b))
            continue
        h, b = fov_obstructions(doc, pan, lo)
        if not h and not b:
            out.append(dict(pan=pan, onset=lo, note='clear down to %g' % lo, first_obstruction=[], inconclusive=[]))
            continue
        a, c = lo, hi
        inconcl = list(b)
        while c - a > tol:
            m = 0.5 * (a + c)
            h, b = fov_obstructions(doc, pan, m)
            inconcl += b
            if h or b:
                a = m
            else:
                c = m
        h, _ = fov_obstructions(doc, pan, a)
        out.append(dict(pan=pan, onset=c, first_obstruction=h, inconclusive=sorted(set(inconcl))))
    set_angles(doc, 0, 0)
    return out


# ----------------------------------------------------------------------------
# Hole patterns and axes
# ----------------------------------------------------------------------------
def cyl_faces(shape, radius, tol=0.02):
    res = []
    for f in shape.Faces:
        srf = f.Surface
        if 'Cylinder' in str(type(srf)) and abs(srf.Radius - radius) < tol:
            c, a = srf.Center, srf.Axis
            if not any(((c - r[0]).cross(a)).Length < 1e-3 for r in res):
                res.append((c, a))
    return res


def match_holes(holes_a, holes_b):
    out = []
    for ca, aa in holes_a:
        best = None
        for cb, ab in holes_b:
            if abs(abs(aa.dot(ab)) - 1) > 1e-6:
                continue
            d = ((cb - ca).cross(aa)).Length
            if best is None or d < best:
                best = d
        out.append(best)
    return out


def hole_check(doc):
    r25 = P['ClearM25'] / 2
    checks = []
    spec = [
        ('Base deck <-> pan motor encoder face', 'Base', r25, 'PanMotor_EncoderHousing', P['StatorThreadD'] / 2),
        ('Bracket plate <-> pan rotor face', 'PanTiltBracket', r25, 'PanMotor_Rotor', P['RotorThreadD'] / 2),
        ('Bracket upright <-> tilt motor encoder face', 'PanTiltBracket', r25, 'TiltMotor_EncoderHousing',
         P['StatorThreadD'] / 2),
        ('Camera adapter <-> tilt rotor face', 'CameraAdapter', r25, 'TiltMotor_Rotor', P['RotorThreadD'] / 2),
    ]
    for label, a, ra, b, rb in spec:
        ha = cyl_faces(gshape(doc.getObject(a)), ra)
        hb = cyl_faces(gshape(doc.getObject(b)), rb)
        m = match_holes(hb, ha)
        checks.append(dict(interface=label, motor_holes=len(hb), part_holes=len(ha),
                           max_axis_offset=max(m) if m and None not in m else None))
    ch = cyl_faces(gshape(doc.getObject('Camera')), 1.1, tol=0.01)
    so = []
    for i in range(4):
        gp = doc.getObject('HW_Standoff%d' % i).getGlobalPlacement()
        so.append((gp.Base, gp.Rotation.multVec(V(0, 0, 1))))
    m = match_holes(ch, so)
    checks.append(dict(interface='Camera PCB holes <-> standoffs', motor_holes=len(ch), part_holes=4,
                       max_axis_offset=max(m) if m and None not in m else None))
    for pref, motor, rr in (('HW_PanStatorScrew', 'PanMotor_EncoderHousing', P['StatorThreadD'] / 2),
                            ('HW_PanRotorScrew', 'PanMotor_Rotor', P['RotorThreadD'] / 2),
                            ('HW_TiltStatorScrew', 'TiltMotor_EncoderHousing', P['StatorThreadD'] / 2),
                            ('HW_AdapterScrew', 'TiltMotor_Rotor', P['RotorThreadD'] / 2)):
        sc = []
        for i in range(4):
            gp = doc.getObject('%s%d' % (pref, i)).getGlobalPlacement()
            sc.append((gp.Base, gp.Rotation.multVec(V(0, 0, 1))))
        m = match_holes(sc, cyl_faces(gshape(doc.getObject(motor)), rr))
        checks.append(dict(interface='%s axes <-> %s threads' % (pref, motor), motor_holes=4, part_holes=4,
                           max_axis_offset=max(m) if m and None not in m else None))
    return checks


def axes_check(doc):
    def bore_axis(name):
        cf = cyl_faces(gshape(doc.getObject(name)), P['MotorBore'] / 2)
        return cf[0] if cf else (None, None)
    res = []
    for pan, tilt in ((0, 0), (37, 23), (-120, -75)):
        set_angles(doc, pan, tilt)
        cp, ap = bore_axis('PanMotor_Rotor')
        ct, at = bore_axis('TiltMotor_Rotor')
        n = ap.cross(at)
        ang = math.degrees(math.acos(max(-1, min(1, abs(ap.dot(at))))))
        dist = abs((ct - cp).dot(n)) / n.Length if n.Length > 1e-9 else ((ct - cp).cross(ap)).Length
        res.append(dict(pan=pan, tilt=tilt, angle_between_deg=ang, skew_distance=dist,
                        pan_axis_vs_Z_deg=math.degrees(ap.getAngle(V(0, 0, 1)))))
    set_angles(doc, 0, 0)
    return res


# ----------------------------------------------------------------------------
# Tool access with realistic tool envelopes
# ----------------------------------------------------------------------------
TOOLS = {
    # name: (bit across-corners / tip dia, bit length, shaft dia, shaft length (to handle), handle dia, handle length)
    'hex1.5_precision_driver': (1.73, 6.0, 3.0, 60.0, 14.0, 90.0),
    'hex2.0_precision_driver': (2.31, 6.0, 3.0, 60.0, 14.0, 90.0),
    'PH1_precision_driver': (3.0, 6.0, 3.5, 60.0, 15.0, 90.0),
}


def tool_shape(tool, head_top, direction, tilt_deg=0.0, azimuth_deg=0.0):
    """Tool solid starting at the screw head top and extending along 'direction' (away from the part);
    optionally tilted by tilt_deg (ball-end key) in azimuth azimuth_deg."""
    tip, lb, ds, ls, dh, lh = TOOLS[tool]
    d = V(direction).normalize()
    if tilt_deg:
        perp = d.cross(V(0, 0, 1)) if abs(d.z) < 0.9 else d.cross(V(1, 0, 0))
        perp.normalize()
        perp = App.Rotation(d, azimuth_deg).multVec(perp)
        d = App.Rotation(perp, tilt_deg).multVec(d)
    p0 = head_top + d * 0.05
    bit = Part.makeCylinder(tip / 2.0, lb, p0, d)
    shaft = Part.makeCylinder(ds / 2.0, ls - lb, p0 + d * lb, d)
    handle = Part.makeCylinder(dh / 2.0, lh, p0 + d * ls, d)
    return bit.fuse([shaft, handle])


def _screw_head_top(doc, name):
    o = doc.getObject(name)
    gp = o.getGlobalPlacement()
    ins = gp.Rotation.multVec(V(0, 0, 1))
    zmin = min(v.Point.dot(ins) for v in gshape(o).Vertexes)
    top = gp.Base + ins * (zmin - gp.Base.dot(ins))
    return top, ins * -1.0


def _blocked(tool_sh, obst, skip):
    hits = []
    for n, sh in obst.items():
        if n == skip or bbox_gap(sh, tool_sh) > 0:
            continue
        try:
            c = sh.common(tool_sh)
            v = c.Volume if (c.isNull() or c.isValid()) else -1
        except Exception:
            v = -1
        if v > 1e-2:
            hits.append(n)
        elif v < 0:
            hits.append(n + ' (INCONCLUSIVE)')
    return hits


def tool_access(doc):
    """Assembly sequence with the parts present at each step: straight tool first,
    then a ball-end key tilted 10/20 deg in 8 azimuths if the straight path is blocked."""
    set_angles(doc, 0, 0)
    allp = physical_objects(doc)

    def present(prefixes):
        return [n for n in allp if n.startswith(prefixes) and n not in VIRTUAL]
    steps = [
        ('1 Pan motor -> base deck (from below, before the base is fixed)', 'HW_PanStatorScrew',
         'hex1.5_precision_driver', ('Base', 'PanMotor', 'HW_PanStatorScrew')),
        ('2 Bracket -> pan rotor (from above, before the tilt motor)', 'HW_PanRotorScrew',
         'hex1.5_precision_driver', ('Base', 'PanMotor', 'HW_PanStatorScrew', 'PanTiltBracket', 'HW_PanRotorScrew')),
        ('3 Tilt motor -> upright (from behind the upright)', 'HW_TiltStatorScrew', 'hex1.5_precision_driver',
         ('Base', 'PanMotor', 'HW_Pan', 'PanTiltBracket', 'TiltMotor', 'HW_TiltStatorScrew')),
        ('4 Adapter -> tilt rotor (camera side, before standoffs)', 'HW_AdapterScrew', 'hex1.5_precision_driver',
         ('Base', 'PanMotor', 'HW_Pan', 'PanTiltBracket', 'TiltMotor', 'HW_TiltStatorScrew', 'CameraAdapter',
          'HW_AdapterScrew')),
        ('5 Standoffs -> adapter (from behind, through the slots)', 'HW_RearScrew', 'PH1_precision_driver',
         ('Base', 'PanMotor', 'HW_Pan', 'PanTiltBracket', 'TiltMotor', 'HW_TiltStatorScrew', 'CameraAdapter',
          'HW_AdapterScrew', 'HW_Standoff', 'HW_RearWasher', 'HW_RearScrew')),
        ('6 Camera -> standoffs (from the front)', 'HW_FrontScrew', 'PH1_precision_driver',
         ('Base', 'PanMotor', 'HW_', 'PanTiltBracket', 'TiltMotor', 'CameraAdapter', 'Camera_Envelope')),
        ('7 Trim screw + nuts (from behind)', 'HW_TrimScrew', 'hex2.0_precision_driver',
         ('Base', 'PanMotor', 'HW_', 'PanTiltBracket', 'TiltMotor', 'CameraAdapter', 'Camera_Envelope')),
        ('8 (maintenance) adapter screws with the camera installed', 'HW_AdapterScrew', 'hex1.5_precision_driver',
         ('Base', 'PanMotor', 'HW_', 'PanTiltBracket', 'TiltMotor', 'CameraAdapter', 'Camera_Envelope')),
    ]
    out = []
    for label, pref, tool, pres in steps:
        obst = {n: gshape(doc.getObject(n)) for n in present(pres)}
        recs = []
        for sname in sorted(n for n in allp if n.startswith(pref)):
            top, d = _screw_head_top(doc, sname)
            hits = _blocked(tool_shape(tool, top, d), obst, sname)
            rec = dict(screw=sname, straight_blocked_by=hits, access='straight' if not hits else 'BLOCKED')
            if hits:
                for tilt in (10.0, 20.0):
                    for az in range(0, 360, 45):
                        if not _blocked(tool_shape(tool, top, d, tilt, az), obst, sname):
                            rec['access'] = 'tilted %g deg (az %d) - ball-end key needed' % (tilt, az)
                            break
                    if rec['access'] != 'BLOCKED':
                        break
            recs.append(rec)
        out.append(dict(step=label, tool=tool, screws=recs))
    acc = []
    for pan in range(-150, 181, 30):
        set_angles(doc, max(min(pan, pan_stop_angles()['+'] - 1), pan_stop_angles()['-'] + 1), 0)
        obst = {n: gshape(doc.getObject(n)) for n in allp if n not in VIRTUAL}
        free = 0
        for sx in (1, -1):
            for sy in (1, -1):
                top = V(sx * P['BaseMountPitch'] / 2, sy * P['BaseMountPitch'] / 2, P['BaseFlangeT'] + 1.65)
                if not _blocked(tool_shape('hex2.0_precision_driver', top, V(0, 0, 1)), obst, None):
                    free += 1
        acc.append((pan, free))
    set_angles(doc, 0, 0)
    out.append(dict(step='9 Base -> external surface, 4 x M3 (hex 2.0)', tool='hex2.0_precision_driver',
                    free_holes_vs_pan=acc))
    return out


# ----------------------------------------------------------------------------
# Solids / sketches / screws / verify
# ----------------------------------------------------------------------------
def solid_check(doc):
    out = []
    for o in doc.Objects:
        if o.TypeId == 'PartDesign::Body' or o.Name.startswith('HW_'):
            s = o.Shape
            out.append(dict(name=o.Name, valid=s.isValid(), solids=len(s.Solids), volume=s.Volume,
                            state=list(o.State)))
    return out


def sketch_check(doc):
    out = []
    for o in doc.Objects:
        if o.TypeId == 'Sketcher::SketchObject':
            dof = o.solve()
            out.append(dict(name=o.Name, body=o.getParentGeoFeatureGroup().Name, solve=dof,
                            fully=bool(getattr(o, 'FullyConstrained', False))))
    return out


def fillet_check(doc):
    """RevB1 root fillets: valid, single solid, material added, edges used."""
    out = []
    for o in doc.Objects:
        if o.Name.startswith('PanStopRootFillet') and o.TypeId == 'PartDesign::Pad':
            base = o.BaseFeature
            out.append(dict(name=o.Name, body='Base', radius=P['PanStopFilletR'], edges='sketched profile',
                            valid=o.Shape.isValid() and 'Invalid' not in o.State, solids=len(o.Shape.Solids),
                            added_volume_mm3=o.Shape.Volume - base.Shape.Volume))
        if o.TypeId == 'PartDesign::Fillet':
            base = o.BaseFeature
            out.append(dict(name=o.Name, body=o.getParentGeoFeatureGroup().Name, radius=float(o.Radius),
                            edges=list(o.Base[1]), valid=o.Shape.isValid() and 'Invalid' not in o.State,
                            solids=len(o.Shape.Solids), added_volume_mm3=o.Shape.Volume - base.Shape.Volume))
    return out


def screw_table():
    rows = []

    def r(joint, spec, clamp, limit, note=''):
        L = HW_SPECS[spec][2]
        rows.append(dict(joint=joint, screw=spec, clamp=clamp, engagement=L - clamp, limit=limit, note=note,
                         ok=(L - clamp <= limit + 1e-9)))
    r('Pan motor -> base deck', 'M2.5x6_ISO7380', P['BracketT'], P['StatorThreadDepth'], 'stator depth PLACEHOLDER')
    r('Bracket -> pan rotor', 'M2.5x6_ISO7380', P['BracketT'], P['RotorThreadDepth'])
    r('Tilt motor -> upright', 'M2.5x6_ISO7380', P['BracketT'], P['StatorThreadDepth'], 'stator depth PLACEHOLDER')
    r('Adapter -> tilt rotor', 'M2.5x6_ISO7380', P['BracketT'], P['RotorThreadDepth'])
    r('Standoff -> back plate (rear)', 'M2x6_DIN7985', P['BracketT'] + P['WasherT'], P['StandoffH'] / 2,
      'front + rear share the 5 mm standoff')
    r('Camera -> standoff (front)', 'M2x3_DIN7985', P['CamPCBT'], P['StandoffH'] / 2,
      'PCB 0.74 (STEP) .. 1.12 (drawing)')
    return rows


def verify(doc, full=True):
    t0 = time.time()
    R = {}
    doc.recompute()
    R['solids'] = solid_check(doc)
    R['sketches'] = sketch_check(doc)
    R['fillets'] = fillet_check(doc)
    R['holes'] = hole_check(doc)
    R['axes'] = axes_check(doc)
    R['stops'] = dict(tilt=tilt_stop_angles(), pan=pan_stop_angles(),
                      TiltDogA1=P['TiltDogA1'], TiltDogA2=P['TiltDogA2'])
    set_angles(doc, 0, 0)
    R['interference_home'] = [x for x in interference_matrix(doc)
                              if x['status'] != 'CLEAR' or (x['dist'] is not None and x['dist'] < 3)]
    if full:
        R['sweep_tilt'] = sweep_adaptive(doc, 'tilt')
        R['sweep_pan'] = sweep_adaptive(doc, 'pan', coarse=15.0)
        R['fov'] = fov_onset(doc, list(range(-180, 180, 30)))
        R['tool_access'] = tool_access(doc)
    mp = mass_props(doc)
    R['mass'] = {n: dict(mass_g=d['mass'], cg=(d['cg'].x, d['cg'].y, d['cg'].z), stage=d['stage'])
                 for n, d in mp.items()}
    tn = tilt_payload_names(mp)
    mt, ct = tilt_frame_cg(doc, mp, tn)
    R['tilt_payload'] = dict(mass_g=mt, cg_tilt_frame=(ct.x, ct.y, ct.z), offset_mm=math.hypot(ct.x, ct.z),
                             gravity_torque_Nmm=mt * 1e-3 * 9.81 * math.hypot(ct.x, ct.z),
                             inertia_g_mm2=inertia_about(mp, tn, V(0, 0, P['Zt']), V(0, 1, 0)))
    pn = pan_payload_names(mp)
    mpn, cp = combined_cg(mp, pn)
    R['pan_payload'] = dict(mass_g=mpn, cg=(cp.x, cp.y, cp.z), radial_offset_mm=math.hypot(cp.x, cp.y),
                            inertia_g_mm2=inertia_about(mp, pn, V(0, 0, 0), V(0, 0, 1)))
    R['screws'] = screw_table()
    R['params'] = dict(P)
    R['elapsed_s'] = time.time() - t0
    return R


# ----------------------------------------------------------------------------
# Views
# ----------------------------------------------------------------------------
def save_views(doc, outdir=VIEW_DIR, size=(1600, 1200)):
    if not HAVE_GUI:
        return []
    os.makedirs(outdir, exist_ok=True)
    gd = Gui.getDocument(doc.Name)
    Gui.ActiveDocument = gd
    view = gd.ActiveView
    try:
        view.setAnimationEnabled(False)
        view.setCameraType('Orthographic')
    except Exception:
        pass
    for o in doc.Objects:
        if o.TypeId == 'Sketcher::SketchObject' and o.ViewObject:
            o.ViewObject.Visibility = False
    files = []

    def shot(name, fn):
        fn()
        view.fitAll()
        Gui.updateGui()
        p = os.path.join(outdir, name)
        view.saveImage(p, size[0], size[1], 'White')
        files.append(p)

    ts, ps = tilt_stop_angles(), pan_stop_angles()
    set_angles(doc, 0, 0)
    shot(REV + '_Isometric.png', view.viewIsometric)
    shot(REV + '_Front_from+X_camera.png', view.viewRight)
    shot(REV + '_Side_from-Y_upright.png', view.viewFront)
    shot(REV + '_Side_from+Y.png', view.viewRear)
    shot(REV + '_Top.png', view.viewTop)
    shot(REV + '_Bottom.png', view.viewBottom)
    set_angles(doc, 35, 30)
    shot(REV + '_Isometric_Pan35_Tilt30.png', view.viewIsometric)
    set_angles(doc, 0, ts['-'])
    shot(REV + '_Side_TiltStopMinus.png', view.viewRear)
    set_angles(doc, 0, ts['+'])
    shot(REV + '_Side_TiltStopPlus.png', view.viewRear)
    set_angles(doc, ps['+'], 0)
    shot(REV + '_Top_PanStopPlus.png', view.viewTop)
    set_angles(doc, 0, 0)
    set_param(doc, 'Explode', 25)
    doc.recompute()
    shot(REV + '_Exploded.png', view.viewIsometric)
    set_param(doc, 'Explode', 0)
    doc.recompute()
    view.viewIsometric()
    view.fitAll()
    return files


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def load_params_from_doc(doc):
    sh = doc.getObject('Params')
    for alias, value, unit, desc, src in PARAMS:
        v = sh.get(alias)
        P[alias] = float(v.Value if hasattr(v, 'Value') else v)
        if isinstance(value, str) and value.startswith('='):
            FORM[alias] = value[1:]


def main():
    result = {}
    if RUN_BUILD:
        if DOC_NAME in App.listDocuments():
            App.closeDocument(DOC_NAME)
        doc = App.newDocument(DOC_NAME)
        build(doc)
        if AUTO_BALANCE:
            result['balance_log'] = balance(doc)
        doc.recompute()
        add_dog_fillets(doc)
        update_cable_accessories(doc)
    else:
        doc = App.getDocument(DOC_NAME)
        load_params_from_doc(doc)
    if SAVE:
        doc.saveAs(OUT_FCSTD)
    if RUN_VERIFY:
        result['verify'] = verify(doc)
    if RUN_VIEWS:
        result['views'] = save_views(doc)
    if SAVE:
        doc.save()
    if RESULTS_JSON:
        with open(RESULTS_JSON, 'w') as f:
            json.dump(result, f, indent=1, default=lambda o: str(o))
    return result


if __name__ == '__main__':
    RESULT = main()
