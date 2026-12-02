# -*- coding: utf-8 -*-
"""
PanTilt_Analysis_RevB2.py  (design revision B.2)
================================================
Engineering analyses for the GM2804 pan-tilt prototype, Rev B.2 model (PanTilt_Assembly_RevB2;
opened from disk if needed, also headless in FreeCADCmd). Identical to the Rev B.1 analysis module
(PanTilt_Analysis.py, frozen; copy in Baseline_RevB1/) except that it reads the Rev B.2 generator / model
and writes Rev B.2 output names (FEM_RevB2, PanTilt_Params_RevB2.*). It uses Generate_PanTilt_RevB2.py
as a library (geometry helpers, mass properties, parameters).

    path = r"C:/.../PanTilt/PanTilt_Analysis.py"
    exec(open(path, encoding="utf-8").read(), {"__file__": path, "__name__": "__main__"})

Analyses (each returns a JSON-serialisable dict):
    rotor_inertia()          - analytic estimate of the GM2804 rotor inertia (2 scenarios)
    torque_budget()          - required torque at 1000 / 5000 / 10000 deg/s^2, both axes
    balance_sensitivity()    - camera mass x PETG print parameters -> unbalance, adjustments
    ffc_tilt_loop()          - FFC loop across the tilt joint (Dubins min-radius paths)
    pan_channel()            - rolling-U clock-spring channel across the pan joint
    cable_torques()          - disturbance torque estimates
    fem_bracket(), fem_adapter() - CalculiX linear static FEM (PETG), stiffness -> frequencies
    fov_study()              - downward field-of-view variants vs. inertia
  Rev B.1 additions:
    ffc_fixed_length()       - fixed-length FFC (discrete elastica, obstacles, continuation, stability)
    ffc_3d_check()           - exact 3-D clearance of the solved FFC ribbon
    pan_channel_b1()         - pan channel with realistic wires, connectors, tolerances, entry zones
    fem_bracket_b1(), fem_adapter_b1(), fem_base_b1() - modal + static FEM, mesh convergence, unit stop loads
    impact_assessment()      - end-stop loads: static motor torque vs. impact speed
    braking()                - software limits and braking distance
    export_simulink()        - PanTilt_Params_RevB2.m / .json (SI)

All assumptions are listed in the returned dicts and in Mechanical_Parameters.md.
"""
import os
import math
import json
import time

import FreeCAD as App
import Part

V = App.Vector
_G = globals()
HERE = os.path.dirname(os.path.abspath(_G['__file__'])) if _G.get('__file__') else os.getcwd()
GEN = os.path.join(HERE, 'Generate_PanTilt_RevB2.py')
DOC_NAME = 'PanTilt_Assembly_RevB2'
FCSTD = os.path.join(HERE, 'PanTilt_Assembly_RevB2.FCStd')
OUT_DIR = _G.get('OUT_DIR', os.path.join(HERE, 'Analysis'))

L = {'__file__': GEN, '__name__': 'lib'}
exec(open(GEN, encoding='utf-8').read(), L)
P = L['P']
G_MM = 9810.0          # mm/s^2
G_SI = 9.81


def doc():
    if DOC_NAME not in App.listDocuments():
        App.openDocument(FCSTD)
    d = App.getDocument(DOC_NAME)
    L['load_params_from_doc'](d)
    return d


# ----------------------------------------------------------------------------
# 1. Rotor inertia (analytic, from the section view; NOT vendor data)
# ----------------------------------------------------------------------------
ROTOR_SCENARIOS = {
    # cap: rotor face cap (disc, OD = MotorD, thickness t), can: back-iron ring (OD MotorD, wall t, length RotorL),
    # magnets: ring inside the can (thickness t, length Lm), tube: hollow shaft (OD 8, ID 6, length 15)
    'light (Al cap)': dict(cap_t=2.5, cap_rho=2.70, can_t=0.8, can_rho=7.85, mag_t=1.0, mag_L=8.0, mag_rho=7.5,
                           tube_rho=7.85),
    'heavy (steel cap)': dict(cap_t=2.5, cap_rho=7.85, can_t=1.2, can_rho=7.85, mag_t=1.5, mag_L=8.0, mag_rho=7.5,
                              tube_rho=7.85),
}


def rotor_inertia():
    R = P['MotorD'] / 2.0
    res = {}
    for name, s in ROTOR_SCENARIOS.items():
        parts = []
        # cap disc with bore
        r_in = P['MotorBore'] / 2.0
        m = math.pi * (R ** 2 - r_in ** 2) * s['cap_t'] * s['cap_rho'] * 1e-3
        parts.append(('cap', m, 0.5 * m * (R ** 2 + r_in ** 2)))
        Lc = P['RotorL'] - s['cap_t']
        ri = R - s['can_t']
        m = math.pi * (R ** 2 - ri ** 2) * Lc * s['can_rho'] * 1e-3
        parts.append(('back-iron can', m, 0.5 * m * (R ** 2 + ri ** 2)))
        rm = ri - s['mag_t']
        m = math.pi * (ri ** 2 - rm ** 2) * s['mag_L'] * s['mag_rho'] * 1e-3
        parts.append(('magnet ring', m, 0.5 * m * (ri ** 2 + rm ** 2)))
        m = math.pi * (4.0 ** 2 - 3.0 ** 2) * 15.0 * s['tube_rho'] * 1e-3
        parts.append(('hollow shaft', m, 0.5 * m * (16.0 + 9.0)))
        mt = sum(p[1] for p in parts)
        It = sum(p[2] for p in parts)
        res[name] = dict(assumptions=s, parts=[dict(part=p[0], mass_g=p[1], J_g_mm2=p[2]) for p in parts],
                         rotor_mass_g=mt, J_g_mm2=It, J_kg_m2=It * 1e-9, fraction_of_51g=mt / P['MotorMass'])
    return res


# ----------------------------------------------------------------------------
# 2. Torque budget
# ----------------------------------------------------------------------------
def payload_inertias(d):
    mp = L['mass_props'](d)
    tn = L['tilt_payload_names'](mp)
    pn = L['pan_payload_names'](mp)
    Jt = L['inertia_about'](mp, tn, V(0, 0, P['Zt']), V(0, 1, 0))
    Jp = L['inertia_about'](mp, pn, V(0, 0, 0), V(0, 0, 1))
    mt, ct = L['tilt_frame_cg'](d, mp, tn)
    mpn, cp = L['combined_cg'](mp, pn)
    return dict(J_tilt_payload_g_mm2=Jt, J_pan_payload_g_mm2=Jp, m_tilt_payload_g=mt,
                tilt_cg_offset_mm=math.hypot(ct.x, ct.z), m_pan_payload_g=mpn,
                pan_cg_offset_mm=math.hypot(cp.x, cp.y), tilt_cg=(ct.x, ct.y, ct.z), pan_cg=(cp.x, cp.y, cp.z))


def torque_budget(cable=None):
    d = doc()
    pi_ = payload_inertias(d)
    ri = rotor_inertia()
    cable = cable or cable_torques()
    alphas = [1000.0, 5000.0, 10000.0]
    rated = (0.025, 0.034)          # N m, spec "load torsion 250-350 g cm" at 10 V / 0.8 A
    out = dict(payload=pi_, rotor=ri, rated_test_torque_Nm=rated, rows=[])
    for axis in ('tilt', 'pan'):
        Jp = pi_['J_%s_payload_g_mm2' % axis] * 1e-9
        Tg = 0.0
        if axis == 'tilt':
            Tg = pi_['m_tilt_payload_g'] * 1e-3 * G_SI * pi_['tilt_cg_offset_mm'] * 1e-3
        Tc = cable['%s_max_Nmm' % axis] * 1e-3
        for scen, r in ri.items():
            J = Jp + r['J_kg_m2']
            for a in alphas:
                arad = math.radians(a)
                Ti = J * arad
                Tt = Ti + Tg + Tc
                out['rows'].append(dict(axis=axis, rotor=scen, alpha_deg_s2=a, alpha_rad_s2=arad,
                                        J_payload_kg_m2=Jp, J_rotor_kg_m2=r['J_kg_m2'], J_total_kg_m2=J,
                                        T_inertial_mNm=Ti * 1e3, T_gravity_mNm=Tg * 1e3, T_cable_mNm=Tc * 1e3,
                                        T_total_mNm=Tt * 1e3,
                                        fraction_of_25mNm=Tt / rated[0]))
    out['notes'] = ['Friction, cogging and detent torque of the GM2804 are not documented and not included.',
                    'Rated reference: spec "load torsion 250-350 g cm" at 10 V / 0.8 A (test point, not peak).',
                    'Gravity torque uses the nominal balanced CG; see balance_sensitivity for worst cases.']
    return out


# ----------------------------------------------------------------------------
# 3. Balance sensitivity
# ----------------------------------------------------------------------------
def _trim_options(d):
    """Mass and tilt-frame CG of the trim screw for 0..3 nuts (built in memory at the boss position)."""
    o = d.getObject('HW_TrimScrew')
    gp = o.getGlobalPlacement()
    tf = L['tilt_frame'](d).inverse()
    opts = [dict(fitted=0, nuts=0, mass=0.0, x=0.0)]
    for n in range(4):
        sh = L['shp_screw']('M3x12_ISO7380', under_head=n * 2.4)
        for i in range(n):
            sh = sh.fuse(L['shp_hex'](5.5, 2.4, 3.0, z0=-(i + 1) * 2.4))
        sh.Placement = gp
        c = tf.multVec(L['shape_cg'](sh))
        opts.append(dict(fitted=1, nuts=n, mass=sh.Volume * P['SteelDensity'] * 1e-3, x=c.x, z=c.z))
    return opts


def balance_sensitivity():
    d = doc()
    trim = _trim_options(d)
    fitted0 = P['TrimFitted']
    L['set_param'](d, 'TrimFitted', 0)          # evaluate without trim, add options analytically
    rows = []
    cams = [3.0, 4.0, 5.0, 6.0]
    fills = [(1.27, 0.6), (1.27, 0.8), (1.27, 1.0), (1.23, 1.0), (1.29, 1.0)]
    for dens, fill in fills:
        for cm in cams:
            mp = L['mass_props'](d, cam_mass=cm, fill=fill, density=dens)
            tn = L['tilt_payload_names'](mp)
            mt, ct = L['tilt_frame_cg'](d, mp, tn)
            movers = [n for n in tn if n == 'Camera' or n.startswith(('HW_Standoff', 'HW_Rear', 'HW_Front'))]
            m_move = sum(mp[n]['mass'] for n in movers)
            # nominal build (as balanced for 4 g / solid PETG): current trim choice
            nominal = [t for t in trim if t['fitted'] == fitted0 and t['nuts'] == P['TrimNuts']]
            nominal = nominal[0] if nominal else trim[0]
            mx = mt + nominal['mass']
            x_nom = (ct.x * mt + nominal['mass'] * nominal['x']) / mx
            z_nom = (ct.z * mt + nominal['mass'] * nominal.get('z', 0.0)) / mx
            torque_nom = mx * 1e-3 * G_SI * math.hypot(x_nom, z_nom)       # N mm
            # best achievable with slot (Z, +/-SlotAdjust) and trim options (X)
            best = None
            for t in trim:
                m2 = mt + t['mass']
                x2 = (ct.x * mt + t['mass'] * t['x']) / m2
                z2 = (ct.z * mt + t['mass'] * t.get('z', 0.0)) / m2
                dz_req = -z2 * m2 / m_move
                dz = max(-P['SlotAdjust'], min(P['SlotAdjust'], dz_req))
                z3 = z2 + dz * m_move / m2
                res_ = math.hypot(x2, z3)
                if best is None or res_ < best['residual_mm']:
                    best = dict(trim=('none' if not t['fitted'] else 'M3 screw + %d nut(s)' % t['nuts']),
                                slot_shift_mm=dz, slot_shift_required_mm=dz_req, residual_x=x2, residual_z=z3,
                                residual_mm=res_, torque_Nmm=m2 * 1e-3 * G_SI * res_)
            pn = L['pan_payload_names'](mp)
            mpn, cp = L['combined_cg'](mp, pn)
            rows.append(dict(petg_density=dens, print_fill=fill, cam_mass_g=cm, tilt_mass_g=mx,
                             nominal_offset_x=x_nom, nominal_offset_z=z_nom, nominal_torque_Nmm=torque_nom,
                             best=best, pan_mass_g=mpn, pan_cg_radial_mm=math.hypot(cp.x, cp.y),
                             pan_overturning_Nmm=mpn * 1e-3 * G_SI * math.hypot(cp.x, cp.y)))
    L['set_param'](d, 'TrimFitted', fitted0)
    d.recompute()
    return dict(trim_options=trim, rows=rows,
                notes=['Camera mass distribution assumed uniform over the STEP solid volume.',
                       'PrintFill = effective solid fraction of the printed part (perimeters + infill).',
                       'Pan CG offset cannot be adjusted after printing (TiltEncY is printed geometry); '
                       'it only causes a bearing moment, no control torque (vertical axis).'])


# ----------------------------------------------------------------------------
# 4. Cables: FFC loop at the tilt joint (Dubins shortest paths with minimum bend radius)
# ----------------------------------------------------------------------------
def _mod2pi(a):
    return a - 2 * math.pi * math.floor(a / (2 * math.pi))


def dubins_words(q0, q1, R):
    """All feasible Dubins words between poses q=(x, y, heading) with turning radius R.
    Returns list of (length, word, (t, p, q) normalised segment lengths)."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    D = math.hypot(dx, dy)
    d = D / R
    th = math.atan2(dy, dx)
    a = _mod2pi(q0[2] - th)
    b = _mod2pi(q1[2] - th)
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    out = []
    # LSL
    tmp = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if tmp >= 0:
        t0 = math.atan2(cb - ca, d + sa - sb)
        out.append(('LSL', _mod2pi(-a + t0), math.sqrt(tmp), _mod2pi(b - t0)))
    # RSR
    tmp = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if tmp >= 0:
        t0 = math.atan2(ca - cb, d - sa + sb)
        out.append(('RSR', _mod2pi(a - t0), math.sqrt(tmp), _mod2pi(-b + t0)))
    # LSR
    tmp = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if tmp >= 0:
        p = math.sqrt(tmp)
        t0 = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append(('LSR', _mod2pi(-a + t0), p, _mod2pi(-_mod2pi(b) + t0)))
    # RSL
    tmp = d * d - 2 + 2 * cab - 2 * d * (sa + sb)
    if tmp >= 0:
        p = math.sqrt(tmp)
        t0 = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append(('RSL', _mod2pi(a - t0), p, _mod2pi(b - t0)))
    # RLR
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(a - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
        out.append(('RLR', t, p, _mod2pi(a - b - t + p)))
    # LRL
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8.0
    if abs(tmp) <= 1:
        p = _mod2pi(2 * math.pi - math.acos(tmp))
        t = _mod2pi(-a - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
        out.append(('LRL', t, p, _mod2pi(_mod2pi(b) - a - t + p)))
    return sorted([((t + p + q) * R, w, (t, p, q)) for w, t, p, q in out])


def dubins_points(q0, word, seg, R, step=0.5):
    x, y, h = q0
    pts = [(x, y)]
    for kind, s in zip(word, seg):
        length = s * R
        n = max(1, int(length / step))
        ds = length / n
        for _ in range(n):
            if kind == 'S':
                x += ds * math.cos(h)
                y += ds * math.sin(h)
            else:
                sgn = 1.0 if kind == 'L' else -1.0
                dh = sgn * ds / R
                cx, cy = x - sgn * R * math.sin(h), y + sgn * R * math.cos(h)
                h += dh
                x, y = cx + sgn * R * math.sin(h), cy - sgn * R * math.cos(h)
            pts.append((x, y))
    return pts


def _tilt_obstacles_2d(d, y0, y1):
    """XZ rectangles (tilt frame, relative to the tilt axis) of tilt-stage parts within the Y band."""
    tf = L['tilt_frame'](d).inverse()
    slab = Part.makeBox(200, y1 - y0, 200, V(-100, y0, -100))
    rects = []
    for n, g in L['physical_objects'](d).items():
        if g != 'tilt':
            continue
        sh = L['gshape'](d.getObject(n))
        sh = sh.transformGeometry(tf.toMatrix()) if False else sh.copy()
        sh.Placement = tf.multiply(sh.Placement)
        if not sh.BoundBox.intersect(slab.BoundBox):
            continue
        for so in sh.Solids:
            if not so.BoundBox.intersect(slab.BoundBox):
                continue
            try:
                c = so.common(slab)
            except Exception:
                c = so
            if c.isNull() or c.Volume < 1e-4:
                continue
            bb = c.BoundBox
            rects.append((n, bb.XMin, bb.ZMin, bb.XMax, bb.ZMax))
    return rects


def ffc_tilt_loop(R_min=None, margin=0.3, tilt_step=5.0):
    d = doc()
    L['set_angles'](d, 0, 0)
    R_min = R_min or 5.0
    t_ffc = 0.12
    yc = P['CamY'] - P['CamW'] / 2.0
    y0, y1 = yc - P['FFCW'] / 2.0, yc + P['FFCW'] / 2.0
    rects = _tilt_obstacles_2d(d, y0, y1)
    infl = t_ffc / 2 + margin
    # FFC exit at the camera connector (tilt frame): x = CamX - 1.0 (FFC centre plane), z = CamTopZ - 23.49
    start_local = (P['CamX'] - 1.0, P['CamTopZ'] - 23.49, -math.pi / 2)
    ts = L['tilt_stop_angles']()
    angles = [round(a, 2) for a in L['_frange'](ts['-'], ts['+'], tilt_step)]
    zsad = -P['SaddleTopRel']
    hw = P['SaddleW'] / 2.0
    candidates = {
        'saddle top, heading -X (modelled)': (hw + 0.6, zsad + t_ffc / 2 + 0.5, math.pi),
        'saddle top, heading +X': (-hw - 0.6, zsad + t_ffc / 2 + 0.5, 0.0),
    }
    pan_rects = [('FFCSaddleBar', -hw, zsad - P['SaddleH'], hw, zsad)]

    def collides(pts, t):
        c, s_ = math.cos(math.radians(t)), math.sin(math.radians(t))
        polys = []
        for n, x0, z0, x1, z1 in rects:
            corners = [(x0 - infl, z0 - infl), (x1 + infl, z0 - infl), (x1 + infl, z1 + infl), (x0 - infl, z1 + infl)]
            polys.append((n, [(c * x - s_ * z, s_ * x + c * z) for x, z in corners]))
        for n, x0, z0, x1, z1 in pan_rects:
            polys.append((n, [(x0 - infl, z0 - infl), (x1 + infl, z0 - infl), (x1 + infl, z1 + infl),
                              (x0 - infl, z1 + infl)]))
        hits = set()
        n_pts = len(pts)
        for i, (x, z) in enumerate(pts):
            if i < 4 or i > n_pts - 3:          # first 2 mm at the connector exit, last 1 mm at the clamp
                continue
            for n, poly in polys:
                if _pip(x, z, poly):
                    hits.add(n)
        return sorted(hits)

    results = {}
    for cname, q1 in candidates.items():
        rows = []
        for t in angles:
            c, s_ = math.cos(math.radians(t)), math.sin(math.radians(t))
            x, z, h = start_local
            q0 = (c * x - s_ * z, s_ * x + c * z, h + math.radians(t))
            words = dubins_words(q0, q1, R_min)
            chosen, first_hits = None, None
            for length, w, seg in words:
                pts = dubins_points(q0, w, seg, R_min)
                hits = collides(pts, t)
                if first_hits is None:
                    first_hits = (w, length, hits)
                if not hits:
                    chosen = (w, length, pts)
                    break
            rows.append(dict(tilt=t, feasible=chosen is not None, word=chosen[0] if chosen else None,
                             length_mm=chosen[1] if chosen else None,
                             shortest_word=first_hits[0] if first_hits else None,
                             shortest_len=first_hits[1] if first_hits else None,
                             shortest_hits=first_hits[2] if first_hits else None,
                             zmin=min(p[1] for p in chosen[2]) if chosen else None,
                             xmin=min(p[0] for p in chosen[2]) if chosen else None,
                             xmax=max(p[0] for p in chosen[2]) if chosen else None))
        feas = [r for r in rows if r['feasible']]
        Lmax = max(r['length_mm'] for r in feas) if feas else None
        Lmin = min(r['length_mm'] for r in feas) if feas else None
        results[cname] = dict(P1=q1, all_feasible=len(feas) == len(rows), L_required_max=Lmax,
                              L_required_min=Lmin, excess_at_best=(Lmax - Lmin) if feas else None, rows=rows)
    best = min((k for k in results if results[k]['all_feasible']),
               key=lambda k: results[k]['L_required_max'] - 0 * results[k]['L_required_min'], default=None)
    return dict(R_min_mm=R_min, ffc_band_y=(y0, y1), start_tilt_frame=start_local, obstacles=len(rects),
                candidates=results, recommended=best,
                free_length_recommended_mm=(results[best]['L_required_max'] + 15.0) if best else None,
                notes=['2-D analysis in the plane normal to the tilt axis; the FFC bends only about axes '
                       'parallel to its width (its easy direction).',
                       'Path = shortest Dubins curve (min radius R_min) avoiding the inflated tilt-stage parts and '
                       'the saddle clamp; the real cable has the recommended free length and forms a slack loop.'])


def _pip(x, y, poly):
    """Point in convex polygon (counter-clockwise or clockwise)."""
    sgn = 0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cr = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
        if abs(cr) < 1e-12:
            continue
        s = 1 if cr > 0 else -1
        if sgn == 0:
            sgn = s
        elif s != sgn:
            return False
    return True


# ----------------------------------------------------------------------------
# 5. Pan joint: rolling-U (clock-spring) channel
# ----------------------------------------------------------------------------
def pan_channel(layers=None):
    """Rolling-U kinematics: outer clamp fixed at the exit slot (angle 0 = -Y), inner clamp on the
    drop arm (angle phi = pan angle).  Cable lies on the outer wall over alpha_o = u, U-turn at
    angle u, inner wall over alpha_i = u - phi.  Length conservation:
        L = r_o * u + r_i * (u - phi) + pi * R_U  ->  u = (L - pi R_U + r_i phi) / (r_o + r_i)
    Layers share one U; they are listed from the wall side (largest U radius) inwards."""
    layers = layers or [
        ('camera FFC 16 x 0.12 (on edge, against the walls)', 0.12, 10.0),
        ('tilt motor + encoder leads, flat-taped <=16 x 1.3 (inner layer of the U)', 1.3, 9.0),
    ]
    ps = L['pan_stop_angles']()
    phi_p, phi_m = math.radians(ps['+']), math.radians(ps['-'])
    r_i0, r_o0 = P['ChanRIn'], P['ChanROut']
    arm_half = math.atan((P['ArmW'] / 2.0 + 0.5) / ((P['ArmR0'] + P['ArmR1']) / 2.0))
    exit_half = math.atan((P['ChanExitW'] / 2.0 + 0.5) / r_o0)
    out = {}
    off = 0.0
    lengths = []
    for name, t, EI in layers:
        o = off + t / 2.0
        off += t
        r_i, r_o = r_i0 + o, r_o0 - o
        RU = (r_o - r_i) / 2.0
        u_half = math.atan((P['ChanROut'] - P['ChanRIn']) / 2.0 / ((r_i0 + r_o0) / 2.0))
        a_i_min = arm_half + u_half + math.radians(5)          # U never reaches the arm (+5 deg margin)
        a_o_min = exit_half + u_half + math.radians(5)         # U never reaches the exit-slot clamp
        L1 = (phi_p + a_i_min) * (r_o + r_i) - r_i * phi_p + math.pi * RU
        L2 = a_o_min * (r_o + r_i) - r_i * phi_m + math.pi * RU
        Lc = max(L1, L2)
        u = (lambda phi, Lc=Lc, RU=RU, r_i=r_i, r_o=r_o: (Lc - math.pi * RU + r_i * phi) / (r_o + r_i))
        out[name] = dict(t=t, r_i=r_i, r_o=r_o, R_U=RU, R_over_t=RU / t, bend_strain_pct=100 * t / (2 * RU),
                         length_in_channel_mm=Lc,
                         u_range_deg=(math.degrees(u(phi_m)), math.degrees(u(phi_p))),
                         alpha_i_min_deg=math.degrees(u(phi_p) - phi_p),
                         alpha_o_min_deg=math.degrees(u(phi_m)),
                         U_travel_deg=math.degrees(u(phi_p) - u(phi_m)),
                         elastic_torque_Nmm=EI * (r_o - r_i) / (2.0 * r_i * r_o), EI_Nmm2=EI)
        lengths.append(Lc)
    return dict(pan_stops_deg=ps, channel=(r_i0, r_o0, P['BaseFlangeT'], P['ChanTopZ']), layers=out,
                notes=['Elastic torque of an ideal rolling U is constant: T = EI (r_o - r_i) / (2 r_i r_o).',
                       'EI values are estimates (FFC ~10 N mm^2, range 5-15; flat-taped 26-28 AWG silicone leads '
                       '~9 N mm^2) - measure on the real cables.',
                       'Sliding friction of the inner segment on the stationary pedestal wall is not included; '
                       'PTFE tape on the pedestal is recommended.',
                       'Layer lengths differ slightly; tape the two layers together only at the clamps.'])


def cable_torques(ffc=None, chan=None):
    EI_ffc = 10.0
    R_tight = 5.0
    tilt_max = EI_ffc / R_tight                      # N mm, moment of a tight loop at the clamp
    tilt_typ = EI_ffc / 10.0
    chan = chan or pan_channel()
    pan_el = sum(v['elastic_torque_Nmm'] for v in chan['layers'].values())
    pan_fric = 0.3 * (0.6 + 1.5) * 1e-3 * G_SI * 27.0      # mu * cable mass in channel (g) * g * radius
    return dict(tilt_max_Nmm=tilt_max, tilt_typ_Nmm=tilt_typ, pan_elastic_Nmm=pan_el, pan_friction_est_Nmm=pan_fric,
                pan_max_Nmm=pan_el + pan_fric + 0.5,
                notes=['Tilt: FFC loop moment ~ EI/R (EI 10 N mm^2): 2 N mm for a tight R5 loop, ~1 N mm for R10.',
                       'Pan: rolling-U elastic torque + friction estimate + 0.5 N mm allowance for the '
                       'static lead/FFC segments; a measured value should replace this before tuning.'])


# ----------------------------------------------------------------------------
# 6. FEM (CalculiX via FreeCAD FEM workbench)
# ----------------------------------------------------------------------------
PETG = dict(E='1800 MPa', nu='0.38', rho='1270 kg/m^3')
PETG_ALLOW = dict(in_layer_MPa=40.0, interlayer_MPa=20.0)


def _faces(shape, pred):
    return ['Face%d' % (i + 1) for i, f in enumerate(shape.Faces) if pred(f)]


def _cyl(f, r, axis, tol=0.03):
    s = f.Surface
    return 'Cylinder' in str(type(s)) and abs(s.Radius - r) < tol and abs(abs(s.Axis.dot(axis)) - 1) < 1e-6


def _dir_line(fd, name, v):
    ln = fd.addObject('Part::Line', name)
    ln.X1, ln.Y1, ln.Z1 = 0, 0, 0
    ln.X2, ln.Y2, ln.Z2 = v
    return ln


def _fem_run(fd, an, solver, mesh, part, fixed_faces, loads, workdir):
    import ObjectsFem
    from femtools import ccxtools
    for o in list(an.Group):
        if o.TypeId in ('Fem::ConstraintFixed', 'Fem::ConstraintForce') or 'SelfWeight' in o.Name or \
                o.isDerivedFrom('Fem::FemResultObject') or o.TypeId == 'Fem::FemMeshObjectPython' and o.Name.startswith('Result'):
            an.removeObject(o)
            fd.removeObject(o.Name)
    fx = ObjectsFem.makeConstraintFixed(fd, 'Fixed')
    fx.References = [(part, tuple(fixed_faces))]
    an.addObject(fx)
    sw = ObjectsFem.makeConstraintSelfWeight(fd, 'SelfWeight')
    an.addObject(sw)
    k = 0
    for faces, F, dirline, rev in loads:
        f = ObjectsFem.makeConstraintForce(fd, 'Force%d' % k)
        f.References = [(part, tuple(faces))]
        f.Force = '%.6f N' % F
        f.Direction = (dirline, ['Edge1'])
        f.Reversed = rev
        an.addObject(f)
        k += 1
    fd.recompute()
    fea = ccxtools.FemToolsCcx(analysis=an, solver=solver)
    fea.setup_working_dir(workdir)
    fea.update_objects()
    ccx = os.path.normpath(os.path.join(App.getHomePath(), 'bin', 'ccx.exe'))
    if os.path.exists(ccx):      # ccx_run() re-resolves the binary from this preference
        App.ParamGet('User parameter:BaseApp/Preferences/Mod/Fem/Ccx').SetString('ccxBinaryPath', ccx)
    fea.setup_ccx(ccx_binary=ccx if os.path.exists(ccx) else None)
    msg = fea.check_prerequisites()
    if msg:
        raise RuntimeError('FEM prerequisites: %s' % msg)
    fea.purge_results()
    fea.write_inp_file()
    fea.ccx_run()
    fea.load_results()
    res = [o for o in an.Group if o.isDerivedFrom('Fem::FemResultObject')][-1]
    return res


def _node_disp(res, mesh_obj, part, face_names):
    fm = mesh_obj.FemMesh
    idx = {n: i for i, n in enumerate(res.NodeNumbers)}
    out = []
    for fn in face_names:
        f = part.Shape.getElement(fn)
        nodes = fm.getNodesByFace(f)
        vs = [res.DisplacementVectors[idx[n]] for n in nodes if n in idx]
        c = V(0, 0, 0)
        for v in vs:
            c += v
        out.append(c * (1.0 / max(1, len(vs))))
    return out


def _fem_doc(name, shape, lc_max='1.4 mm', lc_min='0.35 mm'):
    import ObjectsFem
    from femmesh.gmshtools import GmshTools
    if name in App.listDocuments():
        App.closeDocument(name)
    fd = App.newDocument(name)
    part = fd.addObject('Part::Feature', 'Geometry')
    part.Shape = shape
    an = ObjectsFem.makeAnalysis(fd, 'Analysis')
    solver = ObjectsFem.makeSolverCalculiXCcxTools(fd, 'CalculiX')
    solver.AnalysisType = 'static'
    solver.GeometricalNonlinearity = 'linear'
    an.addObject(solver)
    mat = ObjectsFem.makeMaterialSolid(fd, 'PETG')
    m = mat.Material
    m.update({'Name': 'PETG_FDM_isotropic_approx', 'YoungsModulus': PETG['E'], 'PoissonRatio': PETG['nu'],
              'Density': PETG['rho']})
    mat.Material = m
    an.addObject(mat)
    mesh = ObjectsFem.makeMeshGmsh(fd, 'Mesh')
    mesh.Shape = part
    mesh.CharacteristicLengthMax = lc_max
    mesh.CharacteristicLengthMin = lc_min
    mesh.ElementOrder = '2nd'
    try:
        mesh.SecondOrderLinear = True          # straight-sided tet10: no inverted curved elements at fillets
        mesh.OptimizeStd = True
    except Exception:
        pass
    an.addObject(mesh)
    fd.recompute()
    err = GmshTools(mesh).create_mesh()
    fd.recompute()
    return fd, an, solver, mesh, part, err


def fem_bracket():
    d = doc()
    L['set_angles'](d, 0, 0)
    mp = L['mass_props'](d)
    shape = L['gshape'](d.getObject('PanTiltBracket'))
    shape = shape.Solids[0] if shape.ShapeType != 'Solid' else shape
    workdir = os.path.join(OUT_DIR, 'FEM_Bracket')
    os.makedirs(workdir, exist_ok=True)
    fd, an, solver, mesh, part, err = _fem_doc('FEM_PanTiltBracket_RevB', shape)
    S = part.Shape
    rr = P['ClearM25'] / 2
    pan_holes = _faces(S, lambda f: _cyl(f, rr, V(0, 0, 1)))
    upr = [(fn, S.getElement(fn).Surface.Center) for fn in _faces(S, lambda f: _cyl(f, rr, V(0, 1, 0)))]
    zt = P['Zt']
    upper = [fn for fn, c in upr if c.z > zt]
    lower = [fn for fn, c in upr if c.z < zt]
    right = [fn for fn, c in upr if c.x > 0]
    left = [fn for fn, c in upr if c.x < 0]
    underside = _faces(S, lambda f: 'Plane' in str(type(f.Surface)) and abs(f.BoundBox.ZMax - P['PlateZ']) < 1e-6
                       and abs(f.BoundBox.ZMin - P['PlateZ']) < 1e-6)
    dZ, dY, dX = _dir_line(fd, 'DirZ', (0, 0, 1)), _dir_line(fd, 'DirY', (0, 1, 0)), _dir_line(fd, 'DirX', (1, 0, 0))
    # loads from the model
    names = [n for n, dd in mp.items() if dd['stage'] == 'tilt'] + ['TiltMotor'] + \
            [n for n in mp if n.startswith('HW_TiltStatorScrew')]
    m_l, c_l = L['combined_cg'](mp, names)
    W = m_l * 1e-3 * G_SI                                   # N
    e = c_l.y - P['TiltEncY']                               # mm, CG ahead of the upright inner face
    h = P['StatorPCD'] * math.sin(math.radians(45))         # = 2 * 7.07 vertical distance of the hole rows
    Fc = W * e / h
    T_tilt = 35.0                                           # N mm, motor torque reaction (upper spec value)
    Fq = T_tilt / (2 * h)                                   # per pair (2 couples share T)
    J_pan = L['inertia_about'](mp, names, V(0, 0, 0), V(0, 0, 1)) * 1e-9
    T_pan = J_pan * math.radians(10000.0) * 1e3             # N mm at 10000 deg/s^2
    Fz_pan = T_pan / (2 * (P['StatorPCD'] / 2) * math.cos(math.radians(45)))   # per hole pair (+Y right, -Y left)
    cases = {
        'LC1_gravity_1g': [(lower + upper, W, dZ, True), (upper, Fc, dY, False), (lower, Fc, dY, True)],
        'LC2_tilt_reaction_35Nmm': [(upper, Fq, dX, True), (lower, Fq, dX, False), (right, Fq, dZ, False),
                                    (left, Fq, dZ, True)],
        'LC3_pan_accel_10000dps2': [(right, Fz_pan, dY, False), (left, Fz_pan, dY, True)],
    }
    out = dict(mesh_error=err, nodes=mesh.FemMesh.NodeCount, elements=mesh.FemMesh.VolumeCount,
               load_mass_g=m_l, W_N=W, e_mm=e, couple_force_N=Fc, T_tilt_Nmm=T_tilt, T_pan_Nmm=T_pan,
               J_tiltmotor_payload_about_pan_kg_m2=J_pan, bc={}, material=PETG, allowables=PETG_ALLOW)
    for bcname, fixed in (('A_screw_holes_only', pan_holes), ('B_holes_plus_bonded_underside', pan_holes + underside)):
        rb = {}
        for lc, loads in cases.items():
            res = _fem_run(fd, an, solver, mesh, part, fixed, loads, os.path.join(workdir, bcname + '_' + lc))
            dup = _node_disp(res, mesh, part, upper)
            dlo = _node_disp(res, mesh, part, lower)
            drt = _node_disp(res, mesh, part, right)
            dlt = _node_disp(res, mesh, part, left)
            avg = lambda vs: sum((v for v in vs), V(0, 0, 0)) * (1.0 / len(vs))
            rec = dict(max_disp_mm=max(v.Length for v in res.DisplacementVectors), max_vM_MPa=max(res.vonMises),
                       upper=tuple(avg(dup)), lower=tuple(avg(dlo)), right=tuple(avg(drt)), left=tuple(avg(dlt)))
            if lc.startswith('LC1'):
                th = (avg(dup).y - avg(dlo).y) / h                     # rad, upright rotation about X
                dz = avg(dup + dlo).z
                rec['upright_rot_rad'] = th
                rec['cg_vertical_deflection_mm'] = abs(dz) + abs(th) * e
                rec['f_rayleigh_vertical_Hz'] = math.sqrt(G_MM / rec['cg_vertical_deflection_mm']) / (2 * math.pi)
            if lc.startswith('LC2'):
                th = 0.5 * (abs(avg(dup).x - avg(dlo).x) + abs(avg(drt).z - avg(dlt).z)) / h
                rec['rot_about_tilt_axis_rad'] = th
                rec['k_tilt_stator_Nm_per_rad'] = T_tilt * 1e-3 / th
            if lc.startswith('LC3'):
                th = abs(avg(drt).y - avg(dlt).y) / (2 * (P['StatorPCD'] / 2) * math.cos(math.radians(45)))
                rec['rot_about_Z_rad'] = th
                rec['k_pan_torsion_Nm_per_rad'] = T_pan * 1e-3 / th
            rb[lc] = rec
        # derived frequencies
        stator_mass = P['MotorMass'] - 25.0                     # g, mid estimate (rotor 18-34 g)
        J_stator = 0.5 * stator_mass * (P['MotorD'] / 2) ** 2 * 1e-9
        rb['f_tilt_stator_rocking_Hz'] = math.sqrt(rb['LC2_tilt_reaction_35Nmm']['k_tilt_stator_Nm_per_rad'] / J_stator) / (2 * math.pi)
        rb['f_pan_torsion_Hz'] = math.sqrt(rb['LC3_pan_accel_10000dps2']['k_pan_torsion_Nm_per_rad'] / J_pan) / (2 * math.pi)
        rb['J_tilt_stator_kg_m2'] = J_stator
        s1, s2, s3 = (rb[k]['max_vM_MPa'] for k in cases)
        rb['design_vM_MPa_5g_plus_torques'] = 5 * s1 + s2 + s3
        rb['SF_interlayer'] = PETG_ALLOW['interlayer_MPa'] / rb['design_vM_MPa_5g_plus_torques']
        out['bc'][bcname] = rb
    fd.saveAs(os.path.join(OUT_DIR, 'FEM_PanTiltBracket_RevB2_legacyLoads.FCStd'))
    App.closeDocument(fd.Name)
    App.setActiveDocument(DOC_NAME)
    return out


def fem_adapter():
    d = doc()
    L['set_angles'](d, 0, 0)
    mp = L['mass_props'](d)
    shape = L['gshape'](d.getObject('CameraAdapter'))
    shape = shape.Solids[0] if shape.ShapeType != 'Solid' else shape
    workdir = os.path.join(OUT_DIR, 'FEM_Adapter')
    os.makedirs(workdir, exist_ok=True)
    fd, an, solver, mesh, part, err = _fem_doc('FEM_CameraAdapter_RevB', shape, '1.0 mm', '0.3 mm')
    S = part.Shape
    rr = P['ClearM25'] / 2
    zt = P['Zt']
    flange_holes = _faces(S, lambda f: _cyl(f, rr, V(0, 1, 0)))
    flange_face = _faces(S, lambda f: 'Plane' in str(type(f.Surface)) and abs(f.BoundBox.YMax - P['Yr']) < 1e-6
                         and abs(f.BoundBox.YMin - P['Yr']) < 1e-6)
    # slot faces: faces whose bbox lies inside a slot region of the back plate
    slot_faces = []
    for hy in ('CamHoleY1', 'CamHoleY2'):
        for hx in ('CamHoleX1', 'CamHoleX2'):
            yc = P['CamY'] - P[hy]
            zc = zt + P['CamTopZ'] - P[hx]
            slot_faces += _faces(S, lambda f, yc=yc, zc=zc: f.BoundBox.YMin > yc - 1.3 and f.BoundBox.YMax < yc + 1.3
                                 and f.BoundBox.ZMin > zc - P['SlotAdjust'] - 1.3
                                 and f.BoundBox.ZMax < zc + P['SlotAdjust'] + 1.3
                                 and f.BoundBox.XMax < P['BPFrontX'] + 1e-6 and 'Plane' not in str(type(f.Surface)))
    up = [fn for fn in slot_faces if S.getElement(fn).BoundBox.Center.z > zt + P['CamTopZ'] - 8.25]
    lo = [fn for fn in slot_faces if fn not in up]
    dZ, dY, dX = _dir_line(fd, 'DirZ', (0, 0, 1)), _dir_line(fd, 'DirY', (0, 1, 0)), _dir_line(fd, 'DirX', (1, 0, 0))
    names = ['Camera'] + [n for n in mp if n.startswith(('HW_Standoff', 'HW_Front', 'HW_Rear'))]
    m_c, c_c = L['combined_cg'](mp, names)
    W = m_c * 1e-3 * G_SI
    dx = c_c.x - P['BPFrontX']
    h = P['CamHoleX2'] - P['CamHoleX1']
    Fc = W * dx / h
    cases = {
        'LA1_1g_vertical(-Z)': [(slot_faces, W, dZ, True), (up, Fc, dX, False), (lo, Fc, dX, True)],
        'LA2_1g_along_optical_axis(-X)': [(slot_faces, W, dX, True)],
        'LA3_1g_lateral(-Y)': [(slot_faces, W, dY, True)],
    }
    out = dict(mesh_error=err, nodes=mesh.FemMesh.NodeCount, elements=mesh.FemMesh.VolumeCount, camera_mass_g=m_c,
               W_N=W, cg_ahead_of_backplate_mm=dx, slot_faces=len(slot_faces), material=PETG, allowables=PETG_ALLOW,
               bc={})
    for bcname, fixed in (('A_screw_holes_only', flange_holes), ('B_holes_plus_bonded_flange', flange_holes + flange_face)):
        rb = {}
        for lc, loads in cases.items():
            res = _fem_run(fd, an, solver, mesh, part, fixed, loads, os.path.join(workdir, bcname + '_' + lc[:3]))
            ds = _node_disp(res, mesh, part, slot_faces)
            avg = sum(ds, V(0, 0, 0)) * (1.0 / len(ds))
            defl = avg.Length
            rb[lc] = dict(max_disp_mm=max(v.Length for v in res.DisplacementVectors), max_vM_MPa=max(res.vonMises),
                          slot_mean_disp=tuple(avg), defl_mm=defl,
                          f_rayleigh_Hz=math.sqrt(G_MM / defl) / (2 * math.pi) if defl > 0 else None)
        out['bc'][bcname] = rb
    fd.saveAs(os.path.join(OUT_DIR, 'FEM_CameraAdapter_RevB2_legacyLoads.FCStd'))
    App.closeDocument(fd.Name)
    App.setActiveDocument(DOC_NAME)
    return out


# ----------------------------------------------------------------------------
# 7. FOV study
# ----------------------------------------------------------------------------
FOV_VARIANTS = [
    ('F0 RevB final (pedestal 35, channel wall 22)', {}),
    ('F1 pedestal +10 mm (BaseH 45)', {'BaseH': 45.0}),
    ('F2 no channel outer wall (wall-less cable solution, ChanTopZ 5)', {'ChanTopZ': 5.0}),
    ('F3 camera 6 mm further forward (StandoffH 11)', {'StandoffH': 11.0}),
]


def fov_study(pans=None):
    d = doc()
    pans = pans or list(range(-180, 180, 45))
    base = {k: P[k] for k in ('ChanTopZ', 'BaseH', 'StandoffH')}
    out = []
    for name, ch in FOV_VARIANTS:
        for k, v in ch.items():
            L['set_param'](d, k, v)
        d.recompute()
        bad = [o.Name for o in d.Objects if 'Invalid' in o.State]
        on = L['fov_onset'](d, pans, tol=0.5)
        valid = [r['onset'] for r in on if r.get('onset') is not None]
        mp = L['mass_props'](d)
        tn, pn = L['tilt_payload_names'](mp), L['pan_payload_names'](mp)
        Jt = L['inertia_about'](mp, tn, V(0, 0, P['Zt']), V(0, 1, 0))
        Jp = L['inertia_about'](mp, pn, V(0, 0, 0), V(0, 0, 1))
        mt, ct = L['tilt_frame_cg'](d, mp, tn)
        out.append(dict(variant=name, changes=ch, invalid=bad, onset_per_pan=on,
                        worst_onset=max(valid) if valid else None, best_onset=min(valid) if valid else None,
                        J_tilt_payload_g_mm2=Jt, J_pan_payload_g_mm2=Jp, tilt_cg=(ct.x, ct.z),
                        overall_height=P['Zt'] + 20))
        for k, v in base.items():
            L['set_param'](d, k, v)
        d.recompute()
    return out


# ----------------------------------------------------------------------------
# RevB1-4. Fixed-length camera FFC across the tilt joint: discrete elastica with
#          obstacles, continuation in tilt angle, stability (buckling) check.
# ----------------------------------------------------------------------------
FFC_EI = 10.0           # N mm^2, nominal bending stiffness (estimate 5-20; measure)
FFC_LEN = 65.0          # mm, free length connector exit -> saddle clamp (BOM)
FFC_RMIN = 5.0          # mm, acceptance: minimum bend radius in the moving loop
FFC_CLEAR = 0.2         # mm, acceptance: clearance to every part (surface to surface)
FFC_NSEG = 80
PROGRESS = None          # optional file object for progress lines


class Obstacles(object):
    """Union of closed polygons (holes filled). Signed distance (negative inside) and its gradient."""

    def __init__(self, polys):
        import numpy as np
        A, B, pid = [], [], []
        for k, p in enumerate(polys):
            p = np.asarray(p, dtype=float)
            A.append(p)
            B.append(np.roll(p, -1, axis=0))
            pid.append(np.full(len(p), k))
        self.A, self.B = np.vstack(A), np.vstack(B)
        self.pid = np.concatenate(pid)
        self.D = self.B - self.A
        self.DD = (self.D ** 2).sum(1) + 1e-18
        self.M = np.zeros((len(self.A), len(polys)))
        self.M[np.arange(len(self.A)), self.pid] = 1.0

    def sdist(self, Pn):
        import numpy as np
        AP = Pn[:, None, :] - self.A[None, :, :]
        t = np.clip((AP * self.D[None]).sum(2) / self.DD[None], 0.0, 1.0)
        Vv = AP - t[..., None] * self.D[None]
        d2 = (Vv ** 2).sum(2)
        j = d2.argmin(1)
        idx = np.arange(len(Pn))
        d = np.sqrt(d2[idx, j])
        g = Vv[idx, j] / np.maximum(d, 1e-12)[:, None]
        ya, yb = self.A[:, 1][None], self.B[:, 1][None]
        py, px = Pn[:, 1][:, None], Pn[:, 0][:, None]
        dy = yb - ya
        xint = self.A[:, 0][None] + (py - ya) * self.D[:, 0][None] / np.where(np.abs(dy) < 1e-15, 1e-15, dy)
        cross = ((ya > py) != (yb > py)) & (px < xint)
        inside = (np.mod(cross.astype(float) @ self.M, 2.0) > 0.5).any(1)
        s = np.where(inside, -1.0, 1.0)
        return s * d, s[:, None] * g, self.pid[j]


def band_obstacles(d, n_slices=9):
    """2-D obstacles in the FFC band (x, z relative to the tilt axis): sections of every tilt- and
    pan-stage part at n_slices Y positions across the band, holes filled; plus a 'floor' = highest
    stationary part under the band for any pan angle (stop block top)."""
    L['set_angles'](d, 0, 0)
    y0, y1 = L['ffc_band']()
    zt = P['Zt']
    ys = [y0 + 0.02 + (y1 - y0 - 0.04) * k / (n_slices - 1) for k in range(n_slices)]
    out = {'tilt': [], 'pan': []}
    names = {'tilt': set(), 'pan': set()}
    for n, g in L['physical_objects'](d).items():
        if g not in ('tilt', 'pan') or n in L['VIRTUAL']:
            continue
        sh = L['gshape'](d.getObject(n))
        bb = sh.BoundBox
        if bb.YMax < y0 or bb.YMin > y1:
            continue
        seen = set()
        for so in sh.Solids:
            if so.BoundBox.YMax < y0 or so.BoundBox.YMin > y1:
                continue
            for y in ys:
                if not (so.BoundBox.YMin <= y <= so.BoundBox.YMax):
                    continue
                try:
                    wires = so.slice(V(0, 1, 0), y)
                except Exception:
                    continue
                for w in wires:
                    if not w.isClosed():
                        continue
                    pts = [(p.x, p.z - zt) for p in w.discretize(Deflection=0.02)]
                    if len(pts) < 3:
                        continue
                    if abs(pts[0][0] - pts[-1][0]) < 1e-9 and abs(pts[0][1] - pts[-1][1]) < 1e-9:
                        pts = pts[:-1]
                    key = tuple(round(c, 2) for c in (min(p[0] for p in pts), min(p[1] for p in pts),
                                                      max(p[0] for p in pts), max(p[1] for p in pts), len(pts)))
                    if key in seen:
                        continue
                    seen.add(key)
                    out[g].append((n, pts))
                    names[g].add(n)
    zf = P['PanStopZ1'] + 0.5 - zt
    out['pan'].append(('floor: stop block top (any pan angle)', [(-80.0, zf - 30), (80.0, zf - 30), (80.0, zf),
                                                              (-80.0, zf)]))
    return out, dict(band=(y0, y1), slices=ys, names={k: sorted(v) for k, v in names.items()})


def _rot_polys(polys, deg):
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[(c * x - s_ * z, s_ * x + c * z) for x, z in p] for _, p in polys]


def ffc_clamps(tilt_deg):
    """Start (camera connector exit, rotates with tilt) and end (saddle clamp edge) poses."""
    xs, zs = P['CamX'] - 1.0, P['CamTopZ'] - 23.49
    c, s_ = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
    q0 = (c * xs - s_ * zs, s_ * xs + c * zs, -math.pi / 2 + math.radians(tilt_deg))
    q1 = (P['SaddleW'] / 2.0, -P['SaddleTopRel'] + P['FFCT'] / 2.0, math.pi)
    return q0, q1


class Elastica(object):
    """Inextensible planar rod of length Lr, N equal segments, clamped (position + tangent) at both
    ends; energy = bending EI/2 int k^2 ds + gravity (w per length, -z); obstacle constraints."""

    def __init__(self, Lr, EI, w, N=FFC_NSEG, clear=None, skip0=1.5, skip1=0.5):
        self.L, self.EI, self.w, self.N = Lr, EI, w, N
        self.h = Lr / N
        self.clear = (P['FFCT'] / 2.0 + FFC_CLEAR) if clear is None else clear
        self.k0 = int(math.ceil(skip0 / self.h))
        self.k1 = N - int(math.ceil(skip1 / self.h))

    def nodes(self, phi, A):
        import numpy as np
        u = np.stack([np.cos(phi), np.sin(phi)], 1) * self.h
        return np.vstack([A, A + np.cumsum(u, 0)])

    def solve(self, phi_init, q0, q1, obst, maxiter=400):
        import numpy as np
        from scipy.optimize import minimize
        N, h, EI, w = self.N, self.h, self.EI, self.w
        A, E = np.array(q0[:2]), np.array(q1[:2])
        th0, th1 = q0[2], q1[2]
        ks = np.arange(self.k0, self.k1 + 1)
        coef_g = w * h * h * (N - np.arange(N) - 0.5)          # d(E_grav)/d(phi_j) = coef_g * cos(phi_j)

        def full(x):
            return np.concatenate([[th0], x, [th1]])

        def f(x):
            p = full(x)
            dp = np.diff(p)
            zmid = A[1] + h * (np.concatenate([[0.0], np.cumsum(np.sin(p))[:-1]]) + 0.5 * np.sin(p))
            return 0.5 * EI / h * (dp ** 2).sum() + w * h * zmid.sum()

        def fg(x):
            p = full(x)
            dp = np.diff(p)
            gb = np.zeros(N)
            gb[:-1] -= dp
            gb[1:] += dp
            gb *= EI / h
            gg = coef_g * np.cos(p)
            return (gb + gg)[1:-1]

        def ceq(x):
            p = full(x)
            return A + h * np.array([np.cos(p).sum(), np.sin(p).sum()]) - E

        def ceq_j(x):
            p = full(x)
            return h * np.stack([-np.sin(p), np.cos(p)])[:, 1:-1]

        def cin(x):
            Pn = self.nodes(full(x), A)[ks]
            sd = obst.sdist(Pn)[0]
            return sd - self.clear

        def cin_j(x):
            p = full(x)
            Pn = self.nodes(p, A)[ks]
            _, g, _ = obst.sdist(Pn)
            T = h * np.stack([-np.sin(p), np.cos(p)], 1)        # N x 2
            Jm = g @ T.T                                        # nk x N
            mask = np.arange(N)[None, :] < ks[:, None]
            return (Jm * mask)[:, 1:-1]

        res = minimize(f, np.asarray(phi_init[1:-1], dtype=float), jac=fg, method='SLSQP',
                       constraints=[dict(type='eq', fun=ceq, jac=ceq_j), dict(type='ineq', fun=cin, jac=cin_j)],
                       options=dict(maxiter=maxiter, ftol=1e-10))
        x = res.x
        p = full(x)
        pts = self.nodes(p, A)
        sd, g, pid = obst.sdist(pts[ks])
        kap = np.abs(np.diff(p)) / h
        info = dict(success=bool(res.success), msg=res.message, nit=int(res.nit), energy=float(f(x)),
                    bending=float(0.5 * EI / h * (np.diff(p) ** 2).sum()), end_err=float(np.abs(ceq(x)).max()),
                    min_clear=float(sd.min() - P['FFCT'] / 2.0), min_clear_node=int(ks[sd.argmin()]),
                    R_min=float(1.0 / max(kap.max(), 1e-9)), R_min_at_s=float((kap.argmax() + 1) * h),
                    M0=float(EI * (p[1] - p[0]) / h), M1=float(EI * (p[-1] - p[-2]) / h))
        info['stable_eig'] = self.stability(p, A, obst, ks)
        return p, pts, info

    def stability(self, p, A, obst, ks, act_tol=0.02):
        """Smallest eigenvalue of the Hessian of the Lagrangian reduced to the tangent space of the
        equality + active obstacle constraints.  > 0: stable equilibrium (no buckling / snap-through)."""
        import numpy as np
        N, h, EI, w = self.N, self.h, self.EI, self.w
        n = N - 2
        H = np.zeros((N, N))
        i = np.arange(N - 1)
        H[i, i] += EI / h
        H[i + 1, i + 1] += EI / h
        H[i, i + 1] -= EI / h
        H[i + 1, i] -= EI / h
        H += np.diag(-w * h * h * (N - np.arange(N) - 0.5) * np.sin(p))
        gradE = (H[:, :] @ np.zeros(N))                       # placeholder (recomputed below)
        dp = np.diff(p)
        gb = np.zeros(N)
        gb[:-1] -= dp
        gb[1:] += dp
        gradE = gb * EI / h + w * h * h * (N - np.arange(N) - 0.5) * np.cos(p)
        Jeq = h * np.stack([-np.sin(p), np.cos(p)])           # 2 x N
        pts = self.nodes(p, A)[ks]
        sd, g, _ = obst.sdist(pts)
        act = np.where(sd - self.clear < act_tol)[0]
        T = h * np.stack([-np.sin(p), np.cos(p)], 1)
        Jin = (g @ T.T) * (np.arange(N)[None, :] < ks[:, None])
        J = np.vstack([Jeq, Jin[act]])[:, 1:-1]
        lam = np.linalg.lstsq(J.T, gradE[1:-1], rcond=None)[0]
        Hl = H[1:-1, 1:-1] - lam[0] * np.diag(-h * np.cos(p))[1:-1, 1:-1] - lam[1] * np.diag(-h * np.sin(p))[1:-1, 1:-1]
        u, sv, vt = np.linalg.svd(J)
        rank = int((sv > 1e-9 * sv.max()).sum())
        Z = vt[rank:].T
        if Z.shape[1] == 0:
            return dict(min_eig=None, active=int(len(act)))
        ev = np.linalg.eigvalsh(Z.T @ Hl @ Z)
        return dict(min_eig=float(ev[0]), active=int(len(act)), dof=int(Z.shape[1]))


def _resample_curve(pts, N):
    import numpy as np
    pts = np.asarray(pts, dtype=float)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    t = np.linspace(0, s[-1], N + 1)
    xy = np.stack([np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])], 1)
    d = np.diff(xy, axis=0)
    return np.unwrap(np.arctan2(d[:, 1], d[:, 0])), s[-1]


def _initial_dubins(q0, q1, obst, clear, Rs=(5.0, 4.0, 6.0, 3.0)):
    """Shortest collision-free Dubins path (as in Rev B) -> starting shape for the length homotopy."""
    import numpy as np
    for R in Rs:
        for length, wrd, seg in dubins_words(q0, q1, R):
            pts = np.array(dubins_points(q0, wrd, seg, R, step=0.25))
            inner = pts[6:-2]
            if len(inner) and obst.sdist(inner)[0].min() > clear:
                return pts, dict(word=wrd, length=length, R=R)
    return None, None


def _solve_at(el, phi0, q0, q1, obst, tries=3):
    p, pts, info = el.solve(phi0, q0, q1, obst)
    k = 1
    while (not info['success'] or info['end_err'] > 1e-6) and k < tries:
        p, pts, info = el.solve(p, q0, q1, obst, maxiter=800)
        k += 1
    return p, pts, info


def ffc_fixed_length(Lr=FFC_LEN, EI=FFC_EI, step=1.0, sweep=True, obst_data=None, d=None, tag='nominal'):
    """Fixed-length FFC loop between the camera connector and the saddle clamp.
    1) tilt 0: shortest collision-free Dubins path, then length homotopy (L_dubins -> Lr);
    2) continuation 0 -> +stop -> -stop -> 0 in 'step' degrees, warm-started (quasi-static motion);
    3) at each pose: min bend radius, clearance, stability eigenvalue, clamp moments;
    4) cable torque on the tilt joint = -dE/d(tilt) along the path; hysteresis up vs. down."""
    import numpy as np
    d = d or doc()
    if obst_data is None:
        obst_data = band_obstacles(d)
    polys, meta = obst_data
    w = P['CableDensity'] * 1e-3 * P['FFCW'] * P['FFCT'] * 9.81e-3          # N/mm
    el = Elastica(Lr, EI, w)
    ts = L['tilt_stop_angles']()
    t_hi, t_lo = ts['+'], ts['-']

    def obst_at(t):
        return Obstacles(_rot_polys(polys['tilt'], t) + [p for _, p in polys['pan']])

    q0, q1 = ffc_clamps(0.0)
    ob = obst_at(0.0)
    dub, dmeta = _initial_dubins(q0, q1, ob, el.clear)
    if dub is None:
        return dict(tag=tag, error='no collision-free Dubins start path at tilt 0')
    # length homotopy at tilt 0
    phi, L0 = _resample_curve(dub, FFC_NSEG)
    phi[0], phi[-1] = q0[2], q1[2] + 2 * math.pi * round((phi[-1] - q1[2]) / (2 * math.pi))
    hom = []
    Ls = list(np.arange(L0 * 1.03, Lr, 2.0)) + [Lr]
    th1 = phi[-1]
    for Lk in Ls:
        elk = Elastica(Lk, EI, w)
        p, pts, info = _solve_at(elk, phi, q0, (q1[0], q1[1], th1), ob)
        phi = p
        hom.append(dict(L=float(Lk), ok=info['success'], R_min=info['R_min'], clear=info['min_clear']))
    q1u = (q1[0], q1[1], th1)
    # continuation in tilt
    hi_g = math.floor(t_hi / step + 1e-9) * step
    lo_g = math.ceil(t_lo / step - 1e-9) * step
    up = [float(x) for x in np.arange(0.0, hi_g + 1e-9, step)] + ([t_hi] if t_hi > hi_g + 1e-6 else [])
    down = [float(x) for x in np.arange(hi_g if t_hi > hi_g + 1e-6 else hi_g - step, lo_g - 1e-9, -step)] + \
        ([t_lo] if t_lo < lo_g - 1e-6 else [])
    ret = [float(x) for x in np.arange(lo_g if t_lo < lo_g - 1e-6 else lo_g + step, 1e-9, step)]
    path = up + down + ret
    n_up, n_down = len(up), len(up) + len(down)
    rows, curves = [], {}
    prev_pts, prev_E, prev_t = None, None, None
    for i, t in enumerate(path):
        t = float(t)
        q0, _ = ffc_clamps(t)
        phi[0] = q0[2]
        p, pts, info = _solve_at(el, phi, q0, q1u, obst_at(t))
        phi = p
        jump = float(np.abs(pts - prev_pts).max()) if prev_pts is not None else 0.0
        tq = None
        if prev_E is not None and abs(t - prev_t) > 1e-9:
            tq = -(info['energy'] - prev_E) / math.radians(t - prev_t)      # N mm (mid-step estimate)
        leg = 'up' if i < n_up else ('down' if i < n_down else 'return')
        rows.append(dict(tilt=t, leg=leg, ok=info['success'] and info['end_err'] < 1e-5, R_min=info['R_min'],
                         R_min_at_s=info['R_min_at_s'], clear=info['min_clear'], energy=info['energy'],
                         stable=info['stable_eig']['min_eig'], active=info['stable_eig']['active'],
                         jump_mm=jump, torque_Nmm=tq, M_camera_Nmm=info['M0'], M_saddle_Nmm=info['M1'],
                         zmin=float(pts[:, 1].min()), xmin=float(pts[:, 0].min()), xmax=float(pts[:, 0].max())))
        if PROGRESS:
            PROGRESS.write('%s %s %.2f ok=%s R=%.2f c=%.3f\n' % (tag, leg, t, info['success'], info['R_min'],
                                                                 info['min_clear']))
            PROGRESS.flush()
        key = '%s_%.2f' % (leg, t)
        curves[key] = pts.tolist()
        prev_pts, prev_E, prev_t = pts, info['energy'], t
    # hysteresis: compare up/down legs at equal angles
    by = {}
    for r in rows:
        by.setdefault(round(r['tilt'], 3), {})[r['leg']] = r
    hyst = []
    for t, dd in sorted(by.items()):
        if 'up' in dd and 'down' in dd:
            a, b = curves['up_%.2f' % t], curves['down_%.2f' % t]
            hyst.append((t, float(np.abs(np.array(a) - np.array(b)).max())))
        elif 'down' in dd and 'return' in dd:
            a, b = curves['down_%.2f' % t], curves['return_%.2f' % t]
            hyst.append((t, float(np.abs(np.array(a) - np.array(b)).max())))
    ok_rows = [r for r in rows if r['ok']]
    summ = dict(all_converged=len(ok_rows) == len(rows),
                R_min=min(r['R_min'] for r in rows), R_min_tilt=min(rows, key=lambda r: r['R_min'])['tilt'],
                clear_min=min(r['clear'] for r in rows), clear_min_tilt=min(rows, key=lambda r: r['clear'])['tilt'],
                stable_all=all((r['stable'] is None) or r['stable'] > 0 for r in rows),
                min_stable_eig=min(r['stable'] for r in rows if r['stable'] is not None),
                max_jump_mm=max(r['jump_mm'] for r in rows), max_hysteresis_mm=max(h_[1] for h_ in hyst) if hyst else 0,
                torque_abs_max_Nmm=max(abs(r['torque_Nmm']) for r in rows if r['torque_Nmm'] is not None))
    sw_lo, sw_hi = -85.0, 85.0
    in_sw = [r for r in rows if sw_lo - 1e-6 <= r['tilt'] <= sw_hi + 1e-6]
    summ['software_range'] = dict(R_min=min(r['R_min'] for r in in_sw), clear_min=min(r['clear'] for r in in_sw),
                                  torque_abs_max_Nmm=max(abs(r['torque_Nmm']) for r in in_sw
                                                         if r['torque_Nmm'] is not None))
    summ['verdict'] = 'PASS' if (summ['all_converged'] and summ['R_min'] >= FFC_RMIN - 1e-6 and
                                 summ['clear_min'] >= FFC_CLEAR - 1e-3 and summ['stable_all'] and
                                 summ['max_jump_mm'] < 3.0) else 'FAIL'
    return dict(tag=tag, L=Lr, EI=EI, w_N_per_mm=w, step=step, stops=ts, dubins_start=dmeta, homotopy=hom,
                obstacles=meta, summary=summ, rows=rows, hysteresis=hyst, curves=curves,
                acceptance=dict(R_min=FFC_RMIN, clearance=FFC_CLEAR, jump_mm=3.0),
                notes=['Planar model in the plane normal to the tilt axis: both clamps (connector, saddle) hold '
                       'the FFC with its width parallel to the tilt axis over the same Y band, so the '
                       'equilibrium is twist-free; twist would only come from tolerances.',
                       'Obstacles: sections of all tilt- and pan-stage parts (incl. CB_ accessories) at 9 Y '
                       'positions across the 16 mm band, holes filled; floor = stop block top for any pan angle.',
                       'Quasi-static: inertia and damping of the FFC are neglected (mass 6 mg/mm).',
                       'Stability: smallest eigenvalue of the reduced Hessian of the Lagrangian (> 0 stable).'])


def ffc_sensitivity(obst_data=None, d=None):
    d = d or doc()
    obst_data = obst_data or band_obstacles(d)
    out = []
    for Lr, EI in ((60.0, FFC_EI), (70.0, FFC_EI), (FFC_LEN, 5.0), (FFC_LEN, 20.0)):
        r = ffc_fixed_length(Lr, EI, step=5.0, obst_data=obst_data, d=d, tag='L%g_EI%g' % (Lr, EI))
        r.pop('curves', None)
        out.append(r)
    return out


def ffc_ribbon(pts, y0, w, t, s0=0.0, s1=None):
    """3-D ribbon solid (pan-stage frame) from a 2-D centre-line (x, z rel. tilt axis)."""
    import numpy as np
    pts = np.asarray(pts, dtype=float)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    s1 = s[-1] if s1 is None else s1
    keep = (s >= s0 - 1e-9) & (s <= s1 + 1e-9)
    q = pts[keep]
    d_ = np.gradient(q, axis=0)
    nrm = np.stack([-d_[:, 1], d_[:, 0]], 1)
    nrm /= np.linalg.norm(nrm, axis=1)[:, None]
    a = q + nrm * t / 2
    b = q - nrm * t / 2
    poly = [V(x, y0, z + P['Zt']) for x, z in a] + [V(x, y0, z + P['Zt']) for x, z in b[::-1]]
    poly.append(poly[0])
    face = Part.Face(Part.makePolygon(poly))
    return face.extrude(V(0, w, 0))


def ffc_3d_check(res, angles=None, pans=(0.0, -120.0, 155.0, -155.0)):
    """Exact 3-D clearance of the solved FFC ribbon (clamp zones excluded) to every physical part."""
    d = doc()
    y0, y1 = L['ffc_band']()
    rows = []
    curves = res['curves']
    keys = [k for k in curves if k.startswith('up_') or k.startswith('down_')]
    if angles is None:
        angles = sorted({round(float(k.split('_')[1]), 2) for k in keys})
        angles = [a for a in angles if abs(a % 5.0) < 1e-6 or abs(abs(a) - 85) < 1e-6 or a in
                  (round(res['stops']['+'], 2), round(res['stops']['-'], 2))]
    phys = L['physical_objects'](d)
    for t in angles:
        k = 'up_%.2f' % t if ('up_%.2f' % t) in curves else 'down_%.2f' % t
        if k not in curves:
            continue
        rib = ffc_ribbon(curves[k], y0, y1 - y0, P['FFCT'], s0=1.5, s1=res['L'] - 0.5)
        for pan in pans:
            L['set_angles'](d, pan, t)
            pl = d.getObject('PanStage').getGlobalPlacement()
            r = rib.copy()
            r.Placement = pl.multiply(r.Placement)
            best = (1e9, None)
            for n, g in phys.items():
                if n in L['VIRTUAL']:
                    continue
                sh = L['gshape'](d.getObject(n))
                gap = L['bbox_gap'](r, sh)
                if gap > best[0] or gap > 6.0:
                    continue
                try:
                    dist = r.distToShape(sh)[0]
                except Exception:
                    dist = None
                if dist is not None and dist < best[0]:
                    best = (dist, n)
            rows.append(dict(tilt=t, pan=pan, min_dist=best[0], nearest=best[1]))
    L['set_angles'](d, 0, 0)
    worst = min(rows, key=lambda r: r['min_dist'])
    return dict(rows=rows, worst=worst, verdict='PASS' if worst['min_dist'] >= FFC_CLEAR - 1e-3 else 'FAIL')


def show_ffc_loop(res, tilt=0.0, name='CBX_FFCTiltLoop'):
    """Insert / update the solved loop as a display object in the pan stage (not used in mass / collision)."""
    d = doc()
    y0, y1 = L['ffc_band']()
    key = min((k for k in res['curves'] if k.startswith(('up_', 'down_'))),
              key=lambda k: abs(float(k.split('_')[1]) - tilt))
    rib = ffc_ribbon(res['curves'][key], y0, y1 - y0, P['FFCT'])
    o = d.getObject(name)
    if o is None:
        o = d.addObject('Part::Feature', name)
        d.getObject('PanStage').addObject(o)
    o.Shape = rib
    L['set_color'](o, L['C_FFC'])
    d.recompute()
    return o


# ----------------------------------------------------------------------------
# RevB1-2/3. FEM on the final fused geometry: modal analysis with a lumped rigid load,
#            mesh convergence, unit-load stiffness of every end stop, base / pedestal.
#            The CalculiX input written by FreeCAD is extended with *RIGID BODY + MASS
#            elements (point-mass cluster reproducing mass, CG and inertia of the load).
# ----------------------------------------------------------------------------
MESHES = {'coarse': ('2.0 mm', '0.5 mm'), 'medium': ('1.4 mm', '0.35 mm'), 'fine': ('1.0 mm', '0.25 mm')}
T_MOTOR_STALL = 60.0     # N mm: 34 mN m spec test point x (12 V / 9 ohm = 1.33 A) / 0.8 A  -> estimate
RHO_T = 1e-9             # g/mm^3 -> t/mm^3 factor used by the CalculiX writer (mm, N, s, t)


def _fem_setup(name, shape, lc, analysis='static'):
    fd, an, solver, mesh, part, err = _fem_doc(name, shape, lc[0], lc[1])
    solver.AnalysisType = analysis
    if analysis == 'frequency':
        solver.EigenmodesCount = 8
        solver.EigenmodeLowLimit = 0.0
        solver.EigenmodeHighLimit = 1e6
    fd.recompute()
    return fd, an, solver, mesh, part, err


def _fem_write(fd, an, solver, part, fixed_faces, loads, workdir, selfweight=False):
    import ObjectsFem
    from femtools import ccxtools
    for o in list(an.Group):
        if o.TypeId in ('Fem::ConstraintFixed', 'Fem::ConstraintForce') or 'SelfWeight' in o.Name:
            an.removeObject(o)
            fd.removeObject(o.Name)
    fx_ = ObjectsFem.makeConstraintFixed(fd, 'Fixed')
    fx_.References = [(part, tuple(fixed_faces))]
    an.addObject(fx_)
    if selfweight:
        an.addObject(ObjectsFem.makeConstraintSelfWeight(fd, 'SelfWeight'))
    for k, (faces, F, dirline, rev) in enumerate(loads):
        f = ObjectsFem.makeConstraintForce(fd, 'Force%d' % k)
        f.References = [(part, tuple(faces))]
        f.Force = '%.9f N' % F
        f.Direction = (dirline, ['Edge1'])
        f.Reversed = rev
        an.addObject(f)
    fd.recompute()
    os.makedirs(workdir, exist_ok=True)
    fea = ccxtools.FemToolsCcx(analysis=an, solver=solver)
    fea.setup_working_dir(workdir)
    fea.update_objects()
    ccx = os.path.normpath(os.path.join(App.getHomePath(), 'bin', 'ccx.exe'))
    if os.path.exists(ccx):
        App.ParamGet('User parameter:BaseApp/Preferences/Mod/Fem/Ccx').SetString('ccxBinaryPath', ccx)
    fea.setup_ccx(ccx_binary=ccx if os.path.exists(ccx) else None)
    msg = fea.check_prerequisites()
    if msg:
        raise RuntimeError('FEM prerequisites: %s' % msg)
    fea.purge_results()
    fea.write_inp_file()
    return fea


def _mass_cluster(m_g, cg, I_cg, d=12.0):
    """7 point masses (centre + pairs on the global axes at +/- d) with mass m, CG cg and the
    diagonal of the inertia tensor about the CG (g mm^2).  Returns [(mass_g, (x, y, z))]."""
    Ixx, Iyy, Izz = I_cg
    while True:
        mx = (Iyy + Izz - Ixx) / (4 * d * d)
        my = (Ixx + Izz - Iyy) / (4 * d * d)
        mz = (Ixx + Iyy - Izz) / (4 * d * d)
        m0 = m_g - 2 * (mx + my + mz)
        if m0 >= 0 or d > 200:
            break
        d *= 1.25
    pts = [(m0, cg)]
    for (mm, e) in ((mx, (1, 0, 0)), (my, (0, 1, 0)), (mz, (0, 0, 1))):
        for sgn in (1, -1):
            pts.append((max(mm, 0.0), (cg[0] + sgn * d * e[0], cg[1] + sgn * d * e[1], cg[2] + sgn * d * e[2])))
    return pts, d


def _inp_add_rigid_load(fea, mesh, tie_nodes, cluster, cload=None):
    """Insert a rigid body (tie nodes + mass points) and MASS elements before the first *STEP.
    cload: optional list of (dof, value) applied at the reference node in the step."""
    path = fea.inp_file_name
    txt = open(path).read()
    nmax = max(mesh.FemMesh.Nodes.keys())
    fm_ = mesh.FemMesh
    emax = max(list(fm_.Volumes) + list(fm_.Faces) + list(fm_.Edges)) + 1000
    ref, rot = nmax + 1, nmax + 2
    lines = ['** RevB1 lumped rigid load', '*NODE', '%d, %.6f, %.6f, %.6f' % ((ref,) + tuple(cluster[0][1])),
             '%d, %.6f, %.6f, %.6f' % ((rot,) + tuple(cluster[0][1]))]
    mids = []
    for k, (m, p) in enumerate(cluster[1:]):
        nid = nmax + 3 + k
        mids.append((nid, m, p))
        lines.append('%d, %.6f, %.6f, %.6f' % (nid, p[0], p[1], p[2]))
    lines.append('*NSET,NSET=NLOADTIE')
    allnodes = list(tie_nodes) + [n for n, _, _ in mids]
    for i in range(0, len(allnodes), 12):
        lines.append(', '.join(str(n) for n in allnodes[i:i + 12]))
    lines.append('*RIGID BODY,NSET=NLOADTIE,REF NODE=%d,ROT NODE=%d' % (ref, rot))
    eid = emax + 1
    for k, (nid, m, p) in enumerate([(ref, cluster[0][0], None)] + mids):
        lines.append('*ELEMENT,TYPE=MASS,ELSET=EM%d' % k)
        lines.append('%d, %d' % (eid + k, nid))
        lines.append('*MASS,ELSET=EM%d' % k)
        lines.append('%.6e' % max(m * 1e-6, 1e-15))                     # g -> t (mm-N-s-t system)
    i = txt.find('\n*STEP') + 1
    txt = txt[:i] + '\n'.join(lines) + '\n' + txt[i:]
    if cload:
        j = txt.find('*END STEP')
        add = ['*CLOAD'] + ['%d, %d, %.9f' % (ref, dof, v) for dof, v in cload]
        add += ['*NODE PRINT,NSET=NREFOUT', 'U']
        txt = txt[:j] + '\n'.join(add) + '\n' + txt[j:]
        k = txt.find('\n*STEP') + 1
        txt = txt[:k] + '*NSET,NSET=NREFOUT\n%d, %d\n' % (ref, rot) + txt[k:]
    open(path, 'w').write(txt)
    return ref, rot


def _ccx_run(fea):
    import subprocess
    wd = fea.working_dir
    job = os.path.splitext(os.path.basename(fea.inp_file_name))[0]
    p = subprocess.run([fea.ccx_binary, '-i', job], cwd=wd, capture_output=True, text=True, timeout=3600,
                       env=dict(os.environ, OMP_NUM_THREADS='4', CCX_NPROC_EQUATION_SOLVER='4'))
    if p.returncode != 0 or 'ERROR' in p.stdout:
        raise RuntimeError('ccx failed: ' + p.stdout[-1500:])
    return os.path.join(wd, job + '.dat'), os.path.join(wd, job + '.frd'), p.stdout


def _parse_eigen(dat):
    txt = open(dat).read()
    modes, part = [], {}
    if 'E I G E N V A L U E   O U T P U T' in txt:
        blk = txt.split('E I G E N V A L U E   O U T P U T')[1].split('P A R T I C I P A T I O N')[0]
        for ln in blk.splitlines():
            s = ln.split()
            if len(s) >= 5 and s[0].isdigit():
                modes.append(dict(mode=int(s[0]), freq_Hz=float(s[3])))
    if 'E F F E C T I V E   M O D A L   M A S S' in txt:
        blk = txt.split('E F F E C T I V E   M O D A L   M A S S')[1]
        for ln in blk.splitlines():
            s = ln.split()
            if len(s) == 7 and s[0].isdigit():
                part[int(s[0])] = [float(v) for v in s[1:]]
        tot = None
        for ln in blk.splitlines():
            if 'TOTAL' in ln:
                try:
                    tot = [float(v) for v in ln.split()[1:7]]
                except ValueError:
                    pass
                break
        for m in modes:
            if m['mode'] in part:
                em = part[m['mode']]
                m['eff_mass_t'] = em
                if tot:
                    fr = [em[i] / tot[i] if tot[i] else 0.0 for i in range(6)]
                    m['eff_mass_fraction'] = fr
                    # rotations are about the global origin (on the pan axis): only RZ is meaningful (pan torsion)
                    m['dominant'] = max(((fr[0], 'X'), (fr[1], 'Y'), (fr[2], 'Z'), (fr[5], 'RZ')))[1]
    return modes


def _parse_node_disp(dat, node):
    txt = open(dat).read()
    if 'displacements (vx,vy,vz)' not in txt:
        return None
    blk = txt.split('displacements (vx,vy,vz)')[1]
    for ln in blk.splitlines():
        s = ln.split()
        if len(s) == 4 and s[0] == str(node):
            return [float(v) for v in s[1:]]
    return None


def _frd_max_vm(frd):
    """Max von Mises from the .frd stress block (nodal)."""
    mx = 0.0
    with open(frd) as f:
        inblk = False
        for ln in f:
            if ln.startswith(' -4  STRESS'):
                inblk = True
                continue
            if inblk:
                if ln.startswith(' -3'):
                    break
                if ln.startswith(' -1'):
                    v = [float(ln[13 + 12 * i:25 + 12 * i]) for i in range(6)]
                    sx, sy, sz, txy, tyz, tzx = v
                    vm = math.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2) +
                                   3 * (txy ** 2 + tyz ** 2 + tzx ** 2))
                    mx = max(mx, vm)
    return mx


def _frd_face_disp(frd, nodes):
    """Mean displacement vector of the given nodes from the .frd DISP block."""
    nodes = set(nodes)
    acc, n = [0.0, 0.0, 0.0], 0
    with open(frd) as f:
        inblk = False
        for ln in f:
            if ln.startswith(' -4  DISP'):
                inblk = True
                continue
            if inblk:
                if ln.startswith(' -3'):
                    break
                if ln.startswith(' -1'):
                    nid = int(ln[3:13])
                    if nid in nodes:
                        for i in range(3):
                            acc[i] += float(ln[13 + 12 * i:25 + 12 * i])
                        n += 1
    return [a / max(n, 1) for a in acc], n


def _load_props(d, mp):
    """Tilt motor + tilt stage + tilt stator screws: mass, CG, inertia (diagonal, global axes, about CG)."""
    names = [n for n, dd in mp.items() if dd['stage'] == 'tilt'] + ['TiltMotor'] + \
            [n for n in mp if n.startswith('HW_TiltStatorScrew')]
    m, c = L['combined_cg'](mp, names)
    I = [L['inertia_about'](mp, names, c, ax) for ax in (V(1, 0, 0), V(0, 1, 0), V(0, 0, 1))]
    return names, m, c, I


def fem_bracket_b1(meshes=('coarse', 'medium', 'fine'), unit_mesh='medium'):
    """Bracket (final fused Rev B.1 body): modal with lumped rigid load, static 1 g with the same
    load model (Rayleigh estimate from the static deflection of the load CG), mesh convergence;
    unit loads on the drop-arm stop face and on a tilt stop pad."""
    d = doc()
    L['set_angles'](d, 0, 0)
    mp = L['mass_props'](d)
    shape = L['gshape'](d.getObject('PanTiltBracket'))
    assert len(shape.Solids) == 1, 'bracket is not a single solid'
    names, m_l, c_l, I_l = _load_props(d, mp)
    cluster, dcl = _mass_cluster(m_l, (c_l.x, c_l.y, c_l.z), I_l)
    out = dict(load=dict(names=names, mass_g=m_l, cg=(c_l.x, c_l.y, c_l.z), I_cg_g_mm2=I_l, cluster_d_mm=dcl),
               bracket_mass_g=mp['PanTiltBracket']['mass'], meshes={}, material=PETG)
    rr = P['ClearM25'] / 2
    for mk in meshes:
        lc = MESHES[mk]
        res_m = {}
        fd, an, solver, mesh, part, err = _fem_setup('FEMB_%s' % mk, shape, lc, 'frequency')
        for an_type in ('frequency', 'static'):
            solver.AnalysisType = an_type
            fd.recompute()
            S = part.Shape
            pan_holes = _faces(S, lambda f: _cyl(f, rr, V(0, 0, 1)))
            upr = _faces(S, lambda f: _cyl(f, rr, V(0, 1, 0)))
            underside = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and
                               abs(f.BoundBox.ZMax - P['PlateZ']) < 1e-6 and abs(f.BoundBox.ZMin - P['PlateZ']) < 1e-6)
            upr_face = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and
                              abs(f.BoundBox.YMax - P['TiltEncY']) < 1e-6 and abs(f.BoundBox.YMin - P['TiltEncY']) < 1e-6)
            fm = mesh.FemMesh
            hole_nodes = sorted({n for fn in upr for n in fm.getNodesByFace(S.getElement(fn))})
            face_nodes = sorted({n for fn in upr_face for n in fm.getNodesByFace(S.getElement(fn))})
            for bc, fixed, tie in (('A', pan_holes, hole_nodes), ('B', pan_holes + underside, hole_nodes + face_nodes)):
                wd = os.path.join(OUT_DIR, 'FEM_RevB2', 'bracket_%s_%s_%s' % (mk, an_type[:4], bc))
                fea = _fem_write(fd, an, solver, part, fixed, [], wd, selfweight=(an_type == 'static'))
                W = m_l * 1e-3 * G_SI
                ref, rot = _inp_add_rigid_load(fea, mesh, tie, cluster,
                                               cload=[(3, -W)] if an_type == 'static' else None)
                dat, frd, so = _ccx_run(fea)
                if an_type == 'frequency':
                    res_m[bc] = dict(modes=_parse_eigen(dat))
                else:
                    u = _parse_node_disp(dat, ref)
                    urot = _parse_node_disp(dat, rot)
                    dcg = abs(u[2]) if u else None
                    res_m.setdefault(bc, {}).update(
                        static_1g=dict(cg_disp_mm=u, rot_rad=urot, max_vM_MPa=_frd_max_vm(frd),
                                       f_rayleigh_Hz=(math.sqrt(G_MM / dcg) / (2 * math.pi)) if dcg else None))
                if an_type == 'frequency':
                    res_m[bc].update(nodes=fm.NodeCount, elements=fm.VolumeCount, tie_nodes=len(tie))
        App.closeDocument(fd.Name)
        out['meshes'][mk] = res_m
    # unit loads on the end stops (static, chosen mesh, no lumped load)
    fd, an, solver, mesh, part, err = _fem_setup('FEMB_unit', shape, MESHES[unit_mesh], 'static')
    S = part.Shape
    pan_holes = _faces(S, lambda f: _cyl(f, rr, V(0, 0, 1)))
    underside = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and
                       abs(f.BoundBox.ZMax - P['PlateZ']) < 1e-6 and abs(f.BoundBox.ZMin - P['PlateZ']) < 1e-6)
    a = math.radians(P['ArmAngle'])
    tvec = V(-math.sin(a), math.cos(a), 0)
    arm_face = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and abs(abs(f.normalAt(0, 0).dot(tvec)) - 1) < 1e-6
                      and f.BoundBox.ZMin < P['PanStopZ1'] and f.BoundBox.ZMax > P['PanStopZ0']
                      and (f.CenterOfMass - V(0, 0, f.CenterOfMass.z)).Length > P['ArmR0'] - 0.1
                      and f.CenterOfMass.dot(tvec) > 0)
    # tilt pad at +X: its top face
    pz_top = P['PlateZ'] + P['BracketT'] + P['TiltPadH']
    pad_top = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and abs(f.BoundBox.ZMin - pz_top) < 1e-6 and
                     abs(f.BoundBox.ZMax - pz_top) < 1e-6 and f.BoundBox.XMin > 0)
    dirs = {'arm': _dir_line(fd, 'DirT', (tvec.x, tvec.y, 0)), 'pad': _dir_line(fd, 'DirPad', (0.8, 0, -0.6))}
    unit = {}
    fm = mesh.FemMesh
    for bc, fixed in (('A', pan_holes), ('B', pan_holes + underside)):
        for lc, faces, dl, rev in (('arm_stop_1N', arm_face, dirs['arm'], True), ('tilt_pad_1N', pad_top, dirs['pad'], False)):
            wd = os.path.join(OUT_DIR, 'FEM_RevB2', 'bracket_unit_%s_%s' % (lc, bc))
            fea = _fem_write(fd, an, solver, part, fixed, [(faces, 1.0, dl, rev)], wd)
            dat, frd, so = _ccx_run(fea)
            nodes = {n for fn in faces for n in fm.getNodesByFace(S.getElement(fn))}
            u, n = _frd_face_disp(frd, nodes)
            unit['%s_%s' % (lc, bc)] = dict(faces=faces, face_nodes=n, mean_disp=u, max_vM_MPa_per_N=_frd_max_vm(frd))
    fd.saveAs(os.path.join(OUT_DIR, 'FEM_PanTiltBracket_RevB2.FCStd'))
    App.closeDocument(fd.Name)
    out['unit'] = unit
    out['unit_dirs'] = dict(arm=(tvec.x, tvec.y, 0.0), pad=(0.8, 0.0, -0.6))
    return out


def fem_collect_b1(meshes=('coarse', 'medium', 'fine')):
    """Re-read finished bracket modal / static runs (FEM_RevB1/bracket_<mesh>_<freq|stat>_<A|B>)."""
    import re
    base = os.path.join(OUT_DIR, 'FEM_RevB2')
    out = {}
    for mk in meshes:
        res_m = {}
        for bc in ('A', 'B'):
            r = {}
            fdir = os.path.join(base, 'bracket_%s_freq_%s' % (mk, bc))
            sdir = os.path.join(base, 'bracket_%s_stat_%s' % (mk, bc))
            if os.path.exists(os.path.join(fdir, 'Mesh.dat')):
                r['modes'] = _parse_eigen(os.path.join(fdir, 'Mesh.dat'))
                inp = open(os.path.join(fdir, 'Mesh.inp')).read()
                nod = re.split(r'\n\*node, *nset=nall[^\n]*\n', inp, maxsplit=1, flags=re.I)[1].split('\n*', 1)[0]
                r['nodes'] = sum(1 for ln in nod.splitlines() if ln.strip() and ln.strip()[0].isdigit())
                r['tie_nodes'] = len(re.findall(r'\d+', inp.split('*NSET,NSET=NLOADTIE', 1)[1].split('*RIGID', 1)[0]))
            if os.path.exists(os.path.join(sdir, 'Mesh.dat')):
                inp = open(os.path.join(sdir, 'Mesh.inp')).read()
                m = re.search(r'REF NODE=(\d+),ROT NODE=(\d+)', inp)
                ref, rot = int(m.group(1)), int(m.group(2))
                u = _parse_node_disp(os.path.join(sdir, 'Mesh.dat'), ref)
                ur = _parse_node_disp(os.path.join(sdir, 'Mesh.dat'), rot)
                dcg = abs(u[2]) if u else None
                r['static_1g'] = dict(cg_disp_mm=u, rot_rad=ur, max_vM_MPa=_frd_max_vm(os.path.join(sdir, 'Mesh.frd')),
                                      f_rayleigh_Hz=(math.sqrt(G_MM / dcg) / (2 * math.pi)) if dcg else None)
            res_m[bc] = r
        out[mk] = res_m
    return out


def fem_adapter_b1(unit_mesh=('1.0 mm', '0.3 mm')):
    """Adapter: unit load on a tilt stop dog side face (static), BC A / B."""
    d = doc()
    L['set_angles'](d, 0, 0)
    shape = L['gshape'](d.getObject('CameraAdapter'))
    assert len(shape.Solids) == 1
    fd, an, solver, mesh, part, err = _fem_setup('FEMA_unit', shape, unit_mesh, 'static')
    S = part.Shape
    zt = P['Zt']
    rr = P['ClearM25'] / 2
    flange_holes = _faces(S, lambda f: _cyl(f, rr, V(0, 1, 0)))
    flange_face = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and abs(f.BoundBox.YMax - P['Yr']) < 1e-6
                         and abs(f.BoundBox.YMin - P['Yr']) < 1e-6)
    # dog 1 side face that meets the pad at +tilt: plane faces whose normal is tangential at the dog angle
    a = math.radians(P['TiltDogA1'])
    tn = V(-math.sin(a), 0, math.cos(a))        # tangential in XZ (from +X toward +Z)
    cands = []
    for i, f in enumerate(S.Faces):
        if 'Plane' not in type(f.Surface).__name__:
            continue
        nv = f.normalAt(0, 0)
        c = f.CenterOfMass - V(0, 0, zt)
        r = math.hypot(c.x, c.z)
        if abs(abs(nv.dot(tn)) - 1) < 0.02 and P['TiltDogR0'] < r < P['TiltDogR1'] + 0.1 and \
                f.BoundBox.YMin > P['Yr'] - 1e-6:
            cands.append(('Face%d' % (i + 1), nv.dot(tn), r))
    dog_face = [c[0] for c in cands][:2]
    dl = _dir_line(fd, 'DirDog', (tn.x, 0, tn.z))
    out = dict(dog_faces=cands, unit={})
    fm = mesh.FemMesh
    for bc, fixed in (('A', flange_holes), ('B', flange_holes + flange_face)):
        for k, fn in enumerate(dog_face):
            wd = os.path.join(OUT_DIR, 'FEM_RevB2', 'adapter_dog_%d_%s' % (k, bc))
            fea = _fem_write(fd, an, solver, part, fixed, [([fn], 1.0, dl, cands[k][1] > 0)], wd)
            dat, frd, so = _ccx_run(fea)
            nodes = set(fm.getNodesByFace(S.getElement(fn)))
            u, n = _frd_face_disp(frd, nodes)
            out['unit']['dog_face%d_%s' % (k, bc)] = dict(face=fn, mean_disp=u, max_vM_MPa_per_N=_frd_max_vm(frd))
    out['dir'] = (tn.x, 0, tn.z)
    out['nodes'] = fm.NodeCount
    fd.saveAs(os.path.join(OUT_DIR, 'FEM_CameraAdapter_RevB2.FCStd'))
    App.closeDocument(fd.Name)
    return out


def fem_base_b1(lc=('1.6 mm', '0.4 mm')):
    """Stationary base / pedestal: (1) 1 N tangential on the pan stop block face; (2) motor reaction
    torque 1 N mm about Z on the 4 stator screw holes; (3) 1 g of pan payload + pan motor on the deck
    holes.  BC A: 4 M3 hole surfaces fixed; BC B: whole underside bonded."""
    d = doc()
    L['set_angles'](d, 0, 0)
    mp = L['mass_props'](d)
    shape = L['gshape'](d.getObject('Base'))
    assert len(shape.Solids) == 1
    fd, an, solver, mesh, part, err = _fem_setup('FEMBase_unit', shape, lc, 'static')
    S = part.Shape
    m3 = _faces(S, lambda f: _cyl(f, P['ClearM3'] / 2, V(0, 0, 1)))
    under = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and abs(f.BoundBox.ZMax) < 1e-6
                   and abs(f.BoundBox.ZMin) < 1e-6)
    st_holes = [(fn, S.getElement(fn).Surface.Center) for fn in _faces(S, lambda f: _cyl(f, P['ClearM25'] / 2, V(0, 0, 1)))]
    a = math.radians(P['ArmAngle'] - 180)
    tvec = V(-math.sin(a), math.cos(a), 0)
    blk_face = _faces(S, lambda f: 'Plane' in type(f.Surface).__name__ and abs(abs(f.normalAt(0, 0).dot(tvec)) - 1) < 1e-6
                      and f.BoundBox.ZMax > P['PanStopZ0'] + 1 and f.CenterOfMass.dot(tvec) > 0
                      and (f.CenterOfMass - V(0, 0, f.CenterOfMass.z)).Length > P['PanStopR0'])
    dlt = _dir_line(fd, 'DirT', (tvec.x, tvec.y, 0))
    dz = _dir_line(fd, 'DirZ', (0, 0, 1))
    tq_loads = []
    for k, (fn, c) in enumerate(st_holes):
        tdir = V(-c.y, c.x, 0).normalize()
        dl = _dir_line(fd, 'DirH%d' % k, (tdir.x, tdir.y, 0))
        tq_loads.append(([fn], 1.0 / (4 * P['StatorPCD'] / 2.0), dl, False))
    pnames = L['pan_payload_names'](mp) + ['PanMotor']
    m_pan = sum(mp[n]['mass'] for n in pnames)
    out = dict(stop_faces=blk_face, stator_holes=[s[0] for s in st_holes], pan_load_mass_g=m_pan, unit={},
               nodes=mesh.FemMesh.NodeCount)
    fm = mesh.FemMesh
    for bc, fixed in (('A', m3), ('B', under)):
        cases = [('stop_block_1N', [(blk_face, 1.0, dlt, True)], blk_face),
                 ('motor_torque_1Nmm', tq_loads, [s[0] for s in st_holes]),
                 ('pan_weight_1g', [([s[0] for s in st_holes], m_pan * 1e-3 * G_SI, dz, True)], [s[0] for s in st_holes])]
        for lcn, loads, meas in cases:
            wd = os.path.join(OUT_DIR, 'FEM_RevB2', 'base_%s_%s' % (lcn, bc))
            fea = _fem_write(fd, an, solver, part, fixed, loads, wd)
            dat, frd, so = _ccx_run(fea)
            nodes = {n for fn in meas for n in fm.getNodesByFace(S.getElement(fn))}
            u, n = _frd_face_disp(frd, nodes)
            rec = dict(mean_disp=u, max_vM_MPa=_frd_max_vm(frd))
            if lcn == 'motor_torque_1Nmm':
                # rotation of the stator hole pattern about Z
                rots = []
                for fn, c in st_holes:
                    uu, _ = _frd_face_disp(frd, set(fm.getNodesByFace(S.getElement(fn))))
                    tdir = V(-c.y, c.x, 0).normalize()
                    rots.append(V(*uu).dot(tdir) / (P['StatorPCD'] / 2.0))
                rec['rot_rad_per_Nmm'] = sum(rots) / len(rots)
                rec['k_torsion_Nm_per_rad'] = 1e-3 / rec['rot_rad_per_Nmm'] if rec['rot_rad_per_Nmm'] else None
            out['unit']['%s_%s' % (lcn, bc)] = rec
    fd.saveAs(os.path.join(OUT_DIR, 'FEM_Base_RevB2.FCStd'))
    App.closeDocument(fd.Name)
    return out


def impact_assessment(fb, fa, fbase, rotor=None, payload=None):
    """End-stop loads: static motor torque vs. impact at speed (energy method, undamped, linear).
    theta_max = (T + sqrt(T^2 + k_theta J w^2)) / k_theta ;  F = k_theta theta_max / r."""
    rotor = rotor or rotor_inertia()
    payload = payload or payload_inertias(doc())
    Jr = max(r['J_kg_m2'] for r in rotor.values())           # heavy rotor (conservative)
    out = {}
    tdir_arm = V(*fb['unit_dirs']['arm'])

    def comp(rec, dvec):
        return abs(V(*rec['mean_disp']).dot(V(*dvec).normalize()))         # mm per N
    for bc in ('A', 'B'):
        # pan: arm (bracket) + block (base) in series
        c_arm = comp(fb['unit']['arm_stop_1N_%s' % bc], fb['unit_dirs']['arm'])
        a = math.radians(P['ArmAngle'] - 180)
        c_blk = comp(fbase['unit']['stop_block_1N_%s' % bc], (-math.sin(a), math.cos(a), 0))
        s_arm = fb['unit']['arm_stop_1N_%s' % bc]['max_vM_MPa_per_N']
        s_blk = fbase['unit']['stop_block_1N_%s' % bc]['max_vM_MPa']
        r_pan = 0.5 * (P['ArmR0'] + P['PanStopR1'])
        J_pan = payload['J_pan_payload_g_mm2'] * 1e-9 + Jr
        # tilt: dog (adapter) + pad (bracket)
        c_dog = comp(fa['unit']['dog_face0_%s' % bc], fa['dir'])
        c_pad = comp(fb['unit']['tilt_pad_1N_%s' % bc], fb['unit_dirs']['pad'])
        s_dog = fa['unit']['dog_face0_%s' % bc]['max_vM_MPa_per_N']
        s_pad = fb['unit']['tilt_pad_1N_%s' % bc]['max_vM_MPa_per_N']
        r_tilt = 0.5 * (P['TiltDogR0'] + P['TiltDogR1']) + 1.5
        J_tilt = payload['J_tilt_payload_g_mm2'] * 1e-9 + Jr
        axes = {'pan': dict(J=J_pan, r=r_pan, parts={'drop arm': (c_arm, s_arm), 'stop block (base)': (c_blk, s_blk)}),
                'tilt': dict(J=J_tilt, r=r_tilt, parts={'stop dog (adapter)': (c_dog, s_dog), 'stop pad (bracket)': (c_pad, s_pad)})}
        res_bc = {}
        for ax, dd in axes.items():
            c_tot = sum(v[0] for v in dd['parts'].values())                  # mm/N, series
            k_lin = 1.0 / c_tot * 1e3                                       # N/m
            rows = []
            for bumper, k_b in (('rigid contact', None), ('1 mm TPU 95A pad', 25.0 * 16 / 1.0),
                                ('2 mm silicone 60A pad', 3.0 * 16 / 2.0)):
                c_b = 0.0 if k_b is None else 1.0 / k_b                     # mm/N
                k = 1.0 / (c_tot + c_b) * 1e3                               # N/m
                kth = k * (dd['r'] * 1e-3) ** 2                             # N m / rad
                for wdeg in (0.0, 90.0, 180.0, 360.0, 720.0, 1440.0):
                    w = math.radians(wdeg)
                    T = T_MOTOR_STALL * 1e-3
                    th = (T + math.sqrt(T * T + kth * dd['J'] * w * w)) / kth
                    F = kth * th / (dd['r'] * 1e-3)
                    rows.append(dict(bumper=bumper, omega_deg_s=wdeg, F_N=F, theta_overtravel_deg=math.degrees(th),
                                     stress_MPa={p: F * v[1] for p, v in dd['parts'].items()},
                                     max_stress_MPa=max(F * v[1] for v in dd['parts'].values())))
                # speed capacity: stress limit 20 MPa (single event) and 7 MPa (repeated)
                cap = {}
                smax = max(v[1] for v in dd['parts'].values())
                for lim in (20.0, 7.0):
                    Flim = lim / smax
                    T = T_MOTOR_STALL * 1e-3
                    # F r = T + sqrt(T^2 + kth J w^2)  ->  w = sqrt(((F r - T)^2 - T^2) / (kth J))
                    x = (Flim * dd['r'] * 1e-3 - T) ** 2 - T * T
                    cap['%g MPa' % lim] = math.degrees(math.sqrt(x / (kth * dd['J']))) if (x > 0 and Flim * dd['r'] * 1e-3 > T) else 0.0
                rows.append(dict(bumper=bumper, speed_capacity_deg_s=cap, k_N_per_mm=k * 1e-3))
            res_bc[ax] = dict(J_kg_m2=dd['J'], r_mm=dd['r'], compliance_mm_per_N={p: v[0] for p, v in dd['parts'].items()},
                              stress_MPa_per_N={p: v[1] for p, v in dd['parts'].items()}, k_structure_N_per_mm=k_lin * 1e-3,
                              static_stall_F_N=T_MOTOR_STALL / dd['r'],
                              static_stall_stress_MPa={p: T_MOTOR_STALL / dd['r'] * v[1] for p, v in dd['parts'].items()},
                              rows=rows)
        out[bc] = res_bc
    out['assumptions'] = ['Undamped linear impact, energy method; contact stiffness of PETG on PETG taken as rigid '
                          '(upper bound of force).', 'Motor torque keeps acting during the impact: %g N mm (estimate: '
                          'spec 34 mN m at 0.8 A scaled to 12 V / 9 ohm = 1.33 A).' % T_MOTOR_STALL,
                          'Heavy rotor inertia (upper estimate) included.',
                          'Bumper stiffness k = E A / t with A = 16 mm^2: TPU 95A E = 25 MPa, silicone 60A E = 3 MPa.',
                          'Stress limits: 20 MPa (single event, interlayer) and 7 MPa (repeated hits, ~1/3).']
    return out


def run_fem_b1():
    R = {}
    t0 = time.time()
    R['bracket'] = fem_bracket_b1()
    R['adapter'] = fem_adapter_b1()
    R['base'] = fem_base_b1()
    R['impact'] = impact_assessment(R['bracket'], R['adapter'], R['base'])
    R['elapsed_s'] = time.time() - t0
    return R


# ----------------------------------------------------------------------------
# RevB1-5. Pan cable channel with realistic wire / connector sizes and tolerances
# ----------------------------------------------------------------------------
WIRES = [  # name, OD (min, nominal, max) mm, EI per wire N mm^2 (estimate)
    ('24 AWG silicone (motor pigtail, as supplied)', (1.3, 1.5, 1.7), 1.6),
    ('28 AWG high-flex silicone (Rev B.1 extension)', (0.9, 1.0, 1.1), 0.6),
    ('30 AWG ultra-flex silicone', (0.7, 0.8, 0.9), 0.35),
]
N_PHASE, N_ENC = 3, 5          # encoder wire count assumed (interface undocumented: 3..5)
CH_TOL = dict(r_in=0.15, r_out=0.25, ptfe=(0.08, 0.10, 0.12), ffc=(0.10, 0.15, 0.20), tape=0.05, z=0.15, fdm=0.2)
CONNECTORS = [  # name, W x D x H (mm), source
    ('JST PH 2.0 3-pin housing PHR-3 (motor phase plug, SPEC "PH3P")', (7.9, 4.5, 6.0), 'catalogue nominal - verify'),
    ('Motor encoder-end connector body (on the motor)', (9.0, 5.5, 4.0), 'DWG'),
    ('Mating plug keep-out (direction/type unknown)', (10.0, 6.5, 10.0), 'PLACEHOLDER'),
    ('Typical encoder plug JST SH 1.0 5-pin', (7.0, 4.3, 3.0), 'catalogue approx. - verify'),
    ('Typical encoder plug JST GH 1.25 5-pin', (8.0, 4.3, 4.3), 'catalogue approx. - verify'),
]


def _u_kin(Lc, RU, r_i, r_o, phi):
    return (Lc - math.pi * RU + r_i * phi) / (r_o + r_i)


def pan_channel_b1(margin_deg=5.0):
    r_i0, r_o0 = P['ChanRIn'], P['ChanROut']
    ps = L['pan_stop_angles']()
    out = dict(geometry=dict(r_in=r_i0, r_out=r_o0, floor=P['BaseFlangeT'], top=P['ChanTopZ'],
                             arm=(P['ArmR0'], P['ArmR1'], P['ArmBotZ']), ffc_drop=(P['FFCDropAngle'], P['FFCDropR'])),
               tolerances=CH_TOL, wires=[], kinematics={}, connectors=[], openings=[])
    cases = {'worst': dict(ri=r_i0 + CH_TOL['r_in'], ro=r_o0 - CH_TOL['r_out'], pt=CH_TOL['ptfe'][2],
                           tf=CH_TOL['ffc'][2], k=2),
             'nominal': dict(ri=r_i0, ro=r_o0, pt=CH_TOL['ptfe'][1], tf=CH_TOL['ffc'][1], k=1),
             'best': dict(ri=r_i0 - CH_TOL['r_in'], ro=r_o0 + CH_TOL['r_out'], pt=CH_TOL['ptfe'][0],
                          tf=CH_TOL['ffc'][0], k=0)}
    for wname, ods, EIw in WIRES:
        rec = dict(wire=wname, od=ods, layer_orders={})
        for order in ('FFC outer (against the walls)', 'leads outer'):
            rows = {}
            for cn, c in cases.items():
                od = ods[c['k']]
                T = od + 2 * CH_TOL['tape']
                gap = c['ro'] - (c['ri'] + c['pt'])
                if order.startswith('FFC'):
                    R_f, R_l = (gap - c['tf']) / 2.0, (gap - 2 * c['tf'] - T) / 2.0
                else:
                    R_l, R_f = (gap - T) / 2.0, (gap - 2 * T - c['tf']) / 2.0
                rows[cn] = dict(gap=gap, T_lead=T, R_ffc=R_f, ffc_strain_pct=100 * c['tf'] / (2 * R_f),
                                R_lead=R_l, R_over_OD=R_l / od,
                                ffc_ok=R_f >= FFC_RMIN - 1e-9 and 100 * c['tf'] / (2 * R_f) <= 1.5,
                                lead_ok_min6=R_l / od >= 6.0, lead_ok_rec10=R_l / od >= 10.0)
            rec['layer_orders'][order] = rows
        od_n = ods[1]
        width = N_PHASE * od_n + N_ENC * min(od_n, 1.0)
        rec['bundle_width_mm'] = width
        rec['bundle_fits_on_edge'] = width <= P['FFCW']
        rec['EI_bundle_Nmm2'] = (N_PHASE + N_ENC) * EIw
        out['wires'].append(rec)
    # channel height (on-edge FFC)
    h = P['ChanTopZ'] - P['BaseFlangeT']
    out['height'] = dict(channel=h, ffc_width=P['FFCW'], headroom_nominal=h - P['FFCW'],
                         headroom_worst=h - P['FFCW'] - 2 * CH_TOL['z'] - 0.1)
    # U kinematics with the Rev B.1 entry zones (pan-stage angles relative to the arm, CCW positive)
    tf, od = CH_TOL['ffc'][1], 1.0
    T = od + 2 * CH_TOL['tape']
    r_i, r_o = r_i0 + CH_TOL['ptfe'][1], r_o0
    R_s = 6.0
    hS = P['ArmR1'] - r_i - tf
    phiS = math.acos(max(-1.0, 1 - hS / (2 * R_s))) if hS < 2 * R_s else math.pi / 2
    alongS = 2 * R_s * math.sin(phiS) if hS < 2 * R_s else 2 * R_s + (hS - 2 * R_s)
    z_ccw = math.degrees(alongS / (0.5 * (P['ArmR1'] + r_i))) + math.degrees(
        (max(P['ArmW'], P['LeadBundleW']) / 2.0) / P['ArmR1']) + 10.0
    z_cw = P['FFCDropAngle'] - P['ArmAngle'] - math.degrees(math.atan((P['FFCW'] / 2.0) / P['FFCDropR']))
    exit_half = math.degrees(math.atan((P['ChanExitW'] / 2.0 + 3.5 + 0.9 + 0.5) / r_o))
    kin = dict(entry_zone_deg=(z_cw, z_ccw), lead_S_curve=dict(offset=hS, R=R_s, along=alongS),
               exit_zone_half_deg=exit_half, margin_deg=margin_deg, layers={})
    for lname, o in (('FFC', tf / 2.0), ('leads', tf + T / 2.0)):
        ri, ro = r_i + o, r_o - o
        RU = (ro - ri) / 2.0
        u_half = math.degrees(math.atan(RU / (0.5 * (ri + ro))))
        a_i_min = math.radians(z_ccw + u_half + margin_deg)
        a_o_min = math.radians(exit_half + u_half + margin_deg)
        a_i_max = math.radians(360.0 - abs(z_cw) - u_half - margin_deg)
        a_o_max = 2 * math.pi - a_o_min
        lay = {}
        for rng_name, phm in (('software +/-155', 155.0), ('hard stops', ps['+'])):
            php, phn = math.radians(phm), -math.radians(phm)
            L1 = (php + a_i_min) * (ro + ri) - ri * php + math.pi * RU
            L2 = a_o_min * (ro + ri) - ri * phn + math.pi * RU
            Lc = max(L1, L2)
            u = lambda phi: _u_kin(Lc, RU, ri, ro, phi)
            m_in_hi = math.degrees(u(php) - php - a_i_min)
            m_out_lo = math.degrees(u(phn) - a_o_min)
            m_in_lo = math.degrees(a_i_max - (u(phn) - phn))
            m_out_hi = math.degrees(a_o_max - u(php))
            lay[rng_name] = dict(L_channel_mm=Lc, R_U=RU, U_travel_deg=math.degrees(u(php) - u(phn)),
                                 u_range_deg=(math.degrees(u(phn)), math.degrees(u(php))),
                                 margins_deg=dict(U_to_lead_entry=m_in_hi, U_to_exit=m_out_lo,
                                                  U_to_FFC_entry_from_CW=m_in_lo, U_to_exit_from_CCW=m_out_hi),
                                 feasible=min(m_in_hi, m_out_lo, m_in_lo, m_out_hi) >= -1e-6)
        kin['layers'][lname] = lay
    # outer leg passes radially outside the pan-stage entry zone
    entry_rmax = max(math.hypot(P['FFCDropR'] + P['FFCT'], P['FFCW'] / 2.0), P['ArmR1'] + P['LeadStackT'])
    outer_leg_in = (r_o0 - CH_TOL['r_out']) - CH_TOL['ffc'][2] - (WIRES[1][1][2] + 2 * CH_TOL['tape'])
    kin['outer_leg_radial_clearance_worst_mm'] = outer_leg_in - entry_rmax
    kin['entry_zone_rmax_mm'] = entry_rmax
    out['kinematics'] = kin
    # connectors vs. openings
    fd = CH_TOL['fdm']
    openings = [('Base deck window (pan-motor plug)', (P['ConnWinW'], P['ConnWinR1'] - P['ConnWinR0'])),
                ('Upright window (tilt-motor plug)', (P['UprightWinW'], P['UprightWinZ1'] - P['UprightWinZ0']))]
    for cname, (w, dd_, hh), src in CONNECTORS:
        for oname, (ow, oh) in openings:
            c1 = min(ow - fd - w, oh - fd - dd_)
            c2 = min(ow - fd - dd_, oh - fd - w)
            out['connectors'].append(dict(connector=cname, size=(w, dd_, hh), source=src, opening=oname,
                                          opening_size=(ow, oh), clearance_per_side_mm=max(c1, c2) / 2.0,
                                          passes=max(c1, c2) >= 0.0))
    gw, gd = P['GrooveW'] - fd, P['GrooveD'] - fd
    for wname, ods, _ in WIRES[:2]:
        bw = N_PHASE * ods[2] + N_ENC * min(ods[2], 1.1)
        out['openings'].append(dict(opening='Base underside groove %g x %g (pan-motor wires, single layer)' %
                                    (P['GrooveW'], P['GrooveD']), cable=wname, needed=(bw, ods[2]),
                                    available=(gw, gd), ok=bw <= gw and ods[2] <= gd))
    out['openings'].append(dict(opening='Channel exit slot %g wide (lay-in from the top)' % P['ChanExitW'],
                                cable='FFC + lead bundle on edge', needed=(CH_TOL['ffc'][2] + 1.1 + 2 * CH_TOL['tape'],),
                                available=(P['ChanExitW'] - fd,), ok=True))
    out['openings'].append(dict(opening='Bracket tail tie slots %g x %g' % (P['TieSlotW'], P['TieSlotL']),
                                cable='cable tie %g x %g' % (P['TieT'], P['TieW']), needed=(P['TieT'], P['TieW']),
                                available=(P['TieSlotW'] - fd, P['TieSlotL'] - fd), ok=True))
    out['openings'].append(dict(opening='Channel wall tie slits 1.8 wide', cable='cable tie %g' % P['TieT'],
                                needed=(P['TieT'],), available=(1.8 - fd,), ok=P['TieT'] <= 1.8 - fd))
    out['notes'] = ['Wire ODs are typical catalogue ranges for silicone-insulated wire; the GM2804 spec gives '
                    '24 AWG silicone leads 60 +/- 3 mm with a PH3P plug.', 'Encoder wire count / gauge not '
                    'documented: 5 wires of <= 28 AWG assumed.', 'FDM tolerance: +/-0.15 mm on the pedestal '
                    'radius, +/-0.25 mm on the wall bore radius, -0.2 mm on printed openings.']
    return out


# ----------------------------------------------------------------------------
# RevB1-6. Software limits and braking distance
# ----------------------------------------------------------------------------
SOFT_LIMITS = dict(pan=155.0, tilt=85.0)


def braking(rotor=None, payload=None, cable=None):
    rotor = rotor or rotor_inertia()
    payload = payload or payload_inertias(doc())
    ts, ps = L['tilt_stop_angles'](), L['pan_stop_angles']()
    Jr = [r['J_kg_m2'] for r in rotor.values()]
    axes = {
        'pan': dict(hard=ps['+'], soft=SOFT_LIMITS['pan'], J=(payload['J_pan_payload_g_mm2'] * 1e-9 + min(Jr),
                                                              payload['J_pan_payload_g_mm2'] * 1e-9 + max(Jr)),
                    overshoot=1.0, bumper=0.0),
        'tilt': dict(hard=ts['+'], soft=SOFT_LIMITS['tilt'], J=(payload['J_tilt_payload_g_mm2'] * 1e-9 + min(Jr),
                                                                payload['J_tilt_payload_g_mm2'] * 1e-9 + max(Jr)),
                     overshoot=1.0, bumper=1.5),
    }
    alphas = [1000.0, 2500.0, 5000.0, 10000.0, 20000.0]
    lats = [0.001, 0.005, 0.010, 0.020]
    omegas = [90.0, 180.0, 360.0, 720.0]
    out = {}
    for ax, a in axes.items():
        margin = a['hard'] - a['soft']
        usable = margin - a['overshoot'] - a['bumper']
        tab = []
        for al in alphas:
            row = dict(alpha_deg_s2=al, omega_max_deg_s={})
            for t in lats:
                row['omega_max_deg_s']['%g ms' % (t * 1e3)] = al * (-t + math.sqrt(t * t + 2 * usable / al))
            tab.append(row)
        dist = []
        for w in omegas:
            for al in alphas:
                for t in lats:
                    dist.append(dict(omega=w, alpha=al, latency_ms=t * 1e3, theta_deg=w * t + w * w / (2 * al),
                                     fits=w * t + w * w / (2 * al) <= usable))
        T_av = (0.025, 0.034, T_MOTOR_STALL * 1e-3)
        acc = {('%.0f mN m' % (T * 1e3)): (math.degrees(T / a['J'][1]), math.degrees(T / a['J'][0])) for T in T_av}
        out[ax] = dict(hard_stop_deg=a['hard'], soft_limit_deg=a['soft'], margin_deg=margin,
                       allowances=dict(position_overshoot_deg=a['overshoot'], bumper_compression_deg=a['bumper']),
                       usable_deg=usable, J_total_kg_m2=a['J'], torque_limited_decel_deg_s2=acc,
                       omega_max_table=tab, distance_examples=dist)
    out['formula'] = ('theta_brake = omega * t_lat + omega^2 / (2 alpha);  require theta_brake <= (hard - soft) - '
                      'overshoot - bumper;  omega_max = alpha (-t_lat + sqrt(t_lat^2 + 2 usable / alpha)); '
                      'speed limit near a soft limit: omega_allowed(d) = alpha (-t_lat + sqrt(t_lat^2 + 2 d / alpha)), '
                      'd = remaining distance to (hard - overshoot - bumper)')
    return out


# ----------------------------------------------------------------------------
# RevB1-7. Simulink / Simscape parameter export (SI units)
# ----------------------------------------------------------------------------
def _tensor(mp, names, point):
    """Mass (kg), CG (m, rel. point) and inertia tensor about the CG (kg m^2, global axes)."""
    import numpy as np
    m_tot, c_tot = L['combined_cg'](mp, names)
    I = np.zeros((3, 3))
    for n in names:
        d_ = mp[n]
        for s in d_['parts']:
            sols = s.Solids if s.ShapeType in ('Compound', 'CompSolid') else [s]
            for so in sols:
                if so.Volume < 1e-9:
                    continue
                M = so.MatrixOfInertia
                Ic = np.array([[M.A11, M.A12, M.A13], [M.A21, M.A22, M.A23], [M.A31, M.A32, M.A33]]) * d_['rho']
                m = so.Volume * d_['rho']
                r = so.CenterOfMass - c_tot
                rv = np.array([r.x, r.y, r.z])
                I += Ic + m * (np.dot(rv, rv) * np.eye(3) - np.outer(rv, rv))
    cg = c_tot - point
    return m_tot * 1e-3, [cg.x * 1e-3, cg.y * 1e-3, cg.z * 1e-3], (I * 1e-9).tolist()


def _motor_split(d, prefix, rotor_mass_g, J_axial_g_mm2):
    """Rotor: mass and axial inertia from the rotor estimate, transverse = J/2 + m L^2 / 12 (bell);
    stator: remaining motor mass, uniform over the stator + encoder envelope."""
    import numpy as np
    rot = L['gshape'](d.getObject(prefix + '_Rotor'))
    st = [L['gshape'](d.getObject(prefix + x)) for x in ('_EncoderHousing', '_Stator')]
    ax = V(0, 0, 1) if prefix == 'PanMotor' else V(0, 1, 0)
    c_r = rot.CenterOfMass if rot.ShapeType == 'Solid' else L['shape_cg'](rot)
    Lr = P['RotorL']
    Jt = 0.5 * J_axial_g_mm2 + rotor_mass_g * Lr ** 2 / 12.0
    I_r = np.diag([Jt, Jt, Jt])
    k = 2 if prefix == 'PanMotor' else 1
    I_r[k, k] = J_axial_g_mm2
    m_s = P['MotorMass'] - rotor_mass_g
    vol = sum(s.Volume for s in st)
    c_s = V(0, 0, 0)
    for s in st:
        c_s += L['shape_cg'](s) * s.Volume
    c_s = c_s * (1.0 / vol)
    I_s = np.zeros((3, 3))
    for s in st:
        for so in s.Solids:
            M = so.MatrixOfInertia
            rho = m_s / vol
            Ic = np.array([[M.A11, M.A12, M.A13], [M.A21, M.A22, M.A23], [M.A31, M.A32, M.A33]]) * rho
            r = so.CenterOfMass - c_s
            rv = np.array([r.x, r.y, r.z])
            I_s += Ic + so.Volume * rho * (np.dot(rv, rv) * np.eye(3) - np.outer(rv, rv))
    return dict(rotor=(rotor_mass_g, c_r, I_r), stator=(m_s, c_s, I_s))


def _combine(bodies, point):
    """Combine [(mass_g, cg Vector, I_cg g mm^2 ndarray)] -> SI mass, CG rel. point, I about CG."""
    import numpy as np
    m = sum(b[0] for b in bodies)
    c = V(0, 0, 0)
    for b in bodies:
        c += b[1] * b[0]
    c = c * (1.0 / m)
    I = np.zeros((3, 3))
    for mb, cb, Ib in bodies:
        r = cb - c
        rv = np.array([r.x, r.y, r.z])
        I += Ib + mb * (np.dot(rv, rv) * np.eye(3) - np.outer(rv, rv))
    cg = c - point
    return m * 1e-3, [cg.x * 1e-3, cg.y * 1e-3, cg.z * 1e-3], I * 1e-9


def export_simulink(ffc=None, chan=None, imp=None, brk=None, path_m=None, path_json=None):
    import numpy as np
    d = doc()
    L['set_angles'](d, 0, 0)
    mp = L['mass_props'](d)
    O = V(0, 0, P['Zt'])                                     # common origin: pan axis x tilt axis
    rot = rotor_inertia()
    scen = {}
    for sname, r in rot.items():
        mr, Jr = r['rotor_mass_g'], r['J_g_mm2']
        pm = _motor_split(d, 'PanMotor', mr, Jr)
        tm = _motor_split(d, 'TiltMotor', mr, Jr)
        tilt_names = [n for n, dd in mp.items() if dd['stage'] == 'tilt']
        pan_names = [n for n, dd in mp.items() if dd['stage'] == 'pan']

        def as_body(names):
            import numpy as np
            mk, cg, I = _tensor(mp, names, V(0, 0, 0))
            return (mk * 1e3, V(*[c * 1e3 for c in cg]), np.array(I) * 1e9)
        tilt_body = _combine([as_body(tilt_names), tm['rotor']], O)
        pan_body = _combine([as_body(pan_names), tm['stator'], pm['rotor']], O)
        # configuration-dependent pan inertia: tilt body rotated about -Y by the tilt angle
        mt, ct, It = tilt_body
        mpn, cpn, Ipn = pan_body
        tab = []
        for tdeg in range(-95, 96, 5):
            a = math.radians(tdeg)
            R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])  # about -Y
            c = R @ np.array(ct)
            Iw = R @ It @ R.T
            r_perp2 = c[0] ** 2 + c[1] ** 2
            Jzz_t = Iw[2, 2] + mt * r_perp2
            cp = np.array(cpn)
            Jzz_p = Ipn[2, 2] + mpn * (cp[0] ** 2 + cp[1] ** 2)
            tab.append(dict(tilt_deg=tdeg, J_pan_total_excl_pan_rotor_axial=None,
                            J_pan_kg_m2=Jzz_t + Jzz_p, J_pan_tiltbody_kg_m2=Jzz_t))
        scen[sname] = dict(
            pan_body=dict(mass_kg=mpn, cg_m=cpn, I_cg_kg_m2=np.asarray(Ipn).tolist(),
                          note='rotates about +Z through the origin; bracket, tilt-motor stator, pan rotor, pan-stage '
                               'hardware and cable accessories'),
            tilt_body=dict(mass_kg=mt, cg_m=ct, I_cg_kg_m2=np.asarray(It).tolist(),
                           note='rotates about -Y through the origin (tilt +: camera nose up); adapter, camera, '
                                'tilt rotor, tilt-stage hardware'),
            rotor=dict(mass_kg=mr * 1e-3, J_axial_kg_m2=Jr * 1e-9),
            J_pan_vs_tilt=tab,
            J_tilt_axis_kg_m2=float(It[1, 1] + mt * (ct[0] ** 2 + ct[2] ** 2)))
    ts, ps = L['tilt_stop_angles'](), L['pan_stop_angles']()
    mtp, ctp = L['tilt_frame_cg'](d, mp, L['tilt_payload_names'](mp))
    data = dict(
        units='SI (kg, m, kg m^2, rad, N m, s)', model=DOC_NAME, frame=dict(
            origin='intersection of pan and tilt axes, %.1f mm above the base mounting face' % P['Zt'],
            axes='+X camera optical axis at home, +Z up (pan axis), tilt axis along Y; pan +: CCW from above; '
                 'tilt +: nose up (rotation about -Y)'),
        scenarios=scen, nominal_scenario=list(rot.keys())[0],
        joints=dict(
            pan=dict(hard_stop_rad=[math.radians(ps['-']), math.radians(ps['+'])],
                     soft_limit_rad=[-math.radians(SOFT_LIMITS['pan']), math.radians(SOFT_LIMITS['pan'])]),
            tilt=dict(hard_stop_rad=[math.radians(ts['-']), math.radians(ts['+'])],
                      soft_limit_rad=[-math.radians(SOFT_LIMITS['tilt']), math.radians(SOFT_LIMITS['tilt'])])),
        disturbances=dict(
            tilt_gravity=dict(payload_mass_kg=mtp * 1e-3, cg_tilt_frame_m=[ctp.x * 1e-3, ctp.y * 1e-3, ctp.z * 1e-3],
                              formula='T_g(theta) = -m g (x_c cos(theta) - z_c sin(theta)) about +tilt; tilt body incl. '
                                      'rotor (rotor CG on the axis)'),
            unbalance_sensitivity_max_Nm=0.15e-3),
        notes=['Rotor mass/inertia from the analytic estimate (no vendor data): two scenarios.',
               'Motor stator mass = 51 g - rotor mass, uniform over the stator + encoder envelope.',
               'Camera 4 g placeholder; PETG solid (PrintFill 1.0).',
               'Friction, cogging and detent torque: not documented - set to zero, identify on the hardware.'])
    if ffc is not None:
        rows = [r for r in ffc['rows'] if r['leg'] == 'up' or r['leg'] == 'down']
        tq = {}
        for r in rows:
            if r['torque_Nmm'] is not None:
                tq.setdefault(round(r['tilt'] * 2) / 2.0, []).append(r['torque_Nmm'])
        data['disturbances']['tilt_ffc_cable'] = dict(
            tilt_rad=[math.radians(k) for k in sorted(tq)],
            torque_Nm=[1e-3 * sum(v) / len(v) for k, v in sorted(tq.items())],
            source='fixed-length elastica, EI %.1f N mm^2, L %.0f mm (estimate; quasi-static, conservative EI)' %
                   (ffc['EI'], ffc['L']))
    if chan is not None:
        pass
    data['disturbances']['pan_cable'] = dict(constant_elastic_Nm=0.15e-3, friction_coulomb_Nm=0.17e-3,
                                             static_segments_allowance_Nm=0.5e-3,
                                             model='T = -(T_el + T_fric sign(omega)) ; estimate, measure')
    if imp is not None:
        st = {}
        for ax in ('pan', 'tilt'):
            rr = imp['A'][ax]
            krow = [r for r in rr['rows'] if 'k_N_per_mm' in r and r['bumper'] == 'rigid contact'][0]
            kth = krow['k_N_per_mm'] * 1e3 * (rr['r_mm'] * 1e-3) ** 2
            st[ax] = dict(stop_stiffness_Nm_per_rad=kth, contact_radius_m=rr['r_mm'] * 1e-3,
                          suggested_damping_ratio=0.05)
        data['joints']['pan']['stop'] = st['pan']
        data['joints']['tilt']['stop'] = st['tilt']
    if brk is not None:
        data['braking'] = dict(formula=brk['formula'], pan_usable_deg=brk['pan']['usable_deg'],
                               tilt_usable_deg=brk['tilt']['usable_deg'])

    def mat(v):
        if isinstance(v, dict):
            return None
        return v
    path_m = path_m or os.path.join(HERE, 'PanTilt_Params_RevB2.m')
    path_json = path_json or os.path.join(HERE, 'PanTilt_Params_RevB2.json')
    with open(path_json, 'w') as f:
        json.dump(data, f, indent=1, default=float)
    _write_m(data, path_m)
    return dict(json=path_json, m=path_m, data=data)


def _write_m(data, path):
    """Write a MATLAB script defining struct 'pt' (SI units)."""
    lines = ['% PanTilt_Params_RevB2.m  - mechanical parameters for Simulink / Simscape Multibody (SI units)',
             '%% Generated by PanTilt_Analysis_RevB2.py from %s.  Do not edit by hand: re-run export_simulink().' % data['model'],
             '%% Frame: %s' % data['frame']['origin'], '%% Axes:  %s' % data['frame']['axes'], '%',
             '% Estimates / placeholders: see Mechanical_Parameters.md (rotor inertia, camera mass, cable torques).',
             'pt = struct();']

    def emit(prefix, v):
        if isinstance(v, dict):
            for k, x in v.items():
                key = ''.join(ch if ch.isalnum() else '_' for ch in str(k)).strip('_')
                if key and key[0].isdigit():
                    key = 'x' + key
                emit('%s.%s' % (prefix, key), x)
        elif isinstance(v, (list, tuple)):
            if v and isinstance(v[0], dict):
                keys = [k for k in v[0].keys() if isinstance(v[0][k], (int, float)) and v[0][k] is not None]
                for k in keys:
                    key = ''.join(ch if ch.isalnum() else '_' for ch in str(k)).strip('_')
                    lines.append('%s.%s = [%s];' % (prefix, key, ' '.join('%.9g' % (r[k] if r[k] is not None else float('nan')) for r in v)))
            elif v and isinstance(v[0], (list, tuple)):
                lines.append('%s = [%s];' % (prefix, '; '.join(' '.join('%.9g' % x for x in row) for row in v)))
            else:
                if all(isinstance(x, (int, float)) for x in v):
                    lines.append('%s = [%s];' % (prefix, ' '.join('%.9g' % x for x in v)))
                else:
                    lines.append("%s = {%s};" % (prefix, ', '.join("'%s'" % str(x).replace("'", "''") for x in v)))
        elif isinstance(v, bool):
            lines.append('%s = %s;' % (prefix, 'true' if v else 'false'))
        elif isinstance(v, (int, float)):
            lines.append('%s = %.9g;' % (prefix, v))
        elif v is None:
            lines.append('%s = [];' % prefix)
        else:
            lines.append("%s = '%s';" % (prefix, str(v).replace("'", "''")))
    emit('pt', {k: v for k, v in data.items()})
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


# ----------------------------------------------------------------------------
def run_all(which=('rotor', 'channel', 'cable', 'ffc', 'sensitivity', 'torque')):
    os.makedirs(OUT_DIR, exist_ok=True)
    doc()                      # loads the parameters of the open RevB document
    R = {}
    if 'rotor' in which:
        R['rotor_inertia'] = rotor_inertia()
    if 'channel' in which:
        R['pan_channel'] = pan_channel()
    if 'cable' in which:
        R['cable_torques'] = cable_torques(chan=R.get('pan_channel'))
    if 'ffc' in which:
        R['ffc_tilt_loop'] = ffc_tilt_loop()
    if 'sensitivity' in which:
        R['balance_sensitivity'] = balance_sensitivity()
    if 'torque' in which:
        R['torque_budget'] = torque_budget(cable=R.get('cable_torques'))
    if 'fem' in which:
        R['fem_bracket'] = fem_bracket()
        R['fem_adapter'] = fem_adapter()
    if 'fov' in which:
        R['fov_study'] = fov_study()
    return R


if __name__ == '__main__':
    RESULT = run_all()
    with open(os.path.join(OUT_DIR, 'analysis_results.json'), 'w') as f:
        json.dump(RESULT, f, indent=1, default=str)
