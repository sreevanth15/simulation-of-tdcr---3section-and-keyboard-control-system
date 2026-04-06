#!/usr/bin/env python3
"""
TDCR SOFA — 3 stacked sections × 3 tendons (9 cables), physical STL skin
==========================================================================
Visual:  tdcr_surface.stl  — your 3D-printed model; do NOT regenerate (see build_tdcr_surface_stl.py).
FEM:     one hollow cylinder (full height); BarycentricMapping needs STL verts inside FEM annulus.
Cables:  per section s=0..2, tendons at 90°/210°/330°, r=12mm; each cable only spans that section in Y.

HOW TO RUN
  bin/runSofa.exe sofa_tdcr/tdcr.py
  Second terminal:  python tdcr_control.py
  Keys: 1-9 tighten cable 1-9,  q-y loosen,  z reset,  +/- stiffness,  ESC quit

BLACK 3D VIEWPORT (simulation runs, log shows tip=...) — ImGui saved a 32x32px viewport
  or an off-screen window. Fix: run sofa_tdcr/reset_sofa_imgui_layout.bat  OR  delete
  %LOCALAPPDATA%\\SOFA\\config\\imgui\\imgui.ini  and restart SOFA.
  Alternative UI:  bin/runSofa.exe -g glfw sofa_tdcr/tdcr.py
"""

import Sofa, Sofa.Core
import struct, math, json, os, csv, time

# ═══════════════════════════════════════════════════
# PARAMETERS
# ═══════════════════════════════════════════════════
LENGTH       = 111.0   # mm  robot height
INNER_R      =   6.5   # mm  FEM inner radius  (STL inner=7.4, go slightly smaller)
OUTER_R      =  18.5   # mm  FEM outer radius  (STL outer=17.74, go larger)
CABLE_OFFSET =  12.0   # mm  cable radial distance from axis
CABLE_R      =   0.5   # mm  visual cable tube radius
CABLE_STEP   =   8.0   # mm  cable waypoint spacing

YOUNG        = 600.0   # kPa
POISSON      =  0.45
TOTAL_MASS   =  30.0   # grams

BASE_FIX_Y   =  12.0   # clamp nodes at or below this Y
MAX_PULL     =  25.0   # mm per cable
RAMP_RATE    =   0.3   # mm per sim step

NUM_SECTIONS = 3
TENDONS_PER_SECTION = 3
NUM_CABLES   = NUM_SECTIONS * TENDONS_PER_SECTION  # 9

CABLE_ANGLES = [90.0, 210.0, 330.0]  # repeated for each section
# Distinct colors per cable (section 0 = warm, 1 = mid, 2 = cool tones)
CABLE_COLORS = [
    [1.0, 0.25, 0.2, 1.0],   [0.25, 1.0, 0.25, 1.0], [0.25, 0.45, 1.0, 1.0],
    [1.0, 0.55, 0.15, 1.0],  [0.45, 1.0, 0.45, 1.0], [0.45, 0.65, 1.0, 1.0],
    [1.0, 0.75, 0.35, 1.0],  [0.65, 1.0, 0.55, 1.0], [0.55, 0.75, 1.0, 1.0],
]

# ═══════════════════════════════════════════════════
# PATHS
# ═══════════════════════════════════════════════════
try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:
    HERE = os.getcwd()

STL_FILE   = os.path.join(HERE, 'tdcr_surface.stl')
CMD_FILE   = os.path.join(HERE, 'tdcr_cmd.json')
STATE_FILE = os.path.join(HERE, 'tdcr_state.json')
CSV_FILE   = os.path.join(HERE, 'bending_data.csv')

print(f'[TDCR] dir = {HERE}')
print(f'[TDCR] stl = {STL_FILE}  found={os.path.exists(STL_FILE)}')

with open(CMD_FILE, 'w') as f:
    json.dump({'c': [0.0] * NUM_CABLES, 'young': YOUNG, 'reset': False}, f)
with open(CSV_FILE, 'w', newline='') as f:
    hdr = ['time_s'] + [f'c{i}_mm' for i in range(1, NUM_CABLES + 1)]
    hdr += ['tip_x', 'tip_y', 'tip_z', 'bending_angle_deg', 'tip_disp_mm']
    csv.writer(f).writerow(hdr)

# ═══════════════════════════════════════════════════
# GEOMETRY HELPERS
# ═══════════════════════════════════════════════════

def load_stl(path):
    """Load binary STL, centre X/Z, base at Y=0."""
    if not os.path.exists(path):
        print(f'[STL] NOT FOUND: {path}')
        return None, None
    raw = []
    with open(path, 'rb') as f:
        f.seek(80)
        n = struct.unpack('<I', f.read(4))[0]
        for _ in range(n):
            f.read(12)
            for __ in range(3):
                x, y, z = struct.unpack('<3f', f.read(12))
                raw.append([float(x), float(y), float(z)])
            f.read(2)
    xs = [v[0] for v in raw]; ys = [v[1] for v in raw]; zs = [v[2] for v in raw]
    cx = (min(xs)+max(xs))/2.0
    cz = (min(zs)+max(zs))/2.0
    ym = min(ys)
    verts = [[round(v[0]-cx, 5), round(v[1]-ym, 5), round(v[2]-cz, 5)]
             for v in raw]
    tris  = [[i*3, i*3+1, i*3+2] for i in range(len(raw)//3)]
    radii = [math.sqrt(v[0]**2+v[2]**2) for v in verts]
    print(f'[STL] {len(tris)} tris  '
          f'r={min(radii):.1f}-{max(radii):.1f}mm  '
          f'Y=0-{max(v[1] for v in verts):.0f}mm')
    return verts, tris


def make_hollow_cylinder(inner_r, outer_r, length, radial=10, axial=20):
    """
    Hollow cylinder FEM mesh using prism->tet decomposition.
    ZERO duplicate interior faces (verified).
    inner_r and outer_r MUST bracket the STL geometry for BarycentricMapping.
    """
    verts = []
    rings = []

    def add_ring(y):
        ii = len(verts)
        for k in range(radial):
            a = 2*math.pi*k/radial
            verts.append([round(inner_r*math.cos(a), 6),
                          round(y, 6),
                          round(inner_r*math.sin(a), 6)])
        oi = len(verts)
        for k in range(radial):
            a = 2*math.pi*k/radial
            verts.append([round(outer_r*math.cos(a), 6),
                          round(y, 6),
                          round(outer_r*math.sin(a), 6)])
        return ii, oi

    dy = length / axial
    for i in range(axial + 1):
        rings.append(add_ring(i * dy))

    tets = []
    for i in range(axial):
        ii, oi = rings[i]
        it, ot = rings[i+1]
        for k in range(radial):
            kn = (k+1) % radial
            bi  = ii + k;  bi2 = ii + kn
            bo  = oi + k;  bo2 = oi + kn
            ti  = it + k;  ti2 = it + kn
            to  = ot + k;  to2 = ot + kn
            # Prism A: bottom(bi,bi2,bo2) top(ti,ti2,to2) -> 3 tets
            tets += [
                [bi,  bi2, bo2, ti ],
                [bi2, bo2, ti,  ti2],
                [bo2, ti,  ti2, to2],
            ]
            # Prism B: bottom(bi,bo2,bo) top(ti,to2,to) -> 3 tets
            tets += [
                [bi,  bo2, bo,  ti ],
                [bo2, bo,  ti,  to2],
                [bo,  ti,  to2, to ],
            ]

    # Surface triangles (outer wall only — for fallback visual)
    tris = []
    for i in range(axial):
        _, oi = rings[i]; _, ot = rings[i+1]
        for k in range(radial):
            kn = (k+1) % radial
            bo=oi+k; bo2=oi+kn; to=ot+k; to2=ot+kn
            tris += [[bo, to, bo2], [bo2, to, to2]]
    _, ot = rings[-1]
    for k in range(radial):
        tris.append([ot, ot+k, ot+(k+1)%radial])
    _, ob = rings[0]
    for k in range(radial):
        tris.append([ob, ob+(k+1)%radial, ob+k])

    fixed = [i for i, v in enumerate(verts) if v[1] <= BASE_FIX_Y]
    print(f'[FEM] {len(verts)} nodes  {len(tets)} tets  '
          f'{len(fixed)} fixed  '
          f'r={inner_r}-{outer_r}mm  h={length}mm')
    return verts, tets, tris, fixed


def cable_pts_section(section_idx, angle_deg):
    """Waypoints for one tendon within section section_idx (Y band only)."""
    a = math.radians(angle_deg)
    cx = CABLE_OFFSET * math.cos(a)
    cz = CABLE_OFFSET * math.sin(a)
    # LENGTH is one physical section height.
    h = LENGTH
    y0 = section_idx * h
    y1 = (section_idx + 1) * h
    pts = []
    y = y0
    while y <= y1 + 1e-9:
        pts.append([cx, round(y, 4), cz])
        y += CABLE_STEP
    if not pts:
        return pts
    if abs(pts[-1][1] - y1) > 0.02:
        pts.append([cx, round(y1, 4), cz])
    return pts


def pull_point_for_section(section_idx, angle_deg):
    """Motor / routing point slightly below the lower face of this section."""
    a = math.radians(angle_deg)
    h = LENGTH
    y_base = section_idx * h
    pull_y = y_base - 5.0
    return [CABLE_OFFSET * math.cos(a), pull_y, CABLE_OFFSET * math.sin(a)]


def make_tube(pts, r=0.5, seg=6):
    verts, tris = [], []
    def ring(p):
        b = len(verts)
        for k in range(seg):
            a = 2*math.pi*k/seg
            verts.append([p[0]+r*math.cos(a), p[1], p[2]+r*math.sin(a)])
        return b
    bases = [ring(p) for p in pts]
    for i in range(len(pts)-1):
        b0, b1 = bases[i], bases[i+1]
        for k in range(seg):
            k1 = (k+1)%seg
            tris += [[b0+k, b0+k1, b1+k], [b0+k1, b1+k1, b1+k]]
    return verts, tris


def make_sphere(cx, cy, cz, r=4.0, rings=6, segs=10):
    verts, tris = [], []
    for ri in range(rings+1):
        phi = math.pi*ri/rings
        for si in range(segs):
            th = 2*math.pi*si/segs
            verts.append([cx + r*math.sin(phi)*math.cos(th),
                          cy + r*math.cos(phi),
                          cz + r*math.sin(phi)*math.sin(th)])
    for ri in range(rings):
        for si in range(segs):
            s1=(si+1)%segs
            a=ri*segs+si; b=ri*segs+s1; c=(ri+1)*segs+si; d=(ri+1)*segs+s1
            tris += [[a,c,b],[b,c,d]]
    return verts, tris


def make_disc(radius, height, radial=20, y0=0.0):
    verts, tris = [], []
    bc = len(verts); verts.append([0.0, y0, 0.0])
    br = []
    for k in range(radial):
        a = 2*math.pi*k/radial
        br.append(len(verts))
        verts.append([radius*math.cos(a), y0, radius*math.sin(a)])
    tc = len(verts); verts.append([0.0, y0+height, 0.0])
    tr = []
    for k in range(radial):
        a = 2*math.pi*k/radial
        tr.append(len(verts))
        verts.append([radius*math.cos(a), y0+height, radius*math.sin(a)])
    for k in range(radial):
        kn=(k+1)%radial
        tris.append([bc, br[kn], br[k]])
        tris.append([tc, tr[k],  tr[kn]])
        tris += [[br[k],br[kn],tr[k]],[br[kn],tr[kn],tr[k]]]
    return verts, tris


def sv(v):   return ' '.join(f'{p[0]} {p[1]} {p[2]}' for p in v)
def st4(t):  return ' '.join(f'{q[0]} {q[1]} {q[2]} {q[3]}' for q in t)
def stri(t): return ' '.join(f'{q[0]} {q[1]} {q[2]}' for q in t)


# ═══════════════════════════════════════════════════
# CONTROLLER
# ═══════════════════════════════════════════════════

class TDCRController(Sofa.Core.Controller):

    def __init__(self, cable_nodes, fem_ff, tip_mo, base_tip, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._cables   = cable_nodes
        self._fem      = fem_ff
        self._tip      = tip_mo
        self._base_tip = list(base_tip)
        self._disp     = [0.0] * NUM_CABLES
        self._target   = [0.0] * NUM_CABLES
        self._young    = YOUNG
        self._step     = 0
        self._last_mt  = 0.0
        self._t0       = time.time()
        self._csv_f    = open(CSV_FILE, 'a', newline='')
        self._writer   = csv.writer(self._csv_f)
        print('[CTRL] Controller ready.')
        print(f'[CTRL] state -> {STATE_FILE}')
        print('[CTRL] Run:  python tdcr_control.py  (new terminal)\n')

    def _angle(self, tp):
        h = math.sqrt(float(tp[0])**2 + float(tp[2])**2)
        return math.degrees(math.atan2(h, max(float(tp[1]), 0.001)))

    def _disp3(self, tp):
        d = [float(tp[i])-self._base_tip[i] for i in range(3)]
        return math.sqrt(sum(x*x for x in d))

    def onAnimateBeginEvent(self, _):
        try:
            if os.path.exists(CMD_FILE):
                mt = os.path.getmtime(CMD_FILE)
                if mt > self._last_mt:
                    self._last_mt = mt
                    with open(CMD_FILE) as f:
                        cmd = json.load(f)
                    if cmd.get('reset', False):
                        self._target = [0.0] * NUM_CABLES
                        self._disp   = [0.0] * NUM_CABLES
                        for cn in self._cables:
                            cn.CableConstraint.value.value = [0.0]
                        with open(CMD_FILE, 'w') as f:
                            json.dump({'c':[0]*NUM_CABLES,'young':self._young,
                                       'reset':False}, f)
                        print('[CTRL] RESET'); return
                    raw = cmd.get('c', [0.0] * NUM_CABLES)
                    if not isinstance(raw, list):
                        raw = [0.0] * NUM_CABLES
                    while len(raw) < NUM_CABLES:
                        raw.append(0.0)
                    self._target = [
                        float(max(0.0, min(MAX_PULL, v)))
                        for v in raw[:NUM_CABLES]]
                    ny = float(cmd.get('young', self._young))
                    if abs(ny - self._young) > 1.0:
                        self._young = ny
                        self._fem.youngModulus.value = self._young
                        print(f'[CTRL] E={self._young:.0f} kPa')
        except Exception:
            pass
        for i in range(NUM_CABLES):
            diff = self._target[i] - self._disp[i]
            if abs(diff) > 0.001:
                step = min(abs(diff), RAMP_RATE) * (1.0 if diff > 0 else -1.0)
                self._disp[i] += step
                self._cables[i].CableConstraint.value.value = [self._disp[i]]

    def onAnimateEndEvent(self, _):
        self._step += 1
        try:
            pos = self._tip.position.value
            if len(pos) == 0: return
            tp  = pos[0]
            ang = self._angle(tp)
            dsp = self._disp3(tp)
            t   = time.time() - self._t0
            row = [round(t, 4)] + [round(self._disp[i], 3) for i in range(NUM_CABLES)]
            row += [
                round(float(tp[0]), 3), round(float(tp[1]), 3),
                round(float(tp[2]), 3), round(ang, 3), round(dsp, 3)]
            self._writer.writerow(row)
            self._csv_f.flush()
            sec = [
                [round(self._disp[s * TENDONS_PER_SECTION + t], 3)
                 for t in range(TENDONS_PER_SECTION)]
                for s in range(NUM_SECTIONS)]
            with open(STATE_FILE, 'w') as f:
                json.dump({
                    'tip':    [round(float(tp[i]),4) for i in range(3)],
                    'cables': [round(d,4) for d in self._disp],
                    'sections': sec,
                    'angle':  round(ang,4), 'disp': round(dsp,4),
                    'step':   self._step,   'time': round(t,4)}, f)
            if self._step % 200 == 0:
                print(f'[{self._step:>6}] tip=({float(tp[0]):+6.1f},'
                      f'{float(tp[1]):5.1f},{float(tp[2]):+6.1f})mm  '
                      f'bend={ang:.1f}deg  '
                      f'S0={sec[0]} S1={sec[1]} S2={sec[2]} mm')
        except Exception:
            pass


# ═══════════════════════════════════════════════════
# SCENE
# ═══════════════════════════════════════════════════

def createScene(root):

    root.addObject('RequiredPlugin', pluginName=[
        'Sofa.Component.AnimationLoop',
        'Sofa.Component.Constraint.Lagrangian.Correction',
        'Sofa.Component.Constraint.Lagrangian.Solver',
        'Sofa.Component.Constraint.Projective',
        'Sofa.Component.LinearSolver.Direct',
        'Sofa.Component.LinearSystem',
        'Sofa.Component.Mapping.Linear',
        'Sofa.Component.Mass',
        'Sofa.Component.ODESolver.Backward',
        'Sofa.Component.Setting',
        'Sofa.Component.SolidMechanics.FEM.Elastic',
        'Sofa.Component.StateContainer',
        'Sofa.Component.Topology.Container.Dynamic',
        'Sofa.Component.Visual',
        'Sofa.GL.Component.Rendering3D',
        'Sofa.GL.Component.Shader',
        'SoftRobots',
    ])

    root.addObject('VisualStyle',
                   displayFlags='showVisualModels showBehaviorModels')
    root.addObject('BackgroundSetting', color=[0.1, 0.1, 0.15, 1.0])
    # Without lights, OglModel can render black in many GL builds.
    root.addObject('LightManager')
    root.addObject('PositionalLight', name='light1',
                   color=[0.95, 0.95, 0.95, 1.0], position=[180.0, 140.0, 180.0])
    root.addObject('PositionalLight', name='light2',
                   color=[0.45, 0.45, 0.5, 1.0], position=[-120.0, 80.0, -160.0])
    root.addObject('InteractiveCamera',
                   position=[0, 55, 250], lookAt=[0, 55, 0],
                   fieldOfView=45, zNear=1.0, zFar=1000.0)
    root.dt      = 0.005
    root.gravity = [0, 0, 0]
    root.addObject('FreeMotionAnimationLoop')
    root.addObject('BlockGaussSeidelConstraintSolver',
                   tolerance=1e-5, maxIterations=500)

    # ── FEM hollow cylinder ───────────────────────────────
    fem_v, fem_t, fem_tri, fixed = make_hollow_cylinder(
        INNER_R, OUTER_R, LENGTH * NUM_SECTIONS, radial=10, axial=20)

    robot = root.addChild('TDCR')
    robot.addObject('EulerImplicitSolver',
                    rayleighStiffness=0.8, rayleighMass=0.8)
    robot.addObject('MatrixLinearSystem', name='linsys',
                    template='CompressedRowSparseMatrixd')
    robot.addObject('SparseLDLSolver', name='lsolver',
                    template='CompressedRowSparseMatrixd',
                    linearSystem='@linsys')
    robot.addObject('GenericConstraintCorrection', linearSolver='@lsolver')
    robot.addObject('MechanicalObject', name='dofs',
                    template='Vec3d', position=sv(fem_v))
    robot.addObject('TetrahedronSetTopologyContainer', name='topo',
                    tetrahedra=st4(fem_t))
    robot.addObject('TetrahedronSetTopologyModifier')
    robot.addObject('TetrahedronSetGeometryAlgorithms', template='Vec3d')
    fem_ff = robot.addObject('TetrahedronFEMForceField', name='FEM',
                              template='Vec3d',
                              youngModulus=YOUNG, poissonRatio=POISSON,
                              method='large')
    robot.addObject('UniformMass', totalMass=TOTAL_MASS)
    robot.addObject('FixedProjectiveConstraint',
                    indices=' '.join(str(i) for i in fixed))

    # ── Visual: replicate STL skin for each section ────────
    stl_v, stl_t = load_stl(STL_FILE)
    if stl_v is not None:
        for s in range(NUM_SECTIONS):
            # Shift the STL vertices upward by s * LENGTH so each skin copy
            # lies inside the corresponding FEM region.
            y_off = s * LENGTH
            stl_v_off = [[float(p[0]), float(p[1]) + y_off, float(p[2])] for p in stl_v]

            vis = robot.addChild(f'VisualS{s}')
            vis.addObject(
                'OglModel',
                name='ogl',
                position=sv(stl_v_off),
                triangles=stri(stl_t),
                color=[0.88, 0.84, 0.68, 1.0],
            )
            vis.addObject('BarycentricMapping', input='@../dofs', output='@ogl')
        print('[VIS] STL skin replicated per section via BarycentricMapping')
    else:
        # Fallback: render FEM surface once
        vis = robot.addChild('Visual')
        vis.addObject('OglModel', name='ogl',
                      position=sv(fem_v), triangles=stri(fem_tri),
                      color=[0.88, 0.84, 0.68, 1.0])
        vis.addObject('IdentityMapping', input='@../dofs', output='@ogl')
        print('[VIS] FEM surface (no STL found)')

    # ── Tip tracker — yellow sphere ───────────────────────
    # Choose the outer-wall node at the maximum Y (avoids picking an inner-wall
    # node that would place the marker outside the hollow FEM volume).
    tip_idx = max(
        range(len(fem_v)),
        key=lambda i: (fem_v[i][1], fem_v[i][0] * fem_v[i][0] + fem_v[i][2] * fem_v[i][2]),
    )
    tp = [float(fem_v[tip_idx][j]) for j in range(3)]
    tip_node = robot.addChild('TipTracker')
    tip_mo   = tip_node.addObject('MechanicalObject', name='dofs',
                                   template='Vec3d',
                                   position=f'{tp[0]} {tp[1]} {tp[2]}')
    tip_node.addObject('BarycentricMapping', input='@../dofs', output='@dofs')
    # Tip marker: must stay INSIDE the FEM solid for BarycentricMapping (no NaNs).
    # Shift slightly inward (radial) and down (Y) so the sphere mesh lies in bulk.
    rx, rz = float(tp[0]), float(tp[2])
    rh = math.sqrt(rx * rx + rz * rz) or 1.0
    nx, nz = rx / rh, rz / rh
    inward = 5.0
    cy = float(tp[1]) - 3.5
    cx = float(tp[0]) - nx * inward
    cz = float(tp[2]) - nz * inward
    sp_v, sp_t = make_sphere(cx, cy, cz, r=2.8, rings=5, segs=8)
    tip_vis = robot.addChild('TipMarkerVis')
    tip_vis.addObject('OglModel', name='ogl',
                      position=sv(sp_v), triangles=stri(sp_t),
                      color=[1.0, 0.85, 0.0, 1.0])
    tip_vis.addObject('BarycentricMapping', input='@../dofs', output='@ogl')
    print(f'[TIP] tracker at ({tp[0]:.1f}, {tp[1]:.1f}, {tp[2]:.1f})mm  '
          f'(marker mesh mapped from bulk)')

    # ── 3 sections × 3 tendons = 9 cables ──────────────────
    cable_nodes = []
    ci = 0
    for s in range(NUM_SECTIONS):
        for t in range(TENDONS_PER_SECTION):
            angle_deg = CABLE_ANGLES[t]
            color = CABLE_COLORS[ci]
            name = f'S{s}_T{t+1}'
            pts = cable_pts_section(s, angle_deg)
            npts = len(pts)
            pull = pull_point_for_section(s, angle_deg)
            cn = robot.addChild(name)
            cn.addObject('MechanicalObject', name='dofs',
                         template='Vec3d', position=sv(pts))
            cn.addObject('CableConstraint', name='CableConstraint',
                         template='Vec3d',
                         indices=' '.join(str(i) for i in range(npts)),
                         pullPoint=f'{pull[0]} {pull[1]} {pull[2]}',
                         value=0.0, valueType='displacement', hasPullPoint=True)
            cn.addObject('BarycentricMapping', input='@../dofs', output='@dofs',
                         mapForces=True, mapMasses=False)
            tv, tt = make_tube(pts, r=CABLE_R, seg=6)
            cv = cn.addChild(f'Vis_{name}')
            cv.addObject('OglModel', name='ogl',
                         position=sv(tv), triangles=stri(tt), color=color)
            cv.addObject('IdentityMapping', input='@../dofs', output='@ogl')
            cable_nodes.append(cn)
            y0 = s * LENGTH
            y1 = (s + 1) * LENGTH
            print(f'[CABLE] {name}  secY=[{y0:.0f},{y1:.0f}]  {angle_deg:.0f}deg  '
                  f'{npts}pts  pull=({pull[0]:.1f},{pull[1]:.1f},{pull[2]:.1f})')
            ci += 1

    # ── Static motor base ─────────────────────────────────
    bv, bt = make_disc(25.0, 18.0, radial=24, y0=-20.0)
    motor = root.addChild('MotorBase')
    motor.addObject('OglModel', name='ogl',
                    position=sv(bv), triangles=stri(bt),
                    color=[0.2, 0.2, 0.25, 1.0])

    # ── Section interface rings (visual only) ───────────
    sec_h = LENGTH
    for k in range(1, NUM_SECTIONS):
        y_ring = k * sec_h
        dv, dt = make_disc(22.0, 0.35, radial=32, y0=y_ring)
        ring = root.addChild(f'SectionRing{k}')
        ring.addObject('OglModel', name='ogl',
                       position=sv(dv), triangles=stri(dt),
                       color=[0.92, 0.72, 0.12, 0.42])

    # ── Controller ────────────────────────────────────────
    root.addObject(TDCRController(
        name='ctrl', cable_nodes=cable_nodes,
        fem_ff=fem_ff, tip_mo=tip_mo, base_tip=tp))

    print()
    print('+-------------------------------------------------------+')
    print('|  TDCR — 3 sections × 3 tendons (9 cables)            |')
    print('|  STL skin + section rings + tip marker                |')
    print('|  Control: python tdcr_control.py  (new terminal)     |')
    print('+-------------------------------------------------------+')
    print()
    return root
