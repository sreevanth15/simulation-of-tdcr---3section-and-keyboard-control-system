# TDCR SOFA Simulation — Complete Knowledge Transfer
## Project Summary for New Chat Session

---

## 1. WHAT WAS BUILT

A complete Tendon-Driven Continuum Robot (TDCR) simulation using SOFA Framework v25.12
with SofaPython3, controlled via Geomagic Touch haptic device and keyboard.

### Physical Robot (from images)
- Backbone: spring/coil structure, ~111mm tall, outer radius 17.7mm, inner channel 7.4mm
- 3 tendons at 120° apart (90°, 210°, 330°), cable offset 20mm from axis
- Motor base: cylindrical platform with 3 Dynamixel motors
- Material: 3D printed TPU/silicone-like backbone

### STL File
- File: tdcr_surface.stl (121KB, binary STL)
- 2472 triangles, 1193 unique vertices
- Height: 111mm, outer radius: 17.74mm, inner radius: 7.43mm
- Centred at X=17.6mm, Z=17.5mm in original coordinates

---

## 2. FILE STRUCTURE

```
C:\Users\vanth\Desktop\SOFA_v25.12.00_Win64\
├── bin\
│   └── runSofa.exe
├── plugin_list.conf          ← SofaPython3 added here
└── sofa_tdcr\
    ├── tdcr.py               ← MAIN SOFA simulation
    ├── tdcr_control.py       ← keyboard cable controller
    ├── haptic_control.py     ← Geomagic Touch controller
    ├── generate_mesh.py      ← Gmsh volumetric mesh generator
    ├── plot_workspace.py     ← matplotlib bending graph plotter
    ├── tdcr_surface.stl      ← your STL visual model
    ├── tdcr_volume.msh       ← generated volumetric FEM mesh
    ├── tdcr_cmd.json         ← shared command file (controller→SOFA)
    ├── bending_data.csv      ← recorded tip positions (auto-generated)
    └── cables\
        ├── Cable1.json
        ├── Cable2.json
        └── Cable3.json
```

---

## 3. HOW TO RUN

### Run simulation
```cmd
cd C:\Users\vanth\Desktop\SOFA_v25.12.00_Win64
bin\runSofa.exe sofa_tdcr\tdcr.py
```
Press ▶ Play in SOFA.

### Run keyboard controller (Terminal 2)
```cmd
cd C:\Users\vanth\Desktop\SOFA_v25.12.00_Win64\sofa_tdcr
python tdcr_control.py
```
Commands: 1/4=C1  2/5=C2  3/6=C3  r=reset  s+/s-=stiffness  q=quit

### Run haptic controller (Terminal 2, instead of keyboard)
```cmd
python haptic_control.py
```
Hold stylus neutral → Enter to calibrate → tilt to bend robot → button=reset

### Generate volumetric mesh (run once)
```cmd
python generate_mesh.py
```
Requires: pip install gmsh

### Plot bending graph (after simulation)
```cmd
pip install matplotlib numpy
python plot_workspace.py
```

---

## 4. SOFA v25.12 BREAKING CHANGES (already fixed)

| Old name | New name in v25.12 |
|---|---|
| BackgroundColor | BackgroundSetting |
| GenericConstraintSolver | BlockGaussSeidelConstraintSolver |
| GenericConstraintCorrection(solverName=) | GenericConstraintCorrection(linearSolver=@path) |
| SparseLDLSolver (alone) | SparseLDLSolver + MatrixLinearSystem |
| FixedConstraint | FixedProjectiveConstraint |
| OglModel without triangles= | OglModel needs position= AND triangles= |

### Plugin additions required
- Add `SofaPython3` to `bin\plugin_list.conf`
- Command: `echo SofaPython3 >> bin\plugin_list.conf`

---

## 5. SOFA SCENE ARCHITECTURE (tdcr.py)

```
root
├── RequiredPlugin (16 plugins)
├── VisualStyle
├── BackgroundSetting
├── InteractiveCamera  position=[0,55,250] lookAt=[0,55,0]
├── FreeMotionAnimationLoop       ← required for CableConstraint
├── BlockGaussSeidelConstraintSolver  tolerance=1e-5 maxIter=500
│
├── TDCR  (robot node)
│   ├── EulerImplicitSolver  rayleighStiffness=0.8 rayleighMass=0.8
│   ├── MatrixLinearSystem   template=CompressedRowSparseMatrixd
│   ├── SparseLDLSolver      linearSystem=@linsys
│   ├── GenericConstraintCorrection  linearSolver=@lsolver
│   ├── MechanicalObject     (FEM vertices)
│   ├── TetrahedronSetTopologyContainer
│   ├── TetrahedronFEMForceField  E=50000 nu=0.45 method=large
│   ├── UniformMass          totalMass=30g
│   ├── FixedProjectiveConstraint  (nodes with Y<=20mm)
│   │
│   ├── Cable1  (child, 90°)
│   │   ├── MechanicalObject  (waypoints)
│   │   ├── CableConstraint   valueType=displacement hasPullPoint=True
│   │   ├── BarycentricMapping
│   │   └── Vis_Cable1 → OglModel (red tube)
│   ├── Cable2  (210°, green)
│   ├── Cable3  (330°, blue)
│   │
│   ├── Visual → OglModel (STL) + BarycentricMapping
│   └── TipTracker → MechanicalObject + BarycentricMapping + sphere visual
│
├── ConeGuide  (static visual)
└── MotorBase  (static visual)
```

---

## 6. KEY PARAMETERS (top of tdcr.py)

```python
LENGTH       = 111.0   # mm  actual STL height
BACKBONE_R   =   6.0   # mm  FEM cylinder radius
CABLE_OFFSET =  20.0   # mm  tendon radial distance from axis
CABLE_R      =   0.8   # mm  visual wire radius
CABLE_STEP   =   8.0   # mm  cable waypoint spacing
YOUNG        = 50000.0 # stiffness — increase to stiffen
POISSON      =  0.45   # nearly incompressible rubber
TOTAL_MASS   =  30.0   # grams
BASE_FIX_Y   =  20.0   # mm — nodes below this Y are clamped
MAX_PULL     =  30.0   # mm — max cable shortening
RAMP_RATE    =   0.2   # mm per step — controls smoothness (lower=smoother)
CABLE_ANGLES = [90.0, 210.0, 330.0]   # degrees, 120° apart
```

---

## 7. CONTROL SYSTEM

### File-based communication (why: SOFA v25.12 blocks keyboard events in ImGui)

**tdcr_cmd.json** — controller writes, SOFA reads every step:
```json
{"c": [15.0, 0.0, 6.0], "young": 50000.0, "reset": false}
```

**bending_data.csv** — SOFA writes every step:
```
time_s, c1_mm, c2_mm, c3_mm, tip_x, tip_y, tip_z, bending_angle_deg, tip_disp_mm
```

### Ramping (prevents wobble)
```python
RAMP_RATE = 0.2   # mm per simulation step
# Each step: current += min(|target-current|, RAMP_RATE) * sign
# Smooth approach to target — no sudden jumps → no oscillation
```

---

## 8. MESH PIPELINE

### STL (surface, visual only)
- 2472 triangles — hollow coil/spring shape
- Cannot be volumetrically meshed (non-manifold edges, overlapping facets)
- Used ONLY for visual rendering via OglModel + BarycentricMapping

### Volumetric mesh (FEM physics)
- Generated by Gmsh using OpenCASCADE kernel (parametric, not from STL)
- Hollow cylinder: inner r=6.7mm, outer r=7.4mm, h=111mm
- Tet size: 1.0–2.5mm → ~5000 tetrahedra
- Saved as MSH v2.2 (required for SOFA MeshGmshLoader)
- Physical group "Backbone" (tag=1)

### Why cylinder not coil shape for FEM
The coil outer structure is rigid/decorative. The flexible element is the
inner backbone channel (r=7.4mm). A hollow cylinder at that radius is
physically correct for FEM. STL maps onto it via BarycentricMapping.

---

## 9. HAPTIC DEVICE INTEGRATION

### Hardware
- Device: Geomagic Touch (Phantom Omni)
- SDK: OpenHaptics Developer 3.5.0
- HD.dll location: C:\OpenHaptics\Developer\3.5.0\lib\x64\Release\HD.dll
- OH_SDK_BASE env variable: C:\OpenHaptics\Developer\3.5.0

### Python approach: ctypes (no pip install needed)
```python
import ctypes
HD_DLL = r'C:\OpenHaptics\Developer\3.5.0\lib\x64\Release\HD.dll'
hd = ctypes.CDLL(HD_DLL)           # confirmed working
handle = hd.hdInitDevice(None)      # connect default device
```

### Position mapping (device → cables)
```python
# Device XZ displacement → cable pull via projection
for i, ang in enumerate([90.0, 210.0, 330.0]):
    a    = math.radians(ang)
    proj = dx * math.cos(a) + dz * math.sin(a)
    pull = max(0.0, min(proj * SCALE, MAX_PULL))
    cables[i] = pull
# SCALE=0.6, DEADZONE=4.0mm
```

### Force feedback
When cable pull > 70% of MAX_PULL, apply resistive force opposing device motion.

### Status: HD.dll loads OK. hdInitDevice() troubleshooting ongoing.
Checklist:
1. Run Touch_Setup.exe first — confirm device Connected
2. Close Touch_Setup before running haptic_control.py
3. Run as Administrator
4. Device needs green LED (powered + connected)

---

## 10. SOFAGYM INTEGRATION (planned, not yet built)

### What SofaGym gives you
- Train RL agent (SAC/PPO) to autonomously control cables
- Agent learns: given tip position → which cables to pull → reach target
- Full workspace mapping, optimal policy, sim-to-real transfer

### What needs to be written
- tdcr_env.py: Gym environment wrapper (~150 lines)
- train.py: RL training with stable-baselines3 (~30 lines)
- evaluate.py: test trained policy (~30 lines)
- Add state export to tdcr.py: write tdcr_state.json every step

### Recommended RL algorithm
SAC (Soft Actor-Critic) — best for 3D continuous cable control

### Install
```cmd
pip install stable-baselines3 gymnasium
```

---

## 11. IMPORTANT LESSONS LEARNED

1. **SofaPython3 not in plugin_list.conf by default** — must add manually
2. **SOFA v25.12 renamed many components** — see table in section 4
3. **OglModel segfault** — caused by missing triangles= parameter
4. **GenericConstraintCorrection** — must use linearSolver=@path not solverName=string
5. **SparseLDLSolver** — requires explicit MatrixLinearSystem in v25.12
6. **Keyboard events** — don't work in SofaPython3 v25.12 ImGui GUI → use file-based control
7. **STL meshing** — direct volumetric meshing fails due to non-manifold edges → use parametric Gmsh geometry
8. **Rayleigh damping** — must be 0.8+ to prevent wobble on cable actuation
9. **RAMP_RATE** — essential for smooth cable actuation without oscillation
10. **cd then run** — always two separate commands, never combined

---

## 12. PYTHON ENVIRONMENT

```
Python: 3.12.10 (MSC v.1943 64 bit AMD64)
SOFA:   v25.12.00 Win64
Gmsh:   installed via pip install gmsh
```

Installed packages needed:
```cmd
pip install gmsh matplotlib numpy
```

---

## 13. QUICK REFERENCE — COMMON ERRORS AND FIXES

| Error | Fix |
|---|---|
| Cannot load .py: SofaPython3 not loaded | echo SofaPython3 >> bin\plugin_list.conf |
| BackgroundColor not found | Use BackgroundSetting |
| GenericConstraintSolver not found | Use BlockGaussSeidelConstraintSolver |
| solverName attribute error | Use linearSolver=@lsolver |
| MatrixLinearSystem null size | Add MatrixLinearSystem before SparseLDLSolver |
| OglModel segfault (SIGSEGV) | Add triangles= to every OglModel |
| FixedConstraint deprecated | Use FixedProjectiveConstraint |
| Robot falls/compresses | Increase YOUNG, set gravity=[0,0,0] |
| Wobble on cable pull | Lower RAMP_RATE, increase rayleighStiffness |
| Keys not working | Use file-based control (tdcr_cmd.json) |
| STL meshing PLC error | Use parametric Gmsh cylinder instead |
| HD.dll not found | Add C:\OpenHaptics\Developer\3.5.0\lib\x64\Release to PATH |

---
*Generated from conversation history — TDCR SOFA simulation project*
