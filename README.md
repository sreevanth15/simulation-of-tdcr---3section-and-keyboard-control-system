# TDCR SOFA Simulation — Troubleshooting & Run Guide

---

## ⚠️ The #1 mistake causing ALL your errors

**You were loading an old `.scn` file, NOT `tdcr.py`.**

The SOFA title bar in your screenshot showed: `SOFA - TDCR_3D.scn`

Our Python script was never executed. Every error came from that old scene.

---

## ✅ Correct way to run (Windows)

### Option A — Command line (recommended)
```cmd
cd C:\path\to\your\folder
C:\Users\vanth\Desktop\SOFA_v25.12.00_Win64\bin\runSofa.exe tdcr.py
```

### Option B — Drag and drop
Drag **`tdcr.py`** directly onto **`runSofa.exe`**

### Option C — File menu
Open runSofa → **File → Open Simulation** → select **`tdcr.py`**

> ❌ Do NOT open `TDCR_3D.scn` or any `.scn` file

---

## What every log error meant (and how it is fixed)

| Log line | Error | Root cause | Fix in new tdcr.py |
|---|---|---|---|
| L7–9 | `Trying to add a BaseVisualStyle… only one permitted` | Two `VisualStyle` objects added to Root | Exactly ONE `VisualStyle` at Root |
| L10–12 | `Unused Attribute: "force"` | Old scene used `ConstantForceField` with wrong attribute | Zero `ConstantForceField` in script |
| L13 | `Trying to add a BaseState… OglModel into Root` | `OglModel` placed directly in Root node | All `OglModel` objects inside child nodes only |
| L16 | `StiffSpringForceField alias` deprecated | Old scene had spring force fields | No springs used at all |
| L18 | `threshold has not been set` | `CGLinearSolver` used without setting threshold | Replaced with `SparseLDLSolver` (no threshold needed) |
| L19–21 | `No input force has been set` | `ConstantForceField` had no `forces` or `totalForce` | Removed entirely — cables use `CableConstraint` |
| L22 | `Neither .obj file nor topology` | `OglModel` had no geometry source | Every `OglModel` gets explicit `position=` attribute |
| L23 | `No camera in this scene, I created one` | No camera defined | `InteractiveCamera` explicitly added |
| L29–34 | `vector forces size mismatches with indices size` | `ConstantForceField` force list length ≠ indices list length | Removed entirely |

---

## Expected clean log after loading tdcr.py

You should see **zero `[ERROR]`** lines.  
Acceptable warnings: plugin double-load warnings (harmless on Windows).

---

## What you should see in the viewport

- A **vertical white/ivory column** (backbone) with grey disc rings
- Dark grey cylinder below it (motor base)
- Robot droops slightly under gravity (–Y)
- Pressing `1` / `2` / `3` causes visible bending

---

## Prerequisites check

```
✅ SOFA v25.12  (you have this)
✅ SoftRobots plugin  (loaded at line 27 of your log — already installed!)
✅ STLIB plugin  (loaded at line 25 — already installed!)
```

You already have everything needed. Just load the correct file.

---

## Keyboard controls

| Key | Action |
|-----|--------|
| `1` | Cable 1 — tighten (+2 mm) |
| `Q` | Cable 1 — loosen  (−2 mm) |
| `2` | Cable 2 — tighten |
| `W` | Cable 2 — loosen  |
| `3` | Cable 3 — tighten |
| `E` | Cable 3 — loosen  |
| `R` | Reset all to 0 |

> Click the 3-D viewport once before pressing keys.

---

## Tuning parameters (top of tdcr.py)

```python
LENGTH       = 600.0   # mm  — backbone height
BACKBONE_R   =   8.0   # mm  — cross-section radius
NUM_DISCS    =  22     # number of spacer discs
CABLE_OFFSET =  15.0   # mm  — tendon radial distance from axis
YOUNG        = 800.0   # increase for stiffer backbone (e.g. 5000)
KEY_STEP     =   2.0   # mm per keypress (increase for faster bending)
BASE_FIX_Y   =  40.0   # mm — height of fixed base zone
```

---

## If the robot is unstable / explodes

Reduce the timestep:
```python
root.dt = 0.001   # change from 0.01 to 0.001
```
Or increase damping:
```python
robot.addObject("EulerImplicitSolver",
                 rayleighStiffness=0.3,   # was 0.1
                 rayleighMass=0.3)
```
