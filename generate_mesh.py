#!/usr/bin/env python3
# TDCR Mesh Generator v3 — parametric cylinder (no STL issues)
# Generates a clean volumetric mesh matching your robot's inner dimensions.
# Run: python generate_mesh.py

import gmsh, math, os, sys

HERE    = os.path.dirname(os.path.abspath(__file__))
MSH_OUT = os.path.join(HERE, 'tdcr_volume.msh')

# ── Robot inner backbone dimensions (from STL analysis) ──────
INNER_R = 6.7    # mm  inner radius of backbone channel
OUTER_R = 7.4    # mm  outer radius of backbone channel
HEIGHT  = 111.0  # mm  robot height

print('='*52)
print('  TDCR Mesh Generator v3 — parametric')
print(f'  Backbone: r={INNER_R}-{OUTER_R}mm, h={HEIGHT}mm')
print(f'  Output: {MSH_OUT}')
print('='*52)

gmsh.initialize()
gmsh.model.add('TDCR_backbone')
gmsh.option.setNumber('General.Terminal', 1)

# ── Build hollow cylinder using Gmsh OpenCASCADE ─────────────
# OpenCASCADE gives perfect, watertight geometry
gmsh.model.occ.addCylinder(0, 0, 0, 0, HEIGHT, 0, OUTER_R, tag=1)
gmsh.model.occ.addCylinder(0, 0, 0, 0, HEIGHT, 0, INNER_R, tag=2)

# Subtract inner from outer = hollow tube
gmsh.model.occ.cut([(3,1)], [(3,2)], tag=3)
gmsh.model.occ.synchronize()

# ── Physical groups so SOFA can identify regions ─────────────
vols = gmsh.model.getEntities(3)
gmsh.model.addPhysicalGroup(3, [v[1] for v in vols], tag=1)
gmsh.model.setPhysicalName(3, 1, 'Backbone')

# ── Mesh size settings ────────────────────────────────────────
# Coarser = faster, finer = more accurate
gmsh.option.setNumber('Mesh.CharacteristicLengthMin', 1.0)
gmsh.option.setNumber('Mesh.CharacteristicLengthMax', 2.5)
gmsh.option.setNumber('Mesh.Algorithm3D', 1)   # Delaunay
gmsh.option.setNumber('Mesh.Optimize', 1)
gmsh.option.setNumber('Mesh.OptimizeNetgen', 1)

# ── Generate mesh ─────────────────────────────────────────────
print('[1] Generating 3D tetrahedral mesh...')
gmsh.model.mesh.generate(3)
print('[2] Optimizing mesh quality...')
gmsh.model.mesh.optimize('Netgen')

# ── Save ──────────────────────────────────────────────────────
print('[3] Saving MSH v2 (SOFA format)...')
gmsh.option.setNumber('Mesh.MshFileVersion', 2.2)
gmsh.write(MSH_OUT)

nodes = gmsh.model.mesh.getNodes()
elems = gmsh.model.mesh.getElements(3)
n_tets = len(elems[1][0]) if elems[1] else 0

print()
print('='*52)
print('  SUCCESS — Clean volumetric mesh created!')
print(f'  Nodes      : {len(nodes[0])}')
print(f'  Tetrahedra : {n_tets}')
print(f'  Saved to   : {MSH_OUT}')
print('='*52)
print()
print('Now run SOFA:')
print('  cd C:\\Users\\vanth\\Desktop\\SOFA_v25.12.00_Win64')
print('  bin\\runSofa.exe sofa_tdcr\\tdcr.py')
gmsh.finalize()
