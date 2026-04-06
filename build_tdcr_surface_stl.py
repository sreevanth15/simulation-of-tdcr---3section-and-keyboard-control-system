#!/usr/bin/env python3
"""
This project uses YOUR physical scan / CAD export:  sofa_tdcr/tdcr_surface.stl

Do not regenerate or overwrite that file from here — it matches your 3D-printed body.

If you need a backup mesh for another tool, copy tdcr_surface.stl elsewhere manually.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, "tdcr_surface.stl")

if __name__ == "__main__":
    if os.path.isfile(STL):
        print(f"[OK] Using existing physical model STL (not modified):\n     {STL}")
    else:
        print(f"[MISSING] Place your tdcr_surface.stl next to this script:\n     {STL}")
