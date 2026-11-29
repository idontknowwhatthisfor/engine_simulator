#!/usr/bin/env python3
"""Build a Nissan RB26DETT style inline-6 (the Skyline GT-R's twin-turbo 2.6) from the inline-4 parts.

Standard library only. Usage:
    python3 -I engines/nissan_rb26/build_rb26.py [i4_mesh] [out_file]
    (defaults: engines/inline4_fit/engine.mesh -> engines/nissan_rb26/rb26.mesh)

The engine is tools/meshlib.py's inline_engine() (as the RS 3: donor piston and rod from the
inline-4, scaled to the bore and the rod length; a procedural crank, crankcase, block and head). This
file only gives the six-cylinder's numbers.

Nissan RB26DETT (R34 Skyline GT-R, BNR34): 2568 cc, 86.0 x 73.7 mm, 8.5:1, firing 1-5-3-6-2-4 with
the crankpins 120 deg apart in three planes (even firing every 120 deg). Rod 121.5 mm (the RB26's
rod, centre to centre). Cast-iron block, forged steel crank on seven mains. Estimates: bore pitch
94 mm, the block upright (it sits nearly upright, along the car).

Mesh space as for the inline-4: crank axis = Z, "up" is -Y; the car's gearbox goes behind the
flywheel at +Z.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
from meshlib import inline_engine  # noqa: E402

# ---- Nissan RB26DETT numbers -------------------------------------------------------------------
BORE = 86.0
STROKE = 73.7
ROD_L = 121.5
PITCH = 94.0            # bore centre spacing (estimate)
INCLINE = 0.0
FIRING = (1, 5, 3, 6, 2, 4)

# the RB26's crinkle-red cam covers, see-through like the block
NISMO_RED = (0.55, 0.06, 0.05, 0.32, 0.55, 0.45, 1)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "inline4_fit", "engine.mesh")
    out_file = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, "rb26.mesh")
    inline_engine(src, out_file, "Nissan RB26DETT style inline-6", BORE, STROKE, ROD_L, PITCH, INCLINE,
                  FIRING, NISMO_RED)


if __name__ == "__main__":
    main()
