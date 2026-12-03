#!/usr/bin/env python3
"""Build a Ferrari LaFerrari style 65 degree V12 (F140FE) from the inline-4 parts.

Standard library only. Usage:
    python3 -I engines/ferrari_laferrari/build_laferrari.py [i4_mesh] [out_file]
    (defaults: engines/inline4_fit/engine.mesh -> engines/ferrari_laferrari/laferrari.mesh)

As the Lexus LFA (engines/lexus_lfa/build_lfa.py): the inline-4's piston and rod, scaled to the 94 mm
bore and the rod length, on a procedural crank, crankcase, two banks, heads and cam covers
(tools/meshlib.py's Donor, build_crank and build_block).

F140FE: 6262 cc, 94 x 75.2 mm, 13.5:1, 65 deg V. Six crankpins 120 deg apart, each shared by one rod
from each bank side by side, so each bank fires as an even inline-6 (every 120 deg). A 60 deg V would
put the other bank's cylinder exactly half way; Ferrari's 65 deg V (room for the intake between the
banks, a lower centre of gravity) makes the twelve fire 65 / 55 deg apart, alternately. Firing order
1-7-5-11-3-9-6-12-2-8-4-10 (Ferrari's V12 order, cylinders 1-6 bank A, 7-12 bank B). Estimates
(Ferrari does not publish them): rod 147 mm, crankpin spacing 106 mm.

Layout (mesh space, mm, the car conventions of engines/audi_rs3/): crank axis = Z through (0, 0), "up"
is -Y, the front of the car at -Z, the gearbox behind the flywheel at +Z. The V stands upright, each
bank 32.5 deg off vertical. Cylinders 1-6 are bank A (toward -X), front to back, 7-12 bank B (toward
+X); cylinder n+6 shares cylinder n's pin, behind it along the crank.

--tuned yes writes the same mesh: the straight-pipe build keeps the engine and changes the exhaust,
which the header draws.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
from meshlib import CRANK, BLOCK, Donor, build_crank, main_shells, build_block, write_engine, primary_meta  # noqa: E402

# ---- Ferrari F140FE numbers ------------------------------------------------------------------
BORE = 94.0
STROKE = 75.2
THROW = STROKE / 2.0
ROD_L = 147.0           # estimate, rod / stroke 1.95 (a short-stroke 9250 rpm engine)
V_ANGLE = 65.0
PIN_PITCH = 106.0       # crankpin to crankpin along the crank (= bore spacing in a bank), estimate
ROD_PITCH = 33.0        # the two big ends side by side on one pin (the scaled donor rod is ~31 mm wide)
FIRING = (1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10)
BANK_A_ORDER = (1, 5, 3, 6, 2, 4)   # bank A alone: an even inline-6, every 120 deg
REST_LOCAL1 = 30.0      # rest pose: cylinder 1 is 30 deg past TDC
SQUISH = 1.0

BANK_A = -V_ANGLE / 2.0
BANK_B = +V_ANGLE / 2.0

# Ferrari's cam covers: red crackle paint, see-through like the block
ROSSO = (0.70, 0.03, 0.03, 0.32, 0.1, 0.55, 1)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "inline4_fit", "engine.mesh")
    out_file = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, "laferrari.mesh")
    donor = Donor(src)
    mats = list(donor.mats) + [ROSSO]
    MAT_RED = len(mats) - 1
    MAT_CRANK = 2
    f = donor.fit(BORE, THROW, ROD_L)
    assert 2.0 * f.rod_half_w < ROD_PITCH, "big ends overlap on the shared pin"

    # firing lags: bank A every 120 deg in its inline-6 order, each B cylinder the V angle after the A
    # cylinder on its pin (so 65 / 55 deg between successive firings)
    n = 12
    lag = [0.0] * n
    for k, cn in enumerate(BANK_A_ORDER):
        lag[cn - 1] = 120.0 * k
        lag[cn + 5] = 120.0 * k + V_ANGLE
    order = sorted(range(n), key=lambda c: lag[c])
    assert tuple(c + 1 for c in order) == FIRING, "lags do not give the firing order"

    # ---- cylinders ---------------------------------------------------------------------------
    pin_z = [(-2.5 + i) * PIN_PITCH for i in range(6)]
    theta_a = [(REST_LOCAL1 - lag[i]) % 360.0 for i in range(6)]      # bank A local crank angle at rest
    pin_ang = [BANK_A + t for t in theta_a]                            # the pins' mesh angles
    layout = []  # (z, local crank angle at rest, bank, lag)
    for i in range(6):
        layout.append((pin_z[i] - ROD_PITCH / 2.0, theta_a[i], BANK_A, lag[i]))
    for i in range(6):
        layout.append((pin_z[i] + ROD_PITCH / 2.0, (pin_ang[i] - BANK_B) % 360.0, BANK_B, lag[i + 6]))
    deck_y = f.deck_y(SQUISH)
    out_cyls, out_groups = f.cylinders(layout, deck_y)

    # ---- crankshaft (mesh space): six pins 120 deg apart, two rods on each -------------------------
    R_MAIN = f.s * 19.2
    R_PIN = f.s * 17.0
    skirt_bdc = ROD_L - THROW - f.skirt_below
    R_CW = skirt_bdc - 6.0          # counterweights clear the piston skirts at BDC, with margin
    pins = [(pin_z[i], ROD_PITCH, pin_ang[i]) for i in range(6)]
    crank, mains, w_lo, w_hi, z_primary = build_crank(pins, THROW, R_MAIN, R_PIN, R_CW, 12.0, 54.0, 36.0)
    out_groups.append((CRANK, -1, MAT_CRANK, crank))
    out_groups += main_shells(mains, R_MAIN)

    # ---- block (see-through): a shallow dry-sump crankcase, two banks, heads and red cam covers -------
    case_r = max(R_CW, R_PIN + THROW + 30.0) + 14.0
    banks = []
    for bank in (BANK_A, BANK_B):
        zs = [cy_[0] for cy_ in out_cyls if abs(math.degrees(cy_[8]) - bank) < 1e-6]
        banks.append((bank, min(zs), max(zs)))
    block, red = build_block(banks, BORE, deck_y, case_r, (w_lo - 50.0, w_hi + 45.0), case_r + 15.0, 8.0, 95.0, 22.0, 12.0)
    out_groups.append((BLOCK, -1, 0, block))
    out_groups.append((BLOCK, -1, MAT_RED, red))

    # ---- report ---------------------------------------------------------------------------------
    disp = n * math.pi / 4 * BORE ** 2 * STROKE / 1000.0
    print("Ferrari LaFerrari style 65 deg V12 (F140FE) from the inline-4 parts")
    print("  bore %.1f  stroke %.1f  rod %.1f  -> %.0f cc   V %.0f deg, banks %+.1f / %+.1f deg"
          % (BORE, STROKE, ROD_L, disp, V_ANGLE, BANK_A, BANK_B))
    print("  parts scaled x%.4f; rod beam %.1f -> %.1f mm (beam x%.3f, eyes rigid)" % (f.s, f.L_s, ROD_L, f.k_beam))
    print("  piston crown %.1f above pin, skirt %.1f below; deck at %.1f; counterweight R %.1f (skirt at BDC %.1f)"
          % (f.crown_above, f.skirt_below, -deck_y, R_CW, skirt_bdc))
    print("  crank z %.1f .. %.1f, flywheel side at z %.1f" % (w_lo - 48.0, w_hi + 42.0, z_primary))
    for c in range(n):
        cy_ = out_cyls[c]
        print("  cyl %2d bank %s  z %+6.1f  rest crank %6.1f deg from TDC  fires at %3.0f deg"
              % (c + 1, "A" if c < 6 else "B", cy_[0], math.degrees(cy_[6]) % 360, lag[c]))

    size = write_engine(out_file, donor.root, mats, out_cyls, out_groups, [("banked", [1.0]), primary_meta(z_primary)])
    print("wrote %s (%.1f MB, %d groups)" % (out_file, size / 1e6, len(out_groups)))


if __name__ == "__main__":
    main()
