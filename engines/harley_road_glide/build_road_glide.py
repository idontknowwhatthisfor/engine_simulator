#!/usr/bin/env python3
"""Build the 2023 Harley-Davidson Road Glide's Milwaukee-Eight 114: a 45 degree air/oil-cooled V-twin
with both rods on one crankpin, from the inline-4 parts.

Standard library only. Usage:
    python3 -I engines/harley_road_glide/build_road_glide.py [i4_mesh] [out_file]
    (defaults: engines/inline4_fit/engine.mesh -> engines/harley_road_glide/road_glide.mesh; the
    Screamin' Eagle 131 big-bore build for --tuned yes, road_glide_131.mesh, goes next to it)

As the Ducati V4 (engines/ducati_v4/build_v4.py): the inline-4's piston and rod, scaled to the bore
and the rod length, on a procedural crank, crankcase, two barrels, heads and rocker covers (tools/
meshlib.py's Donor, build_crank and build_block). Added here: the Harley's look, cooling fins round
both barrels and heads, two full flywheel discs in place of counterweight arcs, and the four chrome
pushrod tubes from the cam chest up to the heads.

Harley-Davidson's 2023 Road Glide (FLTRX) spec sheet: Milwaukee-Eight 114, 102 x 114.3 mm, 1868 cc,
10.5:1, a 45 deg V-twin, pushrod, four valves per cylinder, one chain-driven cam. Both rods share one
crankpin (fork and blade, drawn here as two rods side by side): the rear cylinder fires 315 deg after
the front, the front 405 deg after the rear. Estimate (not published): the rod, 7.44 in (189 mm) as
the Twin Cam's.

Layout (mesh space, mm, the bike conventions): crank axis = Z through (0, 0), "up" is -Y, the front of
the bike at +X, the crank turning forward (R_z(+delta) moves its top toward +X). The V stands upright,
each cylinder 22.5 deg off vertical: cylinder 1 the front (+X), 2 the rear. The primary drive sits on
the crank's +Z end (the bike's left), the cam chest and the exhaust on -Z (the right).
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
from meshlib import (CRANK, BLOCK, Donor, Mesh, box, cylinder, tube, rot_z, build_crank, main_shells,  # noqa: E402
                     build_block, write_engine, primary_meta)

# ---- Milwaukee-Eight 114 numbers ---------------------------------------------------------------
BORE = 102.0
STROKE = 114.3
THROW = STROKE / 2.0
ROD_L = 189.0           # estimate: the Twin Cam's 7.44 in
V_ANGLE = 45.0
REST_LOCAL1 = 30.0      # rest pose: the front cylinder is 30 deg past TDC
SQUISH = 1.0

BANK_FRONT = +V_ANGLE / 2.0   # bore axis = R_z(bank) * (0, -1): toward +X, the front
BANK_REAR = -V_ANGLE / 2.0
# the front cylinder fires first; the pin reaches the rear bore 45 deg before the front one, so the rear
# fires 315 deg after the front (and the front 405 deg after the rear)
LAG_FRONT, LAG_REAR = 0.0, 315.0

# --tuned yes: Screamin' Eagle Milwaukee-Eight 131 crate engine: 4.310 in bore (109.5 mm) on a 4.5 in
# (114.3 mm) stroke, 2147 cc; the same rods
BORE_131 = 109.5

# materials appended to the inline-4's: chrome rocker covers and pushrod tubes, black fins (both
# see-through like the block, so the pistons show)
CHROME = (0.80, 0.80, 0.82, 0.32, 0.9, 0.15, 1)
FINS = (0.07, 0.07, 0.08, 0.26, 0.2, 0.6, 1)
FINS_131 = (0.30, 0.30, 0.32, 0.26, 0.6, 0.4, 1)   # the crate engine's granite-grey barrels


def fin_ring(x_half, z0, z1, y0, y1, out):
    """one cooling fin: a flat frame `out` wide round the rectangle |x| < x_half, z0 < z < z1, from
    y0 to y1 (cylinder frame)."""
    m = Mesh()
    m.add(box((-x_half - out, y0, z0 - out), (x_half + out, y1, z0)))
    m.add(box((-x_half - out, y0, z1), (x_half + out, y1, z1 + out)))
    m.add(box((-x_half - out, y0, z0), (-x_half, y1, z1)))
    m.add(box((x_half, y0, z0), (x_half + out, y1, z1)))
    return m


def build(src, out_file, bore, fin_mat, name):
    donor = Donor(src)
    mats = list(donor.mats) + [CHROME, fin_mat]
    MAT_CHROME, MAT_FINS = len(mats) - 2, len(mats) - 1
    MAT_CRANK = 2
    f = donor.fit(bore, THROW, ROD_L)
    rod_pitch = 2.0 * f.rod_half_w + 3.0   # the two big ends side by side on the one pin

    # ---- cylinders: the front rod on the left of the pin, the rear on the right ---------------------
    pin_ang = BANK_FRONT + REST_LOCAL1     # the pin's mesh angle at rest
    layout = [(-rod_pitch / 2.0, pin_ang - BANK_FRONT, BANK_FRONT, LAG_FRONT),
              (+rod_pitch / 2.0, (pin_ang - BANK_REAR) % 360.0, BANK_REAR, LAG_REAR)]
    # the lags must fit the geometry: the rear bore lies V_ANGLE behind the front one in the crank's turn
    assert abs((LAG_REAR - LAG_FRONT - (360.0 - V_ANGLE)) % 360.0) < 1e-6
    deck_y = f.deck_y(SQUISH)
    out_cyls, out_groups = f.cylinders(layout, deck_y)

    # ---- crankshaft: one pin between two full flywheel discs ----------------------------------------
    R_MAIN = f.s * 19.2
    R_PIN = f.s * 17.0
    skirt_bdc = ROD_L - THROW - f.skirt_below
    R_FLY = skirt_bdc - 6.0                # the discs clear the piston skirts at BDC, with margin
    WEB = 26.0                             # the flywheels are thick
    crank, mains, w_lo, w_hi, z_primary = build_crank([(0.0, rod_pitch, pin_ang)], THROW, R_MAIN, R_PIN, R_FLY, WEB,
                                                      52.0, 34.0)
    half = rod_pitch
    crank.add(cylinder(0.0, 0.0, R_FLY, -half - WEB, -half, 72))   # the flywheel discs over the webs
    crank.add(cylinder(0.0, 0.0, R_FLY, half, half + WEB, 72))
    out_groups.append((CRANK, -1, MAT_CRANK, crank))
    out_groups += main_shells(mains, R_MAIN)

    # ---- block (see-through): crankcase, two barrels, heads, chrome rocker covers --------------------
    case_r = max(R_FLY, R_PIN + THROW + 30.0) + 14.0
    banks = [(BANK_FRONT, out_cyls[0][0], out_cyls[0][0]), (BANK_REAR, out_cyls[1][0], out_cyls[1][0])]
    HEAD_H, HEAD_OUT = 92.0, 26.0
    block, covers = build_block(banks, bore, deck_y, case_r, (w_lo - 55.0, w_hi + 50.0), case_r + 10.0, 12.0, HEAD_H,
                                HEAD_OUT, 14.0)
    out_groups.append((BLOCK, -1, 0, block))
    out_groups.append((BLOCK, -1, MAT_CHROME, covers))

    # ---- cooling fins round each barrel and head, and the pushrod tubes (in each bank's frame) ------
    fins, rods = Mesh(), Mesh()
    for bank, z_lo, z_hi in banks:
        fp, fn = rot_z(bank)
        z0, z1 = z_lo - bore / 2 - 12.0, z_hi + bore / 2 + 12.0
        part = Mesh()
        y = deck_y + 8.0
        while y < -case_r + 4.0:           # barrel fins, every 11 mm, deeper toward the head
            depth = 10.0 + 8.0 * (-case_r - y) / (-case_r - deck_y)
            part.add(fin_ring(bore / 2 + 9.0, z0, z1, y, y + 3.0, depth))
            y += 11.0
        y = deck_y - HEAD_H + 10.0
        while y < deck_y - 6.0:            # head fins
            part.add(fin_ring(bore / 2 + HEAD_OUT, z0 - 3.0, z1 + 3.0, y, y + 3.0, 12.0))
            y += 10.0
        fins.add(part.transformed(fp, fn))
        # two pushrod tubes per cylinder on its right (-Z) side, from the cam chest to the head
        tubes = Mesh()
        zt = z0 - 22.0
        for xo in (-14.0, 14.0):
            tubes.add(tube([(xo * 0.5, -case_r + 30.0, zt + 6.0), (xo, deck_y + 30.0, zt), (xo, deck_y - 10.0, zt)],
                           [7.5, 8.0, 8.0], 20, caps=True))
        rods.add(tubes.transformed(fp, fn))
    # the cam chest: a cover on the right of the crankcase, under the pushrods
    cam = cylinder(0.0, -case_r * 0.55, case_r * 0.55, w_lo - 75.0, w_lo - 55.0, 48)
    out_groups.append((BLOCK, -1, MAT_FINS, fins))
    out_groups.append((BLOCK, -1, MAT_CHROME, rods))
    out_groups.append((BLOCK, -1, MAT_CHROME, cam))

    # ---- report ---------------------------------------------------------------------------------
    disp = 2 * math.pi / 4 * bore ** 2 * STROKE / 1000.0
    print("%s: a 45 deg common-pin V-twin from the inline-4 parts" % name)
    print("  bore %.1f  stroke %.1f  rod %.1f  -> %.0f cc   V %.0f deg, banks %+.1f / %+.1f deg"
          % (bore, STROKE, ROD_L, disp, V_ANGLE, BANK_FRONT, BANK_REAR))
    print("  parts scaled x%.4f; rod beam %.1f -> %.1f mm (beam x%.3f, eyes rigid)" % (f.s, f.L_s, ROD_L, f.k_beam))
    print("  piston crown %.1f above pin, skirt %.1f below; deck at %.1f; flywheel R %.1f (skirt at BDC %.1f)"
          % (f.crown_above, f.skirt_below, -deck_y, R_FLY, skirt_bdc))
    print("  rods %.1f mm apart on the pin; crank z %.1f .. %.1f, primary gear at z %.1f"
          % (rod_pitch, w_lo - 48.0, w_hi + 42.0, z_primary))
    for c, what in enumerate(("front", "rear")):
        cy_ = out_cyls[c]
        print("  cyl %d %-5s  z %+6.1f  rest crank %6.1f deg from TDC  fires at %3.0f deg"
              % (c + 1, what, cy_[0], math.degrees(cy_[6]) % 360, cy_[11]))
    size = write_engine(out_file, donor.root, mats, out_cyls, out_groups, [("banked", [1.0]), primary_meta(z_primary)])
    print("wrote %s (%.1f MB, %d groups)" % (out_file, size / 1e6, len(out_groups)))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "inline4_fit", "engine.mesh")
    out_file = sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, "road_glide.mesh")
    build(src, out_file, BORE, FINS, "Harley-Davidson Milwaukee-Eight 114")
    build(src, os.path.join(os.path.dirname(out_file), "road_glide_131.mesh"), BORE_131, FINS_131,
          "Screamin' Eagle Milwaukee-Eight 131")


if __name__ == "__main__":
    main()
