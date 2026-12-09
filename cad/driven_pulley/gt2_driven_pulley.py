"""
Parametric GT2 driven pulley (100T, 6 mm belt) for the motorized cake turntable.

STATUS: toothed ring only. The attachment to the Ebco TTM3G-8 rotating ring is
NOT designed yet: it waits for real bearing measurements. Do not print this as a
final part. Use it to print a thin TEST SLICE and check belt fit.

Run:  python3 gt2_driven_pulley.py            -> full toothed ring (STL + STEP)
      python3 gt2_driven_pulley.py --test     -> 3 mm-face test slice, no flanges

GT2 2 mm reference values (published belt geometry, not invented):
  pitch                 2.000 mm
  pitch line diff (PLD) 0.254 mm  (belt pitch line sits outside pulley OD)
  belt tooth height     0.75  mm
  belt tooth tip radius 0.555 mm
Pitch diameter  PD = teeth * pitch / pi
Outside diameter OD = PD - 2 * PLD
"""
import math
import sys
from pathlib import Path

import cadquery as cq

# ---------------- confirmed design choices (from handover) ----------------
TEETH = 100
PITCH = 2.0
BELT_WIDTH = 6.0

# ---------------- GT2 reference geometry ----------------
PLD = 0.254
GROOVE_DEPTH = 0.76          # belt tooth 0.75 + small root clearance
GROOVE_TIP_R = 0.555         # radius at groove bottom
GROOVE_MOUTH_W = 1.38        # groove width at OD before tolerance (leaves ~0.4 mm land for FDM)

# ---------------- printer compensation (tune with the test slice) ----------
GROOVE_TOL = 0.10            # widens groove radius/mouth per side; raise if belt binds

# ---------------- body proportions (design choices, editable) -------------
TOOTH_FACE = 8.0             # toothed width: 6 mm belt + 1 mm each side
FLANGE_T = 1.5               # flange thickness
FLANGE_H = 2.0               # flange height above OD (radial)
RING_WALL = 6.0              # radial wall under the teeth
# Inner diameter is a placeholder until bearing/hub geometry is known.
INNER_D = None               # None -> OD - 2*(GROOVE_DEPTH + RING_WALL)

PD = TEETH * PITCH / math.pi
OD = PD - 2 * PLD


def groove_profile():
    """One tooth groove as a 2D solid in XY, centred on +X axis at radius OD/2."""
    r_out = OD / 2
    r_tip_c = r_out - GROOVE_DEPTH + GROOVE_TIP_R   # centre of tip circle
    tip_r = GROOVE_TIP_R + GROOVE_TOL
    mouth_half = GROOVE_MOUTH_W / 2 + GROOVE_TOL
    # trapezoid from the tip circle centre outwards past OD
    trap = (
        cq.Workplane("XY")
        .polyline([
            (r_tip_c, -tip_r),
            (r_out, -mouth_half),
            (r_out + 1.0, -mouth_half - 0.3),
            (r_out + 1.0, mouth_half + 0.3),
            (r_out, mouth_half),
            (r_tip_c, tip_r),
        ]).close()
    )
    circ = cq.Workplane("XY").center(r_tip_c, 0).circle(tip_r)
    return trap, circ


def build(test=False):
    face = 3.0 if test else TOOTH_FACE
    inner_d = INNER_D if INNER_D else OD - 2 * (GROOVE_DEPTH + RING_WALL)

    body = cq.Workplane("XY").circle(OD / 2).circle(inner_d / 2).extrude(face)

    trap, circ = groove_profile()
    groove = trap.extrude(face).union(circ.extrude(face))
    cutters = None
    for i in range(TEETH):
        g = groove.rotate((0, 0, 0), (0, 0, 1), i * 360.0 / TEETH)
        cutters = g if cutters is None else cutters.union(g, clean=False)
    body = body.cut(cutters)

    if not test:
        ri, ro, rf = inner_d / 2, OD / 2, OD / 2 + FLANGE_H
        bottom = cq.Workplane("XY").circle(rf).circle(ri).extrude(FLANGE_T)
        # Top flange has a 45 deg underside so it prints without supports
        # when the pulley is printed flat (axis vertical).
        z0 = FLANGE_T + face
        top = (cq.Workplane("XZ")
               .polyline([(ri, z0), (ro - 0.9, z0), (rf, z0 + FLANGE_H + 0.9),
                          (rf, z0 + FLANGE_H + 0.9 + FLANGE_T), (ri, z0 + FLANGE_H + 0.9 + FLANGE_T)])
               .close().revolve(360, (0, 0, 0), (0, 1, 0)))
        body = body.translate((0, 0, FLANGE_T)).union(bottom).union(top)
    return body, inner_d


if __name__ == "__main__":
    test = "--test" in sys.argv
    part, inner_d = build(test)
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    name = "gt2_100T_test_slice" if test else "gt2_100T_ring_DRAFT"
    cq.exporters.export(part, str(out / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(part, str(out / f"{name}.step"))
    print(f"PD={PD:.3f} mm  OD={OD:.3f} mm  inner_d={inner_d:.2f} mm  -> {out/name}.*")
