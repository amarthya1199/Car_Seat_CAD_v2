"""
FE subassemblies for Ansys Student (128K node/element limit).

python fe_models.py OUT_DIR      -> OUT_DIR/fe_models/*.step

Models (cushion-only, half-symmetry about the seat centreline X = 0, outboard half kept):
  cushion_half_fullfoam_75mm / 85mm / 100mm : foam + seat pan + rigid occupant indenter
  cushion_half_composite_100mm              : the same + 3 rubber springs (x = +100 column),
                                              FE-simplified springs (solid end discs)
  material_check_cube_50mm                  : 50 mm foam cube + 2 rigid platens (material check)

The indenter is a rigid buttock-thigh form (generic, not a standardised manikin): its lowest
point sits on the free cushion surface under the ischial region, so it just touches every
cushion thickness. Apply the occupant load / point mass to it through a remote point.
"""
import math
import os
import sys
import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car_seat as c
import build_seat as spring_mod

# ---------------------------------------------------------------- indenter (cushion local frame)
IND_HW = 170.0            # half-width (seated hip breadth ~340-380 mm)
IND_V0, IND_V1 = -95.0, 260.0   # rear / front extent along the thigh line (relative to H-point)
IND_V_LOW = -10.0         # lowest point (ischial region), just ahead of the H-point projection
IND_RISE_FRONT = 45.0     # thigh underside rises this much towards the knees
IND_H = 140.0             # body height above the contact surface (rigid; only the underside matters)
IND_GAP = 0.5             # initial gap above the free cushion surface (close with 'adjust to touch')


def _ind_profile_depth(v):
    """Height of the indenter underside above its lowest point, along the thigh line."""
    if v <= IND_V_LOW:
        u = (IND_V_LOW - v) / (IND_V_LOW - IND_V0)
        return 40.0 * u ** 2.2           # buttock curves up at the back
    u = (v - IND_V_LOW) / (IND_V1 - IND_V_LOW)
    return IND_RISE_FRONT * u ** 1.6


def indenter_local(t):
    """Rigid buttock-thigh form resting on a cushion of thickness t (local x, v, w)."""
    wires = []
    vs = [IND_V0 + i * (IND_V1 - IND_V0) / 14 for i in range(15)]
    for v in vs:
        base = t + IND_GAP + _ind_profile_depth(v)
        hw = IND_HW * (0.82 + 0.18 * math.sin(math.pi * (v - IND_V0) / (IND_V1 - IND_V0)))
        # cross-section: rounded underside (two thigh/buttock lobes merged), flat top
        pts = [(hw, base + IND_H)]
        n = 9
        for i in range(n + 1):
            a = hw * (1 - 2 * i / n)
            # lobes: lowest at |x| ~ 0.45 hw, slight central groove, sides curve up
            r = abs(a) / hw
            z = base + 6.0 * math.exp(-(r / 0.18) ** 2) + 55.0 * max(0.0, r - 0.55) ** 2 / 0.2025
            pts.append((a, z))
        pts.append((-hw, base + IND_H))
        e = [cq.Edge.makeSpline([cq.Vector(x, v, z) for x, z in pts[1:-1]]),
             cq.Edge.makeLine(cq.Vector(-hw, v, pts[-2][1]), cq.Vector(-hw, v, base + IND_H)),
             cq.Edge.makeLine(cq.Vector(-hw, v, base + IND_H), cq.Vector(hw, v, base + IND_H)),
             cq.Edge.makeLine(cq.Vector(hw, v, base + IND_H), cq.Vector(hw, v, pts[1][1]))]
        wires.append(cq.Wire.assembleEdges(e))
    ind = cq.Solid.makeLoft(wires, False)
    dz = (t + IND_GAP) - ind.BoundingBox().zmin          # spline undershoot correction
    return cq.Workplane("XY").add(ind.translate(cq.Vector(0, 0, dz)))


def indenter_lowest_point(t):
    return c.cush_pt(0.0, IND_V_LOW, t)


# ---------------------------------------------------------------- half models
def _half(wp_or_shape):
    """Keep the +X half: split at the symmetry plane X = 0."""
    s = wp_or_shape.val() if isinstance(wp_or_shape, cq.Workplane) else wp_or_shape
    halves = cq.Workplane("YZ").add(s).split(keepTop=True).vals()
    sols = [so for h in halves for so in h.Solids() if so.Center().x > 0]
    return cq.Workplane("XY").add(sols[0] if len(sols) == 1 else cq.Compound.makeCompound(sols))


def half_cushion_local(t):
    """Outboard half of the cushion foam (x >= 0) lofted directly, flat face on X = 0."""
    wires = []
    for v in c.CUSHION_STATIONS:
        hw, cr = c.cushion_hw(v), c.cushion_crest(v)
        top = t - c.cushion_drop(v) * (t / c.T_REF)
        ins = min(c.INSERT_HW, hw - 50)
        ww = hw - ins
        right = [(hw, 0.0), (hw + 0.5, 0.42 * top), (hw - 0.06 * ww, top + 0.6 * cr),
                 (hw - 0.28 * ww, top + cr), (hw - 0.55 * ww, top + 0.82 * cr),
                 (hw - 0.82 * ww, top + 0.3 * cr), (ins, top)]
        P = lambda x, z: cq.Vector(x, v, z)
        e = [cq.Edge.makeLine(P(0, 0), P(hw, 0)),
             cq.Edge.makeSpline([P(x, z) for x, z in right]),
             cq.Edge.makeLine(P(ins, top), P(0, top)),
             cq.Edge.makeLine(P(0, top), P(0, 0))]
        wires.append(cq.Wire.assembleEdges(e))
    return cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))


def half_pan_local():
    base = half_cushion_local(c.T_REF).faces("<Z").val()
    plate = cq.Workplane("XY").add(cq.Solid.extrudeLinear(base, cq.Vector(0, 0, -c.SHEET)))
    flange = (cq.Workplane("XY").box(c.SHEET, 225.0 - (c.V_REAR + 10), 40, centered=(False, False, False))
              .translate((270.0, c.V_REAR + 10, -c.SHEET - 40)))
    return plate.union(flange)


def half_model(t, composite=False):
    foam = c.to_cush(half_cushion_local(t))
    pan = c.to_cush(half_pan_local())
    ind = _half(c.to_cush(indenter_local(t)))
    parts = []
    if composite:
        spring = spring_mod.make_spring_fe().val()
        springs = []
        for (x, v, w) in c.spring_positions_local(t):
            if x > 0:
                springs.append(spring.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), c.CUSH_ANGLE)
                               .translate(c.cush_pt(x, v, w)))
        foam = foam.cut(cq.Workplane("XY").add(cq.Compound.makeCompound(springs)), clean=False)
        parts += [(f"spring_{i + 1}_rubber", cq.Workplane("XY").add(s)) for i, s in enumerate(springs)]
        name = f"cushion_foam_composite_{int(t)}mm_half"
    else:
        name = f"cushion_foam_{int(t)}mm_half"
    return [(name, foam), ("cushion_pan_steel_half", pan),
            ("occupant_indenter_rigid_half", ind)] + parts


def material_cube():
    """50 mm cube between two rigid 80 x 80 x 5 mm platens (uniaxial compression check)."""
    cube = cq.Workplane("XY").box(50, 50, 50, centered=(True, True, False))
    bottom = cq.Workplane("XY").box(80, 80, 5, centered=(True, True, False)).translate((0, 0, -5))
    top = cq.Workplane("XY").box(80, 80, 5, centered=(True, True, False)).translate((0, 0, 50))
    return [("foam_cube_50mm", cube), ("platen_bottom_rigid", bottom), ("platen_top_rigid", top)]


COLORS = {"foam": cq.Color(0.33, 0.42, 0.62), "steel": cq.Color(0.62, 0.64, 0.67),
          "rubber": cq.Color(0.12, 0.12, 0.12), "rigid": cq.Color(0.80, 0.55, 0.25)}


def _color(n):
    if "spring" in n:
        return COLORS["rubber"]
    if "steel" in n:
        return COLORS["steel"]
    if "rigid" in n:
        return COLORS["rigid"]
    return COLORS["foam"]


def export(out_dir):
    d = os.path.join(out_dir, "fe_models")
    os.makedirs(d, exist_ok=True)
    models = {f"cushion_half_fullfoam_{int(t)}mm": half_model(t) for t in (75.0, 85.0, 100.0)}
    models["cushion_half_composite_100mm"] = half_model(100.0, composite=True)
    models["material_check_cube_50mm"] = material_cube()
    for mname, parts in models.items():
        a = cq.Assembly(name=mname)
        for n, wp in parts:
            a.add(wp.val() if isinstance(wp, cq.Workplane) else wp, name=n, color=_color(n))
        a.export(os.path.join(d, mname + ".step"))
    return models


if __name__ == "__main__":
    export(sys.argv[1] if len(sys.argv) > 1 else "out")
    print("done")


def export_full_width_indenters(out_dir, seat_dir=None):
    """Full-width occupant indenters (one per cushion thickness) for the full-seat models in
    fe_ready/. Optionally checks each against the seat bodies for interference."""
    d = os.path.join(out_dir, "fe_models")
    os.makedirs(d, exist_ok=True)
    report = []
    for t in (75.0, 85.0, 100.0):
        ind = c.to_cush(indenter_local(t)).val()
        cq.exporters.export(ind, os.path.join(d, f"occupant_indenter_fullwidth_{int(t)}mm.step"))
        if seat_dir:
            from OCP.BRepExtrema import BRepExtrema_DistShapeShape
            seat = cq.importers.importStep(os.path.join(seat_dir, f"seat_fullfoam_{int(t)}mm.step")).val()
            worst = min((BRepExtrema_DistShapeShape(ind.wrapped, s.wrapped).Value(), i)
                        for i, s in enumerate(seat.Solids()))
            overlap = sum(ind.intersect(s).Volume() for s in seat.Solids())
            report.append((t, round(worst[0], 3), round(overlap, 1)))
    return report
