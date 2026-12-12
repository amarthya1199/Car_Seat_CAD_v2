"""
Occupant and backrest additions to the half-symmetry FE models (Ansys Student, 128K nodes).

python occupant_models.py OUT_DIR    -> OUT_DIR/fe_models/*.step

Adds three things to fe_models.py:
  1. Soft-tissue occupant: rigid core (pelvis/femur stand-in) with two ischial-tuberosity (IT)
     prominences, wrapped in a hyperelastic soft-tissue layer. Outer skin = the rigid indenter shape,
     so the rigid and soft-tissue cases load the cushion over the same footprint.
       - IT spacing 120 mm (seated men 111-123 mm, Chen 2021, Sci Rep 11:19676).
       - Unloaded tissue under the IT 40 mm (39-41 mm preload thickness in the PIPER-based seated
         HBM, Wang et al. 2023 / PMC10267746, Table 4); 55 mm elsewhere under the core.
  2. Half backrest foam (same loft rules as the full seat, without seams/sleeves) whose back face
     is held fixed (rigid back shell), plus a rigid torso indenter 0.5 mm in front of it that touches
     first at the lumbar region.
  3. Virtual ISO 2439 indentation test piece (quarter symmetry): 380 x 380 x 50 mm piece, 200 mm flat
     indentor -> F25, F40, F65 and the compressive deflection coefficient Sf = F65/F25.
The lumped biodynamic occupant needs no geometry (point masses + spring/damper in Mechanical).
"""
import math, os, sys
import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car_seat as c
import fe_models as fe

# ------------------------------------------------------------------ soft-tissue occupant
IT_X = 60.0            # half of 120 mm IT spacing
IT_V = fe.IND_V_LOW    # IT region = lowest point of the buttock form
T_TISSUE = 55.0        # general soft-tissue depth under the core (vertical, cushion frame)
T_IT = 40.0            # unloaded tissue under each IT
IT_R = (24.0, 34.0, 26.0)   # IT prominence semi-axes: lateral, longitudinal, vertical (mm)


def _underside_w(t, x, v, ind):
    """w of the indenter underside at (x, v): first hit of a vertical ray from below."""
    bb = ind.BoundingBox()
    line = cq.Edge.makeLine(cq.Vector(x, v, bb.zmin - 50), cq.Vector(x, v, bb.zmax + 50))
    pts = ind.intersect(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makeCircle(0.3, cq.Vector(x, v, bb.zmin - 50), cq.Vector(0, 0, 1))), cq.Vector(0, 0, bb.zmax - bb.zmin + 100)))
    return pts.BoundingBox().zmin


def soft_tissue_occupant_local(t):
    outer = fe.indenter_local(t).val()
    core = outer.translate(cq.Vector(0, 0, T_TISSUE)).intersect(outer)
    bumps = []
    for sx in (-1, 1):
        w_skin = _underside_w(t, sx * IT_X, IT_V, outer)
        ctr = cq.Vector(sx * IT_X, IT_V, w_skin + T_IT + IT_R[2])
        e = cq.Solid.makeSphere(1.0, angleDegrees1=-90, angleDegrees2=90)
        from OCP.gp import gp_GTrsf, gp_Mat, gp_XYZ
        from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
        g = gp_GTrsf(); g.SetVectorialPart(gp_Mat(IT_R[0], 0, 0, 0, IT_R[1], 0, 0, 0, IT_R[2]))
        g.SetTranslationPart(gp_XYZ(ctr.x, ctr.y, ctr.z))
        bumps.append(cq.Shape.cast(BRepBuilderAPI_GTransform(e.wrapped, g, True).Shape()))
    for b in bumps:
        core = core.fuse(b)
    core = core.clean()
    tissue = outer.cut(core)
    return core, tissue


def soft_tissue_half(t):
    core, tissue = soft_tissue_occupant_local(t)
    core_g = fe._half(c.to_cush(cq.Workplane("XY").add(core)))
    tis_g = fe._half(c.to_cush(cq.Workplane("XY").add(tissue)))
    return core_g, tis_g


# ------------------------------------------------------------------ backrest (half) + torso indenter
TORSO_S0, TORSO_S1 = 60.0, 470.0      # torso contact extent along the backrest (s, relative to H level)
TORSO_HW = 165.0                      # half breadth of the back contact (chest breadth ~330 mm)
TORSO_T = 150.0                       # rigid body depth in front of the contact surface
TORSO_LUMBAR_FRAC = 0.5               # the back follows the backrest profile with half the lumbar bulge,
TORSO_GAP = 0.6                       # so it touches first at the lumbar apex (gap elsewhere <= ~10 mm)


def half_backrest_local():
    wires = []
    for s in c.BACK_STATIONS:
        hw, top = c.back_hw(s), c._insert_depth(s)
        cr = max(c.back_crest(s) - top, 0.0)
        ins = min(c.B_INSERT_HW, hw - 45)
        ww = hw - ins
        right = [(hw, 0.0), (hw + 0.5, 0.5 * top), (hw - 0.06 * ww, top + 0.6 * cr),
                 (hw - 0.28 * ww, top + cr), (hw - 0.55 * ww, top + 0.82 * cr),
                 (hw - 0.82 * ww, top + 0.3 * cr), (ins, top)]
        P = lambda a, b, s=s: cq.Vector(a, b, s)
        e = [cq.Edge.makeLine(P(0, 0), P(hw, 0)),
             cq.Edge.makeSpline([P(a, b) for a, b in right]),
             cq.Edge.makeLine(P(ins, top), P(0, top)),
             cq.Edge.makeLine(P(0, top), P(0, 0))]
        wires.append(cq.Wire.assembleEdges(e))
    return cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))


def _torso_base(s):
    """Back profile (local n): backrest insert surface with a shallower lumbar curve, clearing the
    foam by TORSO_GAP at the lumbar apex."""
    return (c._insert_depth(s) - (1.0 - TORSO_LUMBAR_FRAC) * c._lumbar(s)
            + (1.0 - TORSO_LUMBAR_FRAC) * c.LUMBAR_P + TORSO_GAP)


def torso_indenter_local():
    wires = []
    ss = [TORSO_S0 + i * (TORSO_S1 - TORSO_S0) / 16 for i in range(17)]
    for s in ss:
        base = _torso_base(s)
        hw = TORSO_HW * (0.88 + 0.12 * math.sin(math.pi * (s - TORSO_S0) / (TORSO_S1 - TORSO_S0)))
        pts = []
        for i in range(19):
            a = hw * (1 - 2 * i / 18)
            r = abs(a) / hw
            pts.append((a, base + 45.0 * max(0.0, r - 0.5) ** 2 / 0.25))
        e = [cq.Edge.makeSpline([cq.Vector(a, b, s) for a, b in pts]),
             cq.Edge.makeLine(cq.Vector(-hw, pts[-1][1], s), cq.Vector(-hw, base + TORSO_T, s)),
             cq.Edge.makeLine(cq.Vector(-hw, base + TORSO_T, s), cq.Vector(hw, base + TORSO_T, s)),
             cq.Edge.makeLine(cq.Vector(hw, base + TORSO_T, s), cq.Vector(hw, pts[0][1], s))]
        wires.append(cq.Wire.assembleEdges(e))
    return cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))


# ------------------------------------------------------------------ ISO 2439 test piece (quarter)
ISO_PIECE = 380.0     # ISO 2439:2008 6.1: square test piece 380 (+20/0) mm, thickness 50 +/- 2 mm
ISO_T = 50.0
ISO_IND_D = 200.0     # ISO 2439:2008 5.3: flat circular indentor, diameter 200 (+3/0) mm
ISO_IND_R_EDGE = 1.0  # edge radius 1.0 (+0.5/0) mm


def iso2439_quarter(t=ISO_T):
    piece = cq.Workplane("XY").box(ISO_PIECE / 2, ISO_PIECE / 2, t, centered=False)
    ind = (cq.Workplane("XY").circle(ISO_IND_D / 2).extrude(10.0).edges("<Z").fillet(ISO_IND_R_EDGE)
           .translate((0, 0, t + 0.5))
           .intersect(cq.Workplane("XY").box(ISO_IND_D, ISO_IND_D, 30, centered=(False, False, False))
                      .translate((0, 0, t))))
    return [("iso2439_foam_piece_quarter", piece), ("iso2439_indenter_rigid_quarter", ind)]


# ------------------------------------------------------------------ assemblies
def models():
    out = {}
    for t in (75.0, 85.0, 100.0):
        base = fe.half_model(t)                      # foam, pan, rigid indenter
        core, tis = soft_tissue_half(t)
        out[f"cushion_half_fullfoam_{int(t)}mm_softtissue"] = base[:2] + [
            ("occupant_core_rigid_half", core), ("occupant_soft_tissue_half", tis)]
    back = c.to_back(half_backrest_local())     # already a half body (flat X = 0 face)
    torso = fe._half(c.to_back(torso_indenter_local()))
    for t in (75.0, 85.0, 100.0):
        base = fe.half_model(t)            # [foam, pan, pelvis indenter]
        occ = base[2][1].union(torso)      # one rigid occupant: buttock-thigh form + back
        out[f"seat_half_fullfoam_{int(t)}mm_backrest"] = base[:2] + [
            ("backrest_foam_half", back), ("occupant_rigid_half", occ)]
        core, tis = soft_tissue_half(t)
        occ_st = core.union(torso.cut(tis))
        out[f"seat_half_fullfoam_{int(t)}mm_backrest_softtissue"] = base[:2] + [
            ("backrest_foam_half", back), ("occupant_core_rigid_half", occ_st),
            ("occupant_soft_tissue_half", tis)]
    comp = fe.half_model(100.0, composite=True)
    occ = comp[2][1].union(torso)
    out["seat_half_composite_100mm_backrest"] = comp[:2] + [
        ("backrest_foam_half", back), ("occupant_rigid_half", occ)] + comp[3:]
    out["iso2439_test_quarter_50mm"] = iso2439_quarter()
    return out


def export(out_dir):
    d = os.path.join(out_dir, "fe_models")
    os.makedirs(d, exist_ok=True)
    ms = models()
    for name, parts in ms.items():
        a = cq.Assembly(name=name)
        for n, wp in parts:
            a.add(wp.val() if isinstance(wp, cq.Workplane) else wp, name=n,
                  color=cq.Color(0.85, 0.6, 0.5) if "tissue" in n else fe._color(n))
        a.export(os.path.join(d, name + ".step"))
    return ms


if __name__ == "__main__":
    export(sys.argv[1] if len(sys.argv) > 1 else "out")
    print("done")
