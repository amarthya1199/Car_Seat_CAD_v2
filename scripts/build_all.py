"""Builds every part of the car seat in global coordinates and exports STEP/IGES.

python build_all.py OUT_DIR
Writes OUT_DIR/design (full detail: trim seams, recliner lever, head restraint) and
OUT_DIR/fe_ready (seams and lever removed; same geometry otherwise).
"""
import os
import sys
import cadquery as cq
import car_seat as c

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_seat as spring_mod   # spring from the earlier verified Fig 2.1 model

FOAM = cq.Color(0.33, 0.42, 0.62)
FOAM_B = cq.Color(0.36, 0.45, 0.66)
STEEL = cq.Color(0.62, 0.64, 0.67)
DARK = cq.Color(0.18, 0.18, 0.2)
RUBBER = cq.Color(0.12, 0.12, 0.12)


def S(wp):
    return wp.val() if isinstance(wp, cq.Workplane) else wp


def build(seams=True, lever=True):
    """Returns (structure_parts, cushion_fn) where cushion_fn(t, composite) gives cushion parts."""
    back_foam_l = c.backrest_local(seams=seams)
    back_foam = c.to_back(back_foam_l)
    shell = c.to_back(c.back_shell_local())
    bplates = [c.to_back(p) for p in c.back_side_plates_local()]
    pan = c.to_cush(c.cushion_pan_local())
    cmembers = [c.to_cush(p) for p in c.cushion_side_members_local()]
    # backrest side plates give way to the cushion side members (they meet at the recliner)
    bplates = [bp.cut(cm) for bp, cm in zip(bplates, cmembers)]
    sleeves = [c.to_back(s) for s in c.sleeve_solids_local()]
    posts = [c.to_back(p) for p in c.post_solids_local()]
    headrest = c.to_back(c.headrest_local())
    recl = c.recliners_global()
    tracks = c.tracks_global(pan)

    parts = [("backrest_foam", back_foam, FOAM_B, "foam"),
             ("backrest_shell_steel", shell, STEEL, "steel"),
             ("backrest_side_plate_L_steel", bplates[0], STEEL, "steel"),
             ("backrest_side_plate_R_steel", bplates[1], STEEL, "steel"),
             ("cushion_pan_steel", pan, STEEL, "steel"),
             ("cushion_side_member_L_steel", cmembers[0], STEEL, "steel"),
             ("cushion_side_member_R_steel", cmembers[1], STEEL, "steel"),
             ("recliner_L_steel", recl[0], DARK, "steel"),
             ("recliner_R_steel", recl[1], DARK, "steel"),
             ("headrest_guide_sleeve_L_steel", sleeves[0], DARK, "steel"),
             ("headrest_guide_sleeve_R_steel", sleeves[1], DARK, "steel"),
             ("headrest_post_L_steel", posts[0], STEEL, "steel"),
             ("headrest_post_R_steel", posts[1], STEEL, "steel"),
             ("headrest_foam", headrest, FOAM_B, "foam")]
    for side, d in tracks.items():
        tag = "L" if side == "inboard" else "R"
        parts += [(f"track_foot_{tag}_steel", d["feet"], DARK, "steel"),
                  (f"track_lower_rail_{tag}_steel", d["lower_rail"], STEEL, "steel"),
                  (f"track_upper_rail_{tag}_steel", d["upper_rail"], STEEL, "steel"),
                  (f"track_risers_{tag}_steel", d["risers"], DARK, "steel")]
    if lever:
        parts.append(("recliner_lever_R", c.recliner_lever_global(), DARK, "plastic"))

    def cushion(t, composite=False):
        foam = c.to_cush(c.cushion_local(t, seams=seams))
        out = []
        if composite:
            spring = spring_mod.make_spring().val()
            springs = []
            for (x, v, w) in c.spring_positions_local(t):
                p = c.cush_pt(x, v, w)
                springs.append(spring.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), c.CUSH_ANGLE)
                               .translate(p))
            foam = foam.cut(cq.Workplane("XY").add(cq.Compound.makeCompound(springs)))
            out.append((f"cushion_foam_composite_{int(t)}mm", foam, FOAM, "foam"))
            out += [(f"spring_{i + 1}_rubber", s, RUBBER, "rubber") for i, s in enumerate(springs)]
        else:
            out.append((f"cushion_foam_{int(t)}mm", foam, FOAM, "foam"))
        return out

    return parts, cushion


def export_iges(shape, path):
    from OCP.IGESControl import IGESControl_Writer
    from OCP.Interface import Interface_Static
    Interface_Static.SetCVal_s("write.iges.unit", "MM")
    Interface_Static.SetIVal_s("write.iges.brep.mode", 1)
    w = IGESControl_Writer("MM", 1)
    w.AddShape(shape.wrapped)
    w.ComputeModel()
    assert w.Write(path), path


def export_set(out_dir, seams, lever):
    parts, cushion = build(seams=seams, lever=lever)
    for sub in ("step/parts", "iges/parts"):
        os.makedirs(os.path.join(out_dir, sub), exist_ok=True)

    def write_part(name, shp):
        s = S(shp)
        cq.exporters.export(s, os.path.join(out_dir, "step", "parts", name + ".step"))
        export_iges(s, os.path.join(out_dir, "iges", "parts", name + ".igs"))
        return s

    struct = [(n, write_part(n, s), col, m) for n, s, col, m in parts]
    configs = [(f"seat_fullfoam_{int(t)}mm", cushion(t)) for t in (75.0, 85.0, 100.0)]
    configs.append(("seat_composite_100mm", cushion(100.0, composite=True)))
    for cname, cparts in configs:
        items = []
        for n, s, col, m in cparts:
            if n.startswith("spring_"):
                items.append((n, S(s), col, m))
            else:
                items.append((n, write_part(n, s), col, m))
        if cname.startswith("seat_composite"):
            write_part("springs_6x_positioned", cq.Compound.makeCompound([S(s) for n, s, _, _ in cparts
                                                                        if n.startswith("spring_")]))
        items += struct
        a = cq.Assembly(name=cname)
        for n, s, col, m in items:
            a.add(s, name=n, color=col)
        a.export(os.path.join(out_dir, "step", cname + ".step"))
        export_iges(cq.Compound.makeCompound([s for _, s, _, _ in items]),
                    os.path.join(out_dir, "iges", cname + ".igs"))
    return struct, configs


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "out"
    export_set(os.path.join(out, "design"), seams=True, lever=True)
    export_set(os.path.join(out, "fe_ready"), seams=False, lever=False)
    print("done")
