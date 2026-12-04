"""
Parametric reconstruction of the generic automotive seat used in
"Effect of cushion properties in seating comfort ... finite element investigation".

Units: mm. Global axes: X = seat width (left-right), Y = fore-aft (+Y = front),
Z = vertical (up). Floor at Z = 0.

Dimensions taken from the source document are marked [DOC].
Everything else is an assumed value for a generic seat and is marked [ASSUMED];
change the parameters below and re-run to regenerate all files.

Run:  python build_seat.py  -> writes ./out/step and ./out/iges
"""
import math
import os
import sys

import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"

# ---------------------------------------------------------------- parameters
# Spring (Fig 2.1 of the document)
SP_H_TOTAL = 78.0      # [DOC] overall height
SP_H_INNER = 70.0      # [DOC] clear height between end plates
SP_W = 80.0            # [DOC] body width (outer faces of legs / plate diameter)
SP_W_TABS = 110.0      # [DOC] width across mid-height tabs
SP_T = 4.0             # [DOC] strip / tab thickness
SP_STRIP_W = 15.0      # [DOC] strip width (15 mm band in the section view)
SP_ANGLE = 70.0        # [DOC] flank angle, degrees from horizontal
SP_PLATE_T = (SP_H_TOTAL - SP_H_INNER) / 2   # = 4, derived
SP_STRAIGHT = 17.0     # [ASSUMED] straight vertical length of each leg below a plate
SP_RING_W = 10.0       # [ASSUMED] end-plate rim width
SP_HUB_R = 12.0        # [ASSUMED] end-plate hub radius
SP_HOLE_R = 5.0        # [ASSUMED] hub hole radius
SP_SPOKE_W = 10.0      # [ASSUMED] spoke width

# Cushion
CUSH_THICKNESSES = (75.0, 85.0, 100.0)   # [DOC]
# Footprint sized so the 100 mm cushion matches the cushion weights given in the
# document (1.4291 kg at 60 kg/m3, 0.952 kg at 40 kg/m3 -> ~23.8 L of foam).
# 500 x 480 gives 23.73 L -> 1.424 kg / 0.949 kg (within 0.4 %).
CUSH_W = 500.0         # [DOC-derived] width (X)
CUSH_D = 480.0         # [DOC-derived] depth (Y)
CUSH_CORNER_R = 50.0   # [ASSUMED] plan-view corner radius
CUSH_TOP_FILLET = 12.0 # [ASSUMED] top edge fillet
N_SPRINGS = 6          # [DOC]
SPRING_X = (-100.0, 100.0)          # [ASSUMED] 2 columns
SPRING_Y = (-130.0, 0.0, 130.0)     # [ASSUMED] 3 rows

# Steel structure
PAN_T = 3.0            # [ASSUMED] pan sheet thickness
PAN_LIP_H = 25.0       # [ASSUMED] pan lip height above pan floor
PAN_GAP = 2.0          # [ASSUMED] clearance between cushion side and pan lip
STAND_W, STAND_D, STAND_H = 220.0, 260.0, 180.0   # [ASSUMED] box tube outside dims
STAND_WALL = 4.0       # [ASSUMED]
BASEPLATE = (300.0, 340.0, 6.0)   # [ASSUMED] floor mounting plate W, D, T
TOPPLATE = (260.0, 300.0, 6.0)    # [ASSUMED] plate under the pan W, D, T

# Backrest
BR_H = 640.0           # [ASSUMED] backrest height
BR_RECLINE = 15.0      # [ASSUMED] recline from vertical, degrees (105 deg seat-back angle)
BR_FOAM_T = 70.0       # [ASSUMED] backrest foam thickness at centre
BR_BOLSTER_W = 50.0    # [ASSUMED] side bolster width
BR_BOLSTER_T = 110.0   # [ASSUMED] bolster thickness
BR_BOLSTER_Z0 = 140.0  # [ASSUMED] bolsters start this far above backrest bottom
BR_FRAME_T = 4.0       # [ASSUMED] backrest frame sheet
BR_FLANGE_D = 30.0     # [ASSUMED] frame side flange depth
BRACKET_T = 6.0        # [ASSUMED] pivot bracket plate

# ---------------------------------------------------------------- derived Z levels
Z_BASE_TOP = BASEPLATE[2]
Z_TUBE_TOP = Z_BASE_TOP + STAND_H
Z_TOPPLATE_TOP = Z_TUBE_TOP + TOPPLATE[2]
Z_PAN_FLOOR_TOP = Z_TOPPLATE_TOP + PAN_T          # cushion sits here
PAN_OUT_W = CUSH_W + 2 * (PAN_GAP + PAN_T)         # 490
PAN_OUT_D = CUSH_D + 2 * (PAN_GAP + PAN_T)         # 470
X_SIDE = PAN_OUT_W / 2                             # outer face of pan lip / frame flange


# ---------------------------------------------------------------- helpers
def _bar_xz(p, q, t, w):
    """Straight strip of thickness t between centreline points p,q in the XZ plane,
    extruded symmetrically w in Y."""
    (x1, z1), (x2, z2) = p, q
    dx, dz = x2 - x1, z2 - z1
    L = math.hypot(dx, dz)
    nx, nz = -dz / L * t / 2, dx / L * t / 2
    pts = [(x1 + nx, z1 + nz), (x2 + nx, z2 + nz), (x2 - nx, z2 - nz), (x1 - nx, z1 - nz)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(w / 2, both=True)


def _pin_xz(p, r, w):
    return (cq.Workplane("XZ").center(p[0], p[1]).circle(r).extrude(w / 2, both=True))


def spring_leg():
    """One leg (+X side) of the re-entrant spring, centred on the spring origin."""
    t, w = SP_T, SP_STRIP_W
    xc = SP_W / 2 - t / 2                       # leg centreline x (outer face at SP_W/2)
    z_top = SP_H_INNER / 2                      # underside of top plate
    z_kink = z_top - SP_STRAIGHT
    z_waist = t / 2                             # top face of the mid-height tab
    x_waist = xc - (z_kink - z_waist) / math.tan(math.radians(SP_ANGLE))
    x_tab_in = x_waist - t / 2
    x_tab_out = SP_W_TABS / 2

    leg = _bar_xz((xc, z_top + 1.0), (xc, z_kink), t, w)            # +1 mm embeds in plate
    leg = leg.union(_bar_xz((xc, z_kink), (x_waist, z_waist), t, w))
    leg = leg.union(_pin_xz((xc, z_kink), t / 2, w))
    leg = leg.union(_pin_xz((x_waist, z_waist), t / 2, w))
    # mirror the upper half to the lower half
    upper = leg
    lower = upper.mirror("XY")
    tab = cq.Workplane("XY").box(x_tab_out - x_tab_in, w, t).translate(
        ((x_tab_in + x_tab_out) / 2, 0, 0))
    return upper.union(lower).union(tab)


def spring_plate(z_bottom):
    """Wheel-shaped end plate (rim, 4 spokes, hub with hole)."""
    R, T = SP_W / 2, SP_PLATE_T
    rim = cq.Workplane("XY").circle(R).circle(R - SP_RING_W).extrude(T)
    hub = cq.Workplane("XY").circle(SP_HUB_R).circle(SP_HOLE_R).extrude(T)
    spoke_len = R - SP_RING_W / 2 - SP_HUB_R / 2
    plate = rim.union(hub)
    for ang in (0, 90):
        s = (cq.Workplane("XY").box(2 * (R - SP_RING_W / 2), SP_SPOKE_W, T, centered=(True, True, False))
             .cut(cq.Workplane("XY").circle(SP_HOLE_R).extrude(T))
             .rotate((0, 0, 0), (0, 0, 1), ang))
        plate = plate.union(s)
    return plate.translate((0, 0, z_bottom))


def make_spring():
    """Complete spring, origin at its geometric centre, axis = Z."""
    top = spring_plate(SP_H_INNER / 2)
    bot = spring_plate(-SP_H_INNER / 2 - SP_PLATE_T)
    leg = spring_leg()
    s = top.union(bot)
    for ang in (0, 90, 180, 270):
        s = s.union(leg.rotate((0, 0, 0), (0, 0, 1), ang))
    return s


def make_cushion(t, pockets=None):
    """Foam cushion block sitting on the pan floor; optional spring pockets (exact cut)."""
    c = (cq.Workplane("XY").workplane(offset=Z_PAN_FLOOR_TOP)
         .rect(CUSH_W, CUSH_D).extrude(t)
         .edges("|Z").fillet(CUSH_CORNER_R)
         .faces(">Z").edges().fillet(CUSH_TOP_FILLET))
    if pockets is not None:
        c = c.cut(pockets)
    return c


def spring_positions(t):
    zc = Z_PAN_FLOOR_TOP + t / 2
    return [(x, y, zc) for y in SPRING_Y for x in SPRING_X]


def make_pan():
    outer = (cq.Workplane("XY").workplane(offset=Z_TOPPLATE_TOP)
             .rect(PAN_OUT_W, PAN_OUT_D).extrude(PAN_T + PAN_LIP_H)
             .edges("|Z").fillet(CUSH_CORNER_R + PAN_GAP + PAN_T))
    pocket = (cq.Workplane("XY").workplane(offset=Z_PAN_FLOOR_TOP)
              .rect(CUSH_W + 2 * PAN_GAP, CUSH_D + 2 * PAN_GAP).extrude(PAN_LIP_H + 1)
              .edges("|Z").fillet(CUSH_CORNER_R + PAN_GAP))
    return outer.cut(pocket)


def make_stand():
    bw, bd, bt = BASEPLATE
    base = cq.Workplane("XY").box(bw, bd, bt, centered=(True, True, False))
    # 4 mounting holes
    hx, hy = bw / 2 - 25, bd / 2 - 25
    base = base.faces(">Z").workplane().pushPoints(
        [(hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy)]).hole(12)
    tube = (cq.Workplane("XY").workplane(offset=Z_BASE_TOP)
            .rect(STAND_W, STAND_D).rect(STAND_W - 2 * STAND_WALL, STAND_D - 2 * STAND_WALL)
            .extrude(STAND_H))
    tw, td, tt = TOPPLATE
    top = cq.Workplane("XY").workplane(offset=Z_TUBE_TOP).rect(tw, td).extrude(tt)
    return base.union(tube).union(top)


def _backrest_place(wp, origin_y, origin_z):
    return (wp.rotate((0, 0, 0), (1, 0, 0), BR_RECLINE)
              .translate((0, origin_y, origin_z)))


# Backrest local frame: X width, Y forward (foam side), Z up along backrest, origin at
# bottom of the frame sheet's front face. Placed with its bottom behind the cushion.
BR_ORIGIN_Y = -(CUSH_D / 2) - 2 * PAN_GAP - BR_FOAM_T - 45.0   # [ASSUMED] gap to cushion
BR_ORIGIN_Z = Z_PAN_FLOOR_TOP + 5.0


def make_backrest_frame():
    sheet = cq.Workplane("XY").box(PAN_OUT_W, BR_FRAME_T, BR_H, centered=(True, False, False)) \
        .translate((0, -BR_FRAME_T, 0))
    fl = cq.Workplane("XY").box(PAN_T, BR_FLANGE_D, BR_H, centered=(False, False, False))
    left = fl.translate((-X_SIDE, 0, 0))
    right = fl.translate((X_SIDE - PAN_T, 0, 0))
    return _backrest_place(sheet.union(left).union(right), BR_ORIGIN_Y, BR_ORIGIN_Z)


def make_backrest_foam():
    inner_w = PAN_OUT_W - 2 * PAN_T - 2 * PAN_GAP           # fits between flanges
    main_w = inner_w - 2 * BR_BOLSTER_W
    main = cq.Workplane("XY").box(main_w, BR_FOAM_T, BR_H, centered=(True, False, False))
    bol_h = BR_H - BR_BOLSTER_Z0
    bol = cq.Workplane("XY").box(BR_BOLSTER_W, BR_BOLSTER_T, bol_h, centered=(False, False, False))
    lo = cq.Workplane("XY").box(BR_BOLSTER_W, BR_FOAM_T, BR_BOLSTER_Z0, centered=(False, False, False))
    xl, xr = -inner_w / 2, inner_w / 2 - BR_BOLSTER_W
    foam = (main
            .union(bol.translate((xl, 0, BR_BOLSTER_Z0))).union(lo.translate((xl, 0, 0)))
            .union(bol.translate((xr, 0, BR_BOLSTER_Z0))).union(lo.translate((xr, 0, 0))))
    foam = foam.edges("|Z").fillet(8.0)
    return _backrest_place(foam, BR_ORIGIN_Y, BR_ORIGIN_Z)


def make_brackets():
    """Two pivot plates bolted to the outside of the pan lip and the backrest flanges."""
    s, c = math.sin(math.radians(BR_RECLINE)), math.cos(math.radians(BR_RECLINE))

    def br_pt(ly, lz):  # backrest local (y,z) -> global (y,z)
        return (BR_ORIGIN_Y + ly * c - lz * s, BR_ORIGIN_Z + ly * s + lz * c)

    y_pan_rear = -PAN_OUT_D / 2
    pts = [
        (y_pan_rear + 70, Z_TOPPLATE_TOP + 2),          # on pan lip, front-lower
        (y_pan_rear + 70, Z_TOPPLATE_TOP + PAN_T + PAN_LIP_H - 2),
        br_pt(BR_FLANGE_D - 2, 160),                    # on backrest flange, upper
        br_pt(2, 160),
        br_pt(2, 2),
    ]
    def prof():
        return cq.Workplane("YZ").polyline(pts).close()
    right = prof().extrude(BRACKET_T).translate((X_SIDE, 0, 0))
    left = prof().extrude(BRACKET_T).translate((-X_SIDE - BRACKET_T, 0, 0))
    return right, left


# ---------------------------------------------------------------- export helpers
def export_iges(shape, path):
    from OCP.IGESControl import IGESControl_Writer
    from OCP.Interface import Interface_Static
    Interface_Static.SetCVal_s("write.iges.unit", "MM")
    Interface_Static.SetIVal_s("write.iges.brep.mode", 1)   # BRep (solids) mode
    w = IGESControl_Writer("MM", 1)
    w.AddShape(shape.wrapped if hasattr(shape, "wrapped") else shape)
    w.ComputeModel()
    assert w.Write(path), path


def val(wp):
    return wp.val() if isinstance(wp, cq.Workplane) else wp


STEEL = cq.Color(0.55, 0.57, 0.60)
FOAM1 = cq.Color(0.20, 0.35, 0.75)
RUBBER = cq.Color(0.15, 0.15, 0.15)
BRFOAM = cq.Color(0.35, 0.45, 0.75)


def main():
    step_dir = os.path.join(OUT, "step")
    iges_dir = os.path.join(OUT, "iges")
    for d in (step_dir, os.path.join(step_dir, "parts"), iges_dir, os.path.join(iges_dir, "parts")):
        os.makedirs(d, exist_ok=True)

    def part(name, shp):
        s = val(shp)
        cq.exporters.export(s, os.path.join(step_dir, "parts", name + ".step"))
        export_iges(s, os.path.join(iges_dir, "parts", name + ".igs"))
        return s

    spring = part("spring_single_rubber", make_spring())

    pan = part("seat_pan_steel", make_pan())
    stand = part("stand_steel", make_stand())
    frame = part("backrest_frame_steel", make_backrest_frame())
    br_foam = part("backrest_foam", make_backrest_foam())
    rb, lb = make_brackets()
    rb, lb = part("pivot_bracket_right_steel", rb), part("pivot_bracket_left_steel", lb)

    structure = [("stand_steel", stand, STEEL), ("seat_pan_steel", pan, STEEL),
                 ("backrest_frame_steel", frame, STEEL), ("backrest_foam", br_foam, BRFOAM),
                 ("pivot_bracket_right_steel", rb, STEEL), ("pivot_bracket_left_steel", lb, STEEL)]

    def write_assy(name, items):
        a = cq.Assembly(name=name)
        for n, s, col in items:
            a.add(s, name=n, color=col)
        a.save(os.path.join(step_dir, name + ".step"))   # STEP AP214 assembly, named parts
        comp = cq.Compound.makeCompound([s for _, s, _ in items])
        export_iges(comp, os.path.join(iges_dir, name + ".igs"))

    for t in CUSH_THICKNESSES:
        tag = f"{int(t)}mm"
        cush = part(f"cushion_fullfoam_{tag}", make_cushion(t))
        write_assy(f"seat_fullfoam_{tag}", [(f"cushion_fullfoam_{tag}", cush, FOAM1)] + structure)

    # Composite cushion: 100 mm foam with exact pockets + 6 springs
    t = 100.0
    springs = [spring.translate(cq.Vector(*p)) for p in spring_positions(t)]
    pockets = cq.Compound.makeCompound(springs)
    comp_foam = part("cushion_composite_100mm_foam_with_pockets",
                     make_cushion(t, pockets=cq.Workplane("XY").add(pockets)))
    part("springs_6x_positioned_in_100mm_cushion", pockets)
    items = [("cushion_composite_100mm_foam", comp_foam, FOAM1)]
    items += [(f"spring_{i + 1}", s, RUBBER) for i, s in enumerate(springs)]
    write_assy("seat_composite_100mm", items + structure)
    print("done ->", OUT)


if __name__ == "__main__":
    main()
