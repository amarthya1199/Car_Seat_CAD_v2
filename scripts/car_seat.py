"""
Parametric front passenger-car seat for the cushion-comfort FE study
(rebuild of the 2016 model, dimensioned to published automotive seat guidance).

Units mm. Global axes: X lateral (+X outboard), Y fore-aft (+Y forward), Z up, floor Z = 0.

Package (all relative to the SAE J826 H-point):
  * cushion (thigh-line) angle 15 deg; torso/backrest angle 25 deg from vertical
  * H-point 100 mm above the depressed / ~75 mm above the free cushion surface,
    ~120 mm ahead of the free backrest surface
  * cushion front edge 300 mm ahead of the H-point along the thigh line (limit 305)
  * cushion width 540 (>= 525 at the front and as clearance at the H-point)
  * backrest 550 mm above the H-point (410-550), insert 400 wide (>= 384 at the waist),
    side bolsters end below 288 mm above the H-point
  * lumbar apex 130 mm above the H-point, 20 mm prominence, ~300 mm radius
  * head-restraint top 810 mm above the H-point along the torso line (FMVSS 202a >= 800)
Study variables kept from the paper: cushion foam thickness 75/85/100 mm in the seating
zone (normal to the pan) and the composite cushion with 6 rubber springs.
"""
import math
import cadquery as cq

# ------------------------------------------------------------------ package
H = cq.Vector(0, 0, 300.0)      # H-point, ~300 mm above the floor/heel plane (H30)
CUSH_ANGLE = 15.0
TORSO_ANGLE = 25.0
T_REF = 100.0                   # thickness the package is laid out for
H_ABOVE_FREE = 75.0
H_TO_BACK = 120.0

# ------------------------------------------------------------------ cushion foam
CW = 540.0
V_FRONT = 300.0
V_REAR = -100.0
INSERT_HW = 185.0
SEAM_W, SEAM_D = 5.0, 5.0
SEAM_V = 255.0


def _smooth(x0, x1, x):
    """0 -> 1 smoothstep between x0 and x1."""
    if x <= x0:
        return 0.0
    if x >= x1:
        return 1.0
    u = (x - x0) / (x1 - x0)
    return u * u * (3 - 2 * u)


def cushion_hw(v):          # half-width at the base: straight sides, rounded front corners
    return 270.0 - 44.0 * max(0.0, (v - 225.0) / 75.0) ** 2.2


def cushion_crest(v):       # thigh-bolster rise above the insert
    return 2.0 + 40.0 * _smooth(-35.0, 75.0, v) - 30.0 * _smooth(215.0, V_FRONT, v)


def cushion_drop(v):        # waterfall front: drop of the top surface (at T_REF)
    return 58.0 * max(0.0, (v - 215.0) / 85.0) ** 2.3


CUSHION_STATIONS = [V_REAR + i * 20.0 for i in range(int((V_FRONT - V_REAR) // 20) + 1)]
if CUSHION_STATIONS[-1] < V_FRONT:
    CUSHION_STATIONS.append(V_FRONT)
SPRING_X = (-100.0, 100.0)
SPRING_V = (-40.0, 72.0, 184.0)

# ------------------------------------------------------------------ backrest foam
B_BOTTOM, B_TOP = -50.0, 550.0
B_T = 70.0
LUMBAR_S, LUMBAR_P, LUMBAR_SIG = 130.0, 20.0, 110.0
B_INSERT_HW = 200.0
BACK_STATIONS = [B_BOTTOM + i * 20.0 for i in range(int((530.0 - B_BOTTOM) // 20) + 1)] + [538.0, 545.0, B_TOP]


def back_hw(s):
    hw = 270.0 - 22.0 * max(0.0, (s - 150.0) / 350.0) ** 1.6
    if s > 500.0:
        u = min(1.0, (s - 500.0) / 50.0)
        hw -= 62.0 * (1.0 - math.sqrt(max(0.0, 1.0 - u * u)))
    return hw


def back_crest(s):          # absolute bolster crest depth (from the back face)
    d = _insert_depth(s)
    c = 128.0 + 24.0 * _smooth(B_BOTTOM, 0.0, s) - 6.0 * _smooth(60.0, 200.0, s)
    return d + (c - d) * (1.0 - _smooth(195.0, 295.0, s))


# head restraint
HR_W, HR_S0, HR_S1, HR_T = 270.0, 620.0, 810.0, 105.0
POST_D, POST_X, POST_N = 14.0, 80.0, 20.0
SLEEVE_OD = 22.0
SLEEVE_S0, SLEEVE_S1 = 455.0, 545.0
POST_S0 = 465.0

# ------------------------------------------------------------------ steel
SHEET = 2.0
SIDE_T = 3.0
RAIL_X = 200.0
RAIL_Y0, RAIL_Y1 = -130.0, 330.0

SIN_C, COS_C = math.sin(math.radians(CUSH_ANGLE)), math.cos(math.radians(CUSH_ANGLE))
SIN_B, COS_B = math.sin(math.radians(TORSO_ANGLE)), math.cos(math.radians(TORSO_ANGLE))
W_H = T_REF + H_ABOVE_FREE
O_C = H - cq.Vector(0, -W_H * SIN_C, W_H * COS_C)      # cushion local origin (pan top, under H)
N_H = H_TO_BACK + B_T
O_B = H - cq.Vector(0, N_H * COS_B, N_H * SIN_B)       # backrest local origin (foam back face, level with H)
BIG = 3000.0


def to_cush(wp):
    return wp.rotate((0, 0, 0), (1, 0, 0), CUSH_ANGLE).translate(O_C)


def to_back(wp):
    return wp.rotate((0, 0, 0), (1, 0, 0), TORSO_ANGLE).translate(O_B)


def cush_pt(x, v, w):
    return cq.Vector(x, v * COS_C - w * SIN_C, v * SIN_C + w * COS_C) + O_C


def back_pt(x, n, s):
    return cq.Vector(x, n * COS_B - s * SIN_B, n * SIN_B + s * COS_B) + O_B


def _ext(wp, d=BIG):
    return wp.extrude(d / 2, both=True)


def _V(*a):
    return cq.Vector(*a)


# ------------------------------------------------------------------ section helper
def _section(hw, top, ins_hw, crest, place, side_h_frac=0.42):
    """Closed 4-edge section: base line, right bolster spline, flat insert, left spline.
    2D coords (a = lateral, b = height above base). `place(a, b)` maps to a 3D Vector.
    Spline stations are fractions of the wing width so they stay monotonic."""
    c = max(crest, 0.0)
    ww = hw - ins_hw
    right = [(hw, 0.0), (hw + 0.5, side_h_frac * top), (hw - 0.06 * ww, top + 0.6 * c),
             (hw - 0.28 * ww, top + c), (hw - 0.55 * ww, top + 0.82 * c),
             (hw - 0.82 * ww, top + 0.3 * c), (ins_hw, top)]
    left = [(-a, b) for a, b in reversed(right)]
    e = [cq.Edge.makeLine(place(-hw, 0.0), place(hw, 0.0)),
         cq.Edge.makeSpline([place(a, b) for a, b in right]),
         cq.Edge.makeLine(place(ins_hw, top), place(-ins_hw, top)),
         cq.Edge.makeSpline([place(a, b) for a, b in left])]
    return cq.Wire.assembleEdges(e)


def _layer_cut(foam, slab, shift):
    """Groove of fixed depth following the surface: slab ∩ (foam − foam shifted inward)."""
    layer = foam.cut(foam.translate(shift), clean=False)
    return foam.cut(slab.intersect(layer, clean=False), clean=False)


# ================================================================== cushion foam (local x, v, w)
def cushion_local(t, seams=True):
    wires = []
    for v in CUSHION_STATIONS:
        hw, c = cushion_hw(v), cushion_crest(v)
        top = t - cushion_drop(v) * (t / T_REF)
        wires.append(_section(hw, top, min(INSERT_HW, hw - 50), c, lambda a, b, v=v: _V(a, v, b)))
    foam = cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))
    if seams:
        top = lambda v: t - cushion_drop(v) * (t / T_REF)
        vs = [V_REAR - 30.0 + i * 10.0 for i in range(int((SEAM_V - V_REAR + 30.0) // 10) + 1)]
        prof = [(v, top(max(v, V_REAR)) - SEAM_D) for v in vs] + [(v, top(max(v, V_REAR)) + 80.0) for v in reversed(vs)]
        band = _ext(cq.Workplane("YZ").polyline(prof).close())
        for sx in (-1, 1):
            slab = (cq.Workplane("XY").box(SEAM_W, BIG, BIG)
                    .translate((sx * (INSERT_HW + 1.0 + SEAM_W / 2), 0, 0)))
            foam = foam.cut(slab.intersect(band, clean=False), clean=False)
        cross = (cq.Workplane("XY").box(2 * INSERT_HW + 2 * SEAM_W + 2.0, SEAM_W, 100, centered=(True, True, False))
                 .translate((0, SEAM_V, top(SEAM_V) - SEAM_D - 0.6)))
        foam = foam.cut(cross, clean=False)
    return foam


def spring_positions_local(t):
    return [(x, v, t / 2) for v in SPRING_V for x in SPRING_X]


# ================================================================== backrest foam (local x, n, s)
def _lumbar(s):
    return LUMBAR_P * math.exp(-((s - LUMBAR_S) / LUMBAR_SIG) ** 2)


def _insert_depth(s):
    d = B_T + _lumbar(s) - 0.03 * max(0.0, s - 380.0)
    if s > 492.0:
        u = min(1.0, (s - 492.0) / 58.0)
        d -= 36.0 * (1.0 - math.sqrt(max(0.0, 1.0 - u * u)))
    return d


def backrest_local(seams=True):
    wires = []
    for s in BACK_STATIONS:
        hw, top = back_hw(s), _insert_depth(s)
        c = max(back_crest(s) - top, 0.0)
        wires.append(_section(hw, top, min(B_INSERT_HW, hw - 45), c,
                              lambda a, b, s=s: _V(a, b, s), side_h_frac=0.5))
    foam = cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))
    for sl in sleeves_local():
        foam = foam.cut(cq.Workplane("XY").center(sl[0], POST_N).circle(SLEEVE_OD / 2)
                        .extrude(BIG).translate((0, 0, SLEEVE_S0)))
    if seams:
        ss = [B_BOTTOM + 15.0 + i * 10.0 for i in range(int((285.0 - B_BOTTOM - 15.0) // 10) + 1)]
        prof = [(_insert_depth(s) - SEAM_D, s) for s in ss] + [(_insert_depth(s) + 120.0, s) for s in reversed(ss)]
        band = _ext(cq.Workplane("YZ").polyline(prof).close())
        for sx in (-1, 1):
            slab = (cq.Workplane("XY").box(SEAM_W, BIG, BIG)
                    .translate((sx * (B_INSERT_HW + 1.0 + SEAM_W / 2), 0, 0)))
            foam = foam.cut(slab.intersect(band, clean=False), clean=False)
        cross = (cq.Workplane("XY").box(2 * B_INSERT_HW + 2 * SEAM_W, 100, SEAM_W, centered=(True, False, True))
                 .translate((0, _insert_depth(300.0) - SEAM_D, 300.0)))
        foam = foam.cut(cross, clean=False)
    return foam


def sleeves_local():
    return [(sx * POST_X,) for sx in (-1, 1)]


def sleeve_solids_local():
    return [cq.Workplane("XY").center(sx * POST_X, POST_N).circle(SLEEVE_OD / 2).circle(POST_D / 2)
            .extrude(SLEEVE_S1 - SLEEVE_S0).translate((0, 0, SLEEVE_S0)) for sx in (-1, 1)]


def post_solids_local():
    """Head-restraint posts: straight up out of the sleeves, 60 mm into the pad."""
    return [cq.Workplane("XY").center(sx * POST_X, POST_N).circle(POST_D / 2)
            .extrude(HR_S0 + 60 - POST_S0).translate((0, 0, POST_S0)) for sx in (-1, 1)]


def headrest_local():
    hw = HR_W / 2
    wires = []
    # sections across x at heights s: (s, half-width, depth front, back)
    secs = [(HR_S0, hw - 25, HR_T - 30, 8), (HR_S0 + 25, hw - 5, HR_T - 10, 2),
            (HR_S0 + 80, hw, HR_T, 0), (HR_S1 - 60, hw, HR_T - 2, 0),
            (HR_S1 - 20, hw - 10, HR_T - 18, 6), (HR_S1, hw - 40, HR_T - 45, 18)]
    for s, w, f, b in secs:
        pts = [(-w, b), (w, b)]
        e = [cq.Edge.makeLine(_V(-w, b, s), _V(w, b, s)),
             cq.Edge.makeSpline([_V(w, b, s), _V(w + 2, b + 0.5 * (f - b), s),
                                 _V(w - 25, f - 4, s), _V(0, f, s), _V(-w + 25, f - 4, s),
                                 _V(-w - 2, b + 0.5 * (f - b), s), _V(-w, b, s)])]
        wires.append(cq.Wire.assembleEdges(e))
    pad = cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))
    for p in post_solids_local():
        pad = pad.cut(p)
    return pad


# ================================================================== steel structure
def _outline_plate(face, offset, thickness, normal_sign):
    w = face.outerWire().offset2D(offset)[0]
    f = cq.Face.makeFromWires(w)
    n = f.normalAt() * (thickness * normal_sign)
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, n))


def cushion_pan_local():
    """2 mm pan under the foam (same footprint) with 40 mm down-turned side flanges."""
    base = cushion_local(T_REF, seams=False).faces("<Z").val()
    plate = cq.Workplane("XY").add(cq.Solid.extrudeLinear(base, cq.Vector(0, 0, -SHEET)))
    flanges = []
    for sx in (-1, 1):
        x0 = 270.0 if sx > 0 else -270.0 - SHEET
        flanges.append(cq.Workplane("XY").box(SHEET, 225.0 - (V_REAR + 10), 40,
                                              centered=(False, False, False))
                       .translate((x0, V_REAR + 10, -SHEET - 40)))
    return plate.union(flanges[0]).union(flanges[1])


def cushion_side_members_local():
    x0 = 270.0 + SHEET
    out = []
    for sx in (-1, 1):
        prof = (cq.Workplane("YZ").moveTo(V_REAR + 10, 0).lineTo(215, 0).lineTo(195, -52)
                .lineTo(V_REAR + 50, -52).lineTo(V_REAR + 10, -30).close())
        p = prof.extrude(SIDE_T)
        out.append(p.translate((x0, 0, 0)) if sx > 0 else p.translate((-x0 - SIDE_T, 0, 0)))
    return out


def back_shell_local():
    """2 mm back panel (same outline as the foam back) with 30 mm rearward side flanges."""
    back = backrest_local(seams=False).faces("<Y").val()
    plate = cq.Workplane("XY").add(cq.Solid.extrudeLinear(back, cq.Vector(0, -SHEET, 0)))
    flanges = []
    for sx in (-1, 1):
        x0 = 270.0 if sx > 0 else -270.0 - SHEET
        flanges.append(cq.Workplane("XY").box(SHEET, 30, 140.0 - B_BOTTOM, centered=(False, False, False))
                       .translate((x0, -SHEET - 30, B_BOTTOM)))
    return plate.union(flanges[0]).union(flanges[1])


def back_side_plates_local():
    """3 mm backrest side plates: bolted to the shell flanges, running down and forward to
    the recliner, where they meet the cushion side members."""
    x0 = 270.0 + SHEET
    out = []
    for sx in (-1, 1):
        prof = (cq.Workplane("YZ").moveTo(-SHEET - 30, 140).lineTo(-SHEET, 140).lineTo(-SHEET, -40)
                .lineTo(35, -110).lineTo(105, -140).lineTo(105, -222).lineTo(15, -222)
                .lineTo(-SHEET - 30, -150).close())
        p = prof.extrude(SIDE_T)
        out.append(p.translate((x0, 0, 0)) if sx > 0 else p.translate((-x0 - SIDE_T, 0, 0)))
    return out


def recliner_center():
    return cush_pt(0, V_REAR + 32, -14)


def recliners_global():
    c = recliner_center()
    x0 = 270.0 + SHEET + SIDE_T
    out = []
    for sx in (-1, 1):
        d = (cq.Workplane("YZ").center(c.y, c.z).circle(38).extrude(12)
             .faces(">X").workplane().circle(14).extrude(8))
        if sx < 0:
            d = d.mirror("YZ")
        out.append(d.translate((sx * x0, 0, 0)))
    return out


def recliner_lever_global():
    c = recliner_center()
    x0 = 270.0 + SHEET + SIDE_T + 20
    lever = (cq.Workplane("YZ").center(c.y, c.z).rect(30, 22).extrude(10)
             .union(cq.Workplane("YZ").center(c.y + 85, c.z + 8).rect(150, 18).extrude(10)
                    .edges("|X").fillet(8)))
    return lever.translate((x0, 0, 0))


def tracks_global(pan_global):
    L = RAIL_Y1 - RAIL_Y0
    out = {}
    pan_under = to_cush(cq.Workplane("XY").box(BIG, BIG, BIG, centered=(True, True, False))
                        .translate((0, 0, -SHEET)))
    for sx, side in ((-1, "inboard"), (1, "outboard")):
        x = sx * RAIL_X
        feet = None
        for y in (RAIL_Y0 + 22, RAIL_Y1 - 22):
            f = (cq.Workplane("XY").box(80, 40, 4, centered=(True, True, False))
                 .faces(">Z").workplane().pushPoints([(-30, 0), (30, 0)]).hole(10)
                 .translate((x, y, 0)))
            feet = f if feet is None else feet.union(f)
        lower = (cq.Workplane("XY").box(50, L, 28, centered=(True, False, False))
                 .cut(cq.Workplane("XY").box(44, L + 2, 26, centered=(True, False, False))
                      .translate((0, -1, 3)))
                 .translate((x, RAIL_Y0, 4)))
        upper = (cq.Workplane("XY").box(50, L - 70, 20, centered=(True, False, False))
                 .cut(cq.Workplane("XY").box(46, L - 68, 16, centered=(True, False, False))
                      .translate((0, -1, 2)))
                 .translate((x, RAIL_Y0 + 35, 32)))
        risers = None
        for y in (-40.0, 250.0):
            blk = (cq.Workplane("XY").box(30, 50, 400, centered=(True, True, False))
                   .translate((x, y, 52)).cut(pan_under))
            risers = blk if risers is None else risers.union(blk)
        out[side] = dict(feet=feet, lower_rail=lower, upper_rail=upper, risers=risers)
    return out
