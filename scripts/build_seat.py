"""
Rubber spring for the composite cushion (re-entrant leg spring with wheel-shaped end plates).

Units: mm. The spring axis is Z and its origin is at the spring's centre.
Values marked [REF] come from the reference spring drawing; [ASSUMED] values are
generic choices. Only make_spring() is used by build_all.py.
"""
import math
import cadquery as cq


# ---------------------------------------------------------------- parameters
# Spring dimensions
SP_H_TOTAL = 78.0      # [REF] overall height
SP_H_INNER = 70.0      # [REF] clear height between end plates
SP_W = 80.0            # [REF] body width (outer faces of legs / plate diameter)
SP_W_TABS = 110.0      # [REF] width across mid-height tabs
SP_T = 4.0             # [REF] strip / tab thickness
SP_STRIP_W = 15.0      # [REF] strip width (15 mm band in the section view)
SP_ANGLE = 70.0        # [REF] flank angle, degrees from horizontal
SP_PLATE_T = (SP_H_TOTAL - SP_H_INNER) / 2   # = 4, derived
SP_STRAIGHT = 17.0     # [ASSUMED] straight vertical length of each leg below a plate
SP_RING_W = 10.0       # [ASSUMED] end-plate rim width
SP_HUB_R = 12.0        # [ASSUMED] end-plate hub radius
SP_HOLE_R = 5.0        # [ASSUMED] hub hole radius
SP_SPOKE_W = 10.0      # [ASSUMED] spoke width


# ---------------------------------------------------------------- geometry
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


if __name__ == "__main__":
    s = make_spring().val()
    cq.exporters.export(s, "spring.step")
    print("spring.step written, volume", round(s.Volume(), 1), "mm3")


def spring_leg_fe():
    """One leg as a single offset profile (sharp bends, no joint fillets)."""
    t, w = SP_T, SP_STRIP_W
    xc = SP_W / 2 - t / 2
    z_top = SP_H_INNER / 2
    z_kink = z_top - SP_STRAIGHT
    z_waist = t / 2
    x_waist = xc - (z_kink - z_waist) / math.tan(math.radians(SP_ANGLE))
    path = [(xc, z_top + 1.0), (xc, z_kink), (x_waist, z_waist), (x_waist, -z_waist),
            (xc, -z_kink), (xc, -z_top - 1.0)]
    prof = cq.Workplane("XZ").polyline(path).offset2D(t / 2, "intersection")
    leg = prof.extrude(w / 2, both=True)
    tab = cq.Workplane("XY").box(SP_W_TABS / 2 - (x_waist - t / 2), w, t).translate(
        (((x_waist - t / 2) + SP_W_TABS / 2) / 2, 0, 0))
    return leg.union(tab)


def make_spring_fe():
    """FE-simplified spring: solid end discs (no spokes / hub hole) and legs built as single
    offset profiles. Leg path, width, thickness and tabs are the same as make_spring();
    the simplification removes small faces that would force a very fine mesh."""
    R, T = SP_W / 2, SP_PLATE_T
    top = cq.Workplane("XY").circle(R).extrude(T).translate((0, 0, SP_H_INNER / 2))
    bot = cq.Workplane("XY").circle(R).extrude(T).translate((0, 0, -SP_H_INNER / 2 - T))
    leg = spring_leg_fe()
    s = top.union(bot)
    for ang in (0, 90, 180, 270):
        s = s.union(leg.rotate((0, 0, 0), (0, 0, 1), ang))
    return s
