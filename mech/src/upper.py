"""Arms (3 joints each) and head (yaw, pitch) of the 30 cm biped: Feetech STS3032-C036 servos, FDM printed parts.

World frame as in leg.py. Servo figures: measured on the STEP model of the STS3032-C036
(step.parts, feetech_sts3032_c036.step). Check them on a real servo before printing.
Check: cad model dfm "$ID" --process printing --technology fdm --material petg
"""
import build123d as bd
from cad import model
from cad.build123d import mass

import leg as L

# --- servo; its own frame: output axis = +Z, long side = +X from the axis, z=0 the case's middle ---
NEAR, FAR, HALF_W, HALF_T = 5.71, 17.29, 6.0, 13.75
FLANGE_W, FL0, FL1 = 9.5, 8.8, 10.75           # flanges: half width, inner and outer faces
HOLE_U, HOLE_V = (14.79, 5.79, -3.21), 8.0
HORN, IDLER, HUB = 16.95, 16.2, 3.5            # horn faces the links sit on; the hubs stand 2 mm proud
SCREW = 5.0                                    # horn screws' radius

# --- layout ---
SX, SZ = -7.0, 221.5                           # shoulder: pitch and roll axes cross here
PITCH_Y = 41.5                                 # shoulder pitch servo's middle, inside the shell
ROLL_Y = PITCH_Y + HORN + 3 + FLANGE_W + 0.3   # shoulder roll axis
ELBOW_Y = ROLL_Y + 7.0
DROP = 40.3                                    # shoulder to elbow
YAW_X, YAW_FACE = -16.0, 253.0                 # head yaw axis; its horn sits on the shell's top
YAW_Z = YAW_FACE + HORN
NOD_X, NOD_Z = 5.5, 263.1                      # head pitch axis
HEAD_C, HEAD_R = (-3.0, 0.0, 260.0), (43.0, 46.0, 40.0)
WHITE, DARK = "#eef1f4", "#3a4450"


def servo_body():
    b = L.box(-NEAR, FAR, -HALF_W, HALF_W, -HALF_T, HALF_T)
    b = bd.fillet(b.edges().filter_by(bd.Axis.Z), 1)
    for a, c in ((FL0, FL1), (-FL1, -FL0)):
        f = L.box(-NEAR, FAR, -FLANGE_W, FLANGE_W, a, c)
        for u in HOLE_U:
            for v in (-HOLE_V, HOLE_V):
                f -= L.cyl_z(0.75, u, v, a - 1, c + 1)
        b += f
    return b + L.cyl_z(4.5, 0, 0, HALF_T - 1, HORN - 1.95) + L.cyl_z(3, 0, 0, -HALF_T - 0.5, -HALF_T + 1)


def horn(face, sign):
    h = L.cyl_z(6.5, 0, 0, *sorted((sign * (face - 1.95), sign * face)))
    h += L.cyl_z(HUB, 0, 0, *sorted((sign * (face - 0.5), sign * (face + 1.95))))
    for x, y in L.horn_holes(SCREW):
        h -= L.cyl_z(0.75, x, y, -30, 30)
    return h - L.cyl_z(1.1, 0, 0, *sorted((sign * (face - 1.9), sign * 30)))


def frame(origin, x_dir, z_dir):
    return bd.Plane(origin=origin, x_dir=x_dir, z_dir=z_dir).location


F_PITCH = frame((SX, PITCH_Y, SZ), (1, 0, 0), (0, 1, 0))
F_ROLL = frame((SX, ROLL_Y, SZ), (0, 0, -1), (1, 0, 0))
F_ELBOW = frame((SX, ELBOW_Y, SZ - DROP), (0, 0, 1), (0, 1, 0))
F_YAW = frame((YAW_X, 0, YAW_Z), (0, 1, 0), (0, 0, -1))
F_NOD = frame((NOD_X, 0, NOD_Z), (0, 0, 1), (0, 1, 0))


def seat(z0, z1, open_to=None):
    """What to cut from a plate that sits on a horn, in the servo's frame: hub, screws, and a way in for the hub."""
    c = L.cyl_z(HUB + 0.1, 0, 0, z0, z1)
    for x, y in L.horn_holes(SCREW):                       # screw holes run into the hub's bore: no sliver
        c += L.cyl_z(1.05, x, y, z0, z1)
        c += L.box(
            min(0, x) - 1.05 * (y != 0), max(0, x) + 1.05 * (y != 0), min(0, y) - 1.05 * (x != 0), max(0, y) + 1.05 * (x != 0), z0, z1)
    if open_to:
        c += L.box(0, 15, -HUB - 0.1, HUB + 0.1, z0, z1) if open_to > 0 else L.box(-15, 0, -HUB - 0.1, HUB + 0.1, z0, z1)
    return c


def flange_holes(us, vs, z0, z1):
    return bd.Compound(children=[L.cyl_z(0.95, u, v, z0, z1) for u in us for v in vs])


def cut_all(p, holes):
    for h in holes.children:
        p -= h
    return p


# --- printed parts, in the world as they sit on the left side ---
def shoulder_mount_body():
    """Holds the shoulder pitch servo by its inner flange; its foot is screwed to the pelvis plate from below."""
    base = L.HIP_Z + L.ROLL_UP + L.FAR + 0.3 + L.T
    w = L.box(-NEAR - 3.5, FAR + 3.5, -(11.5), SZ - base, -FL1 - 3, -FL1)       # servo frame: +v is down
    w = L.box(-NEAR - 3.5, FAR + 3.5, -(SZ - base), 11.5, -FL1 - 3, -FL1)
    w -= L.box(-NEAR - 0.2, FAR + 0.2, -HALF_W - 0.1, HALF_W + 0.1, -20, 0)
    w = cut_all(w, flange_holes(HOLE_U, (-HOLE_V, HOLE_V), -20, 0))
    # the plane's y axis is z_dir x x_dir = -z, so +v points down
    w = bd.mirror(w, about=bd.Plane.XZ)
    p = F_PITCH * w
    y1 = PITCH_Y - FL1 - 3
    p += L.box(SX - 9.2, SX + 20.8, y1 - 9, y1 + 0.5, base, base + 4)
    for x in (SX - 9.2, SX + 18.3):
        rib = bd.Plane.YZ.offset(x) * bd.Polygon((y1 - 7, base + 3.5), (y1 + 0.5, base + 3.5), (y1 + 0.5, base + 18), align=None)
        p += bd.extrude(rib, amount=2.5)
    for x in (SX - 4, SX + 15):
        p -= L.cyl_z(1.25, x, y1 - 4.5, base - 1, base + 5)
    return p


def shoulder_bracket_body():
    """On the pitch horn; holds the roll servo by the inner screw rows of its two flanges."""
    y0 = PITCH_Y + HORN
    y1, x = y0 + 3, FL1 + 2.8
    p = L.box(SX - x, SX + x, y0, y1, SZ - FAR - 0.5, SZ + 11)
    p = bd.fillet(p.edges().filter_by(bd.Axis.Y), 4)
    for a, b in ((-x, -FL1), (FL1, x)):
        p += L.box(SX + a, SX + b, y1 - 0.5, ROLL_Y - HALF_W - 0.2, SZ - FAR + 0.0, SZ + 6)
    p -= F_PITCH * seat(HORN - 1, HORN + 5)
    return cut_all(p, bd.Compound(children=[F_ROLL * h for h in flange_holes(HOLE_U, (-HOLE_V, HOLE_V), -30, 30).children]))


def upper_arm_body():
    """A fork on the roll servo's two horns, slid on from below; the elbow servo hangs from its two inner legs."""
    p = None
    for a, b in ((HORN, HORN + 2.5), (-IDLER - 2.5, -IDLER)):
        plate = L.cyl_x(8.5, ROLL_Y, SZ, SX + a, SX + b) + L.box(SX + a, SX + b, ROLL_Y - 8.5, ROLL_Y + 8.5, SZ - 22.7, SZ)
        p = plate if p is None else p + plate
    p += L.box(SX - IDLER - 2.5, SX + HORN + 2.5, ROLL_Y - 8.5, ROLL_Y + 8.5, SZ - 22.7, SZ - 20.2)
    y1 = ELBOW_Y - FL1
    for a, b in ((-11.5, -HALF_W - 0.1), (HALF_W + 0.1, 11.5)):
        p += L.box(SX + a, SX + b, y1 - 3, y1, SZ - DROP - 6.5, SZ - 22)
    p -= F_ROLL * seat(HORN - 1, HORN + 5, -1) + F_ROLL * seat(-IDLER - 5, -IDLER + 1, -1)
    return cut_all(p, bd.Compound(children=[F_ELBOW * h for h in flange_holes(HOLE_U, (-HOLE_V, HOLE_V), -20, 0).children]))


def forearm_body():
    z, y0, y1 = SZ - DROP, ELBOW_Y + HORN, ELBOW_Y + HORN + 2.5
    yc = y1 - 10.5
    p = L.cyl_y(8, SX, z, y0, y1) + L.box(SX - 8, SX + 8, y0, y1, z - 26, z)
    p += L.cyl_z(10.5, SX, yc, z - 34, z - 14) + bd.Pos(SX, yc, z - 34) * bd.Sphere(10.5)
    return p - F_ELBOW * seat(HORN - 1, HORN + 5)


def neck_frame_body():
    """On the yaw servo's upper flange; the pitch servo slides up between its four legs."""
    z0 = YAW_Z + FL1
    p = L.box(YAW_X - 10.5, NOD_X + 10.5, -FL1 - 2.6, FL1 + 2.6, z0, z0 + 2.5)
    p += L.box(YAW_X - 10.5, YAW_X + 10.5, -8, FAR + 1.5, z0, z0 + 2.5)
    p -= L.box(YAW_X - HALF_W - 0.1, YAW_X + HALF_W + 0.1, -NEAR - 0.2, FAR + 0.2, z0 - 1, z0 + 5)
    for a, b in ((-10.5, -HALF_W - 0.1), (HALF_W + 0.1, 10.5)):
        for c, d in ((-FL1 - 2.6, -FL1), (FL1, FL1 + 2.6)):
            p += L.box(NOD_X + a, NOD_X + b, c, d, NOD_Z - 5.7, z0 + 1)
    for f, lo, hi in ((F_YAW, -30, 0), (F_NOD, -30, 30)):
        p = cut_all(p, bd.Compound(children=[f * h for h in flange_holes(HOLE_U, (-HOLE_V, HOLE_V), lo, hi).children]))
    return p


def ellipsoid(inset):
    e = bd.scale(bd.Sphere(1), by=tuple(r - inset for r in HEAD_R))
    return bd.Pos(*HEAD_C) * e


CAMERA_X = 31.0


def camera_body():
    return bd.Pos(CAMERA_X + 4.85, 0, 275) * bd.Rot(0, 90, 0) * bd.Cylinder(9, 9.7)


def head_dome_body():
    d = (ellipsoid(0) - ellipsoid(2)) & L.box(-100, 100, -100, 100, 260, 320)
    return d - bd.Pos(CAMERA_X + 5, 0, 275) * bd.Rot(0, 90, 0) * bd.Cylinder(9.15, 30)


def head_base_body():
    """The head's floor, with two ears on the pitch servo's horns, slid on from below."""
    disc = bd.Pos(HEAD_C[0], 0, 256) * bd.extrude(bd.Ellipse(HEAD_R[0], HEAD_R[1]), amount=4)
    disc = bd.fillet(disc.edges().group_by(bd.Axis.Z)[0], 1.5)
    disc -= bd.Pos(HEAD_C[0], 0, 258.5) * bd.extrude(bd.Ellipse(HEAD_R[0] - 2, HEAD_R[1] - 2), amount=4)
    p = disc - L.box(YAW_X - 13, NOD_X + 13, -IDLER, HORN, 250, 270) - L.box(YAW_X - 13, YAW_X + 11.5, -IDLER, FAR + 3.5, 250, 270)
    for a, b in ((HORN, HORN + 2.5), (-IDLER - 2.5, -IDLER)):
        p += L.box(NOD_X - 8.5, NOD_X + 8.5, a, b, 256, NOD_Z + 6)
    return p - (F_NOD * seat(HORN - 1, HORN + 5, 1) + F_NOD * seat(-IDLER - 5, -IDLER + 1, 1))


@model
def servo_sts3032():
    return bd.Compound(children=small_servo(bd.Location(), "servo", L.same), label="sts3032_c036")


@model
def shoulder_mount():
    return L.printed(shoulder_mount_body(), "shoulder_mount", L.ORANGE)


@model
def shoulder_bracket():
    return L.printed(shoulder_bracket_body(), "shoulder_bracket", L.ORANGE)


@model
def upper_arm():
    return L.printed(upper_arm_body(), "upper_arm", L.BLUE)


@model
def forearm():
    return L.printed(forearm_body(), "forearm", WHITE)


@model
def neck_frame():
    return L.printed(neck_frame_body(), "neck_frame", L.ORANGE)


@model
def head_base():
    return L.printed(head_base_body(), "head_base", WHITE)


@model
def head_dome():
    return L.printed(head_dome_body(), "head_dome", WHITE)


def case(where, label, place=L.same):
    s = place(where * servo_body())
    s.label, s.color = label, L.GREY
    return mass(s, 18.0)                                   # 20.6 g with both horns


def horn_out(where, label, place=L.same):
    return L.horn_at(where, horn(HORN, 1), label, 1.3, place)


def horn_in(where, label, place=L.same):
    return L.horn_at(where, horn(IDLER, -1), label, 1.3, place)


def small_servo(where, name, place):
    return [case(where, name, place), horn_out(where, name + "_horn", place), horn_in(where, name + "_idler", place)]


def arm_links(side, prefix):
    """(parts fixed to the torso, links, joints); + is arm forward, arm out, forearm forward."""
    def place(s):
        return bd.mirror(s, about=bd.Plane.XZ) if side < 0 else s

    def put(shape, label, color):
        return L.printed(place(shape), label, color)

    def link(name, *c):
        return bd.Compound(children=list(c), label=prefix + name)

    fixed = [put(shoulder_mount().shape, prefix + "shoulder_mount", L.ORANGE), case(F_PITCH, prefix + "servo_shoulder_pitch", place)]
    shoulder = link("shoulder_link", put(shoulder_bracket().shape, "shoulder_bracket", L.ORANGE),
                    horn_out(F_PITCH, "shoulder_pitch_horn", place), case(F_ROLL, "servo_shoulder_roll", place))
    upper = link("upper_arm_link", put(upper_arm().shape, "upper_arm", L.BLUE), horn_out(F_ROLL, "shoulder_roll_horn", place),
                 horn_in(F_ROLL, "shoulder_roll_idler", place), case(F_ELBOW, "servo_elbow", place))
    fore = link("forearm_link", put(forearm().shape, "forearm", WHITE), horn_out(F_ELBOW, "elbow_horn", place))
    chain = [(prefix + "shoulder_pitch", None, shoulder, (SX, side * PITCH_Y, SZ), (0, -1, 0), (-60, 150)),
             (prefix + "shoulder_roll", shoulder, upper, (SX, side * ROLL_Y, SZ), (side, 0, 0), (0, 90)),
             (prefix + "elbow", upper, fore, (SX, side * ELBOW_Y, SZ - DROP), (0, -1, 0), (0, 90))]
    return fixed, [shoulder, upper, fore], chain


def head_links():
    fixed = [horn_out(F_YAW, "head_yaw_horn")]
    neck = bd.Compound(children=[L.printed(neck_frame().shape, "neck_frame", L.ORANGE), case(F_YAW, "servo_head_yaw"),
                                 case(F_NOD, "servo_head_pitch")], label="neck_link")
    cam = camera_body()
    cam.label, cam.color = "camera", DARK
    head = bd.Compound(children=[L.printed(head_base().shape, "head_base", WHITE), L.printed(head_dome().shape, "head_dome", WHITE),
                                 mass(cam, 5), horn_out(F_NOD, "head_pitch_horn"), horn_in(F_NOD, "head_pitch_idler")], label="head_link")
    chain = [("head_yaw", None, neck, (YAW_X, 0, YAW_Z), (0, 0, 1), (-60, 60)),
             ("head_pitch", neck, head, (NOD_X, 0, NOD_Z), (0, 1, 0), (-10, 20))]     # + looks down
    return fixed, [neck, head], chain


if __name__ == "__main__":
    for part in (servo_sts3032, shoulder_mount, shoulder_bracket, upper_arm, forearm, neck_frame, head_base, head_dome):
        part()
