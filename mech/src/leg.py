"""Left leg of the 30 cm biped: 5 joints, Feetech STS3215 (7.4 V) servos, FDM printed links.

World frame: x forward, y left, z up, z=0 the sole. Straight leg as built.
Servo figures: Feetech STS3215 specification A/0, 2020-04-10. Those marked (scaled) were
measured off its drawing, not dimensioned on it: check them on a real servo before printing.
Check: cad model dfm "$ID" --process printing --technology fdm --material petg
"""
import build123d as bd
from bd_materials import plastics
from cad import model
from cad.build123d import free, limits, mass, mechanism_state

# --- layout (mm) ---
LINK = 55.0          # thigh and shin, axis to axis
ROLL_Z = 15.5        # ankle roll axis, above the sole
ANKLE_DROP = 35.0    # ankle pitch axis above the roll axis: both servos stack in line with the shin
ROLL_Y = -11.0       # roll axis toward the inside, so that the servo's body sits centred under the shin
ANKLE_Z = ROLL_Z + ANKLE_DROP
KNEE_Z = ANKLE_Z + LINK
HIP_Z = KNEE_Z + LINK
ROLL_UP = 12.0       # hip roll axis above the hip pitch axis

# --- servo; its own frame: output axis = +Z, long side = +X from the axis ---
NEAR, FAR, HALF_W = 10.2, 35.03, 12.365   # NEAR (scaled)
CORE, STEP = 14.5, 16.2                   # half thickness at the axis; at the far side (scaled)
PAD_OUT, PAD_BACK = 17.1, 17.9            # raised pads (scaled)
HORN, IDLER = 19.0, 17.6                  # outer faces of the two horns
HOLE_U, HOLE_V = 29.1, 10.4               # far case screws (scaled)
HOLE_U0 = 8.3                             # near case screws (scaled)

T = 3.0              # printed plate
GREY, BLUE, ORANGE, METAL = "#3b4248", "#4a7fb5", "#e08a3c", "#c9ced2"


def box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_y(r, x, z, y0, y1):
    return bd.Pos(x, (y0 + y1) / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(r, y1 - y0)


def cyl_x(r, y, z, x0, x1):
    return bd.Pos((x0 + x1) / 2, y, z) * bd.Rot(0, 90, 0) * bd.Cylinder(r, x1 - x0)


def cyl_z(r, x, y, z0, z1):
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(r, z1 - z0)


def printed(part, label, color):
    part.label = label
    part.material = plastics.petg()
    part.color = color
    return part


def servo_body():
    core = box(-NEAR, FAR, -HALF_W, HALF_W, -CORE, CORE)
    core = bd.fillet(core.edges().filter_by(bd.Axis.Z), 3)
    step = box(0, FAR, -HALF_W, HALF_W, -STEP, STEP) - bd.Cylinder(11.3, 50)
    step = step - box(-20, 6, -20, 20, -30, 30)
    step = bd.fillet(step.edges().filter_by(bd.Axis.Z).group_by(bd.Axis.X)[-1], 3)
    body = core + step
    body += box(12, 34, -7.5, 7.5, 0, PAD_OUT) + box(17.5, 30, -8.7, 8.7, -PAD_BACK, 0)
    body += cyl_z(2.95, 0, 0, CORE - 1, CORE + 3.4) + cyl_z(3.0, 0, 0, -CORE - 4.1, -CORE + 1)
    for u in (HOLE_U0, HOLE_U):
        for v in (-HOLE_V, HOLE_V):
            body -= cyl_z(0.8, u, v, STEP - 5, STEP + 1) + cyl_z(0.8, u, v, -STEP - 1, -STEP + 5)
    return body


def horn_holes(r):
    return [(r, 0), (-r, 0), (0, r), (0, -r)]


def horn_out():
    h = cyl_z(9.975, 0, 0, HORN - 2.5, HORN) + cyl_z(4.5, 0, 0, HORN - 4.5, HORN - 2.5)
    h -= cyl_z(2.95, 0, 0, HORN - 4.5, HORN - 0.9) + cyl_z(1.6, 0, 0, 0, 30)
    for x, y in horn_holes(7):
        h -= cyl_z(1.25, x, y, 0, 30)
    return h


def horn_idler():
    h = cyl_z(9.975, 0, 0, -IDLER, -IDLER + 2.1) + cyl_z(4.5, 0, 0, -IDLER + 2.1, -IDLER + 3.1)
    h -= cyl_z(3.025, 0, 0, -30, 0)
    for x, y in horn_holes(7):
        h -= cyl_z(1.25, x, y, -30, 0)
    return h


def same(shape):
    return shape


def servo_at(where, label, place=same):
    s = place(where * servo_body())
    s.label, s.color = label, GREY
    return mass(s, 51)          # 55 g with its horns


def horn_at(where, shape, label, grams, place=same):
    h = place(where * shape)
    h.label, h.color = label, METAL
    return mass(h, grams)


def pitch_frame(z):
    """A servo whose axis is world +Y and whose body stands up from the axis."""
    return bd.Plane(origin=(0, 0, z), x_dir=(0, 0, 1), z_dir=(0, 1, 0)).location


HIP_ROLL_X = -16.6 - HORN            # servo centre: horn face on the hip bracket


def hip_roll_frame():
    return bd.Plane(origin=(HIP_ROLL_X, 0, HIP_Z + ROLL_UP), x_dir=(0, 0, 1), z_dir=(1, 0, 0)).location


def ankle_roll_frame():
    return bd.Plane(origin=(0, ROLL_Y, ROLL_Z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)).location


def m3_to_horn_x(x_front, x_back, y, z):
    """Countersunk M3 from the front into a horn behind the plate, and the centre screw's hole."""
    cut = cyl_x(2.95, y, z, x_back - 1, x_front + 1)
    for a, b in horn_holes(7):
        cut += cyl_x(1.6, y + a, z + b, x_back - 1, x_front + 1)
        cut += bd.Pos(x_front - 0.85, y + a, z + b) * bd.Rot(0, 90, 0) * bd.Cone(1.6, 3.0, 1.7)
    return cut


# --- printed parts, each in its joint's own frame (parent axis at the origin) ---
def link_outline(y0, y1):
    with bd.BuildSketch(bd.Plane.XZ) as s:
        bd.Circle(11)
        with bd.Locations((0, -28)):
            bd.RectangleRounded(28, 14, 3)
        bd.make_hull()
    solid = bd.extrude(s.sketch, amount=y1 - y0)     # the XZ plane's normal is -Y
    return bd.Pos(0, y1, 0) * solid


HOLE_Z = -LINK + HOLE_U
WEB = (-LINK + FAR + 0.3, -LINK + FAR + 3.3)         # cross web, on the lower servo's far end


def link_cuts(y0, y1):
    cut = cyl_y(3.5, 0, 0, y0 - 1, y1 + 1)
    for x, z in horn_holes(7):
        cut += cyl_y(1.6, x, z, y0 - 1, y1 + 1)
    for x in (-HOLE_V, HOLE_V):
        cut += cyl_y(1.1, x, HOLE_Z, y0 - 5, y1 + 5)
    return cut


def link_outer_body():
    p = link_outline(HORN, HORN + T)
    for x in (-HOLE_V, HOLE_V):
        p += cyl_y(2.7, x, HOLE_Z, STEP, HORN + 0.5)
    p += box(-10, 10, -IDLER, HORN + 0.5, *WEB)
    p += box(-6, 6, -IDLER - T, -IDLER, *WEB)        # tenon into the inner plate
    return p - link_cuts(HORN, HORN + T)


def link_inner_body():
    p = link_outline(-IDLER - T, -IDLER)
    for x in (-HOLE_V, HOLE_V):
        p += cyl_y(2.7, x, HOLE_Z, -IDLER - 0.5, -STEP)
    p -= box(-9, 9, -IDLER - 0.8, 0, -LINK + 16, -LINK + 31)      # clears the servo's back pad
    p -= box(-6.15, 6.15, -40, 0, WEB[0] - 0.15, WEB[1] + 0.15)   # mortise
    for a, b in ((-HOLE_V, -8.5), (8.5, HOLE_V)):                 # opens the screw hole into that pocket: no sliver
        p -= box(a, b, -IDLER - 0.8, 0, HOLE_Z - 1.1, HOLE_Z + 1.1)
    return p - link_cuts(-IDLER - T, -IDLER)


def hip_bracket_body():
    x0, x1, y = -16.6, -12.6, STEP + T
    top = FAR + 0.3
    p = box(x0, x1, -17, 17, 1, 23) + box(x0, x1, -y, y, 22, top + T) + box(x0, 14, -y, y, top, top + T)
    for s in (-1, 1):
        a, b = sorted((s * STEP, s * y))
        w = 9 if s < 0 else 8                                     # the pads differ in width
        ear = box(x0, 14, a, b, 22, top + T) - box(-w, w, a - 1, b + 1, 21, top)
        if s < 0:
            ear -= box(-HOLE_V, HOLE_V, a - 1, b + 1, HOLE_U - 1.1, HOLE_U + 1.1)   # U slots, no sliver
        p += ear
        for x in (-HOLE_V, HOLE_V):
            p -= cyl_y(1.1, x, HOLE_U, a - 1, b + 1)
    return p - m3_to_horn_x(x1, x0, 0, ROLL_UP)


def ankle_yoke_body():
    """A ring round the pitch servo's lower end; its front and back legs reach down to the roll horns."""
    y0, y1, xb, xf = -IDLER - T, HORN + T, -IDLER - T, HORN + 4
    front = box(HORN, xf, y0, y1, -11, -4.5) + box(HORN, xf, ROLL_Y - 9.6, ROLL_Y + 11, -ANKLE_DROP, -5)
    back = box(xb, -IDLER, y0, y1, -11, 5) + box(xb, -IDLER, ROLL_Y - 9.6, ROLL_Y + 11, -ANKLE_DROP, 0)
    p = front + back + cyl_x(11, ROLL_Y, -ANKLE_DROP, HORN, xf) + cyl_x(11, ROLL_Y, -ANKLE_DROP, xb, -IDLER)
    for a, b in ((HORN, y1), (y0, -IDLER)):
        p += box(xb, xf, a, b, -11, -4.5) + box(xb, 11, a, b, -11, 5) + box(-11, 11, a, b, -11, 11)
        p -= cyl_y(3.5, 0, 0, a - 1, b + 1)
        for x, z in horn_holes(7):
            p -= cyl_y(1.6, x, z, a - 1, b + 1)
    for a, b in ((HORN, xf), (xb, -IDLER)):
        p -= cyl_x(3.5, ROLL_Y, -ANKLE_DROP, a - 1, b + 1)
        for y, z in horn_holes(7):
            p -= cyl_x(1.6, ROLL_Y + y, -ANKLE_DROP + z, a - 1, b + 1)
    p -= box(-3.3, 3.3, -IDLER - 1.2, -IDLER + 1, 0, 12)          # the idler shafts slide in here:
    p -= box(-IDLER - 1.2, -IDLER + 1, ROLL_Y - 3.3, ROLL_Y + 3.3, -ANKLE_DROP - 12, -ANKLE_DROP)
    return p


FOOT = (-48.0, 57.0, -26.0, 37.0)


def foot_body():
    """In world height: the sole is z=0. The roll servo slides in from the inside (-y)."""
    x0, x1, y0, y1 = FOOT
    sole = box(x0, x1, y0, y1, 0, T)
    p = bd.fillet(sole.edges().filter_by(bd.Axis.Z), 14)
    end, top = ROLL_Y + FAR + 0.3, ROLL_Z + 14
    p += box(-STEP - T, STEP + T, end, end + T, T - 0.5, top)
    rear = box(-STEP - T, -STEP, ROLL_Y + 25, end + T, T - 0.5, top)
    rear -= box(-STEP - 9, -STEP + 1, ROLL_Y + 24, ROLL_Y + 31, ROLL_Z - 9, ROLL_Z + 9)
    front = box(STEP, STEP + T, ROLL_Y + 25, end + T, T - 0.5, top)
    front -= box(STEP - 1, STEP + 9, ROLL_Y + 24, end, ROLL_Z - 8, ROLL_Z + 8)
    p += rear + front
    y = ROLL_Y + HOLE_U
    for z in (ROLL_Z - HOLE_V, ROLL_Z + HOLE_V):
        p -= cyl_x(1.1, y, z, -STEP - 9, STEP + 9)
    p -= box(-STEP - 9, -STEP + 1, y - 1.1, y + 1.1, ROLL_Z - HOLE_V, ROLL_Z + HOLE_V)   # U slots, no sliver
    for a, b in ((-CORE - 2.7, -CORE - 0.1), (CORE + 0.1, CORE + 2.7)):                  # lips at the free end
        p += box(a, b, ROLL_Y - NEAR, ROLL_Y + 5, T - 0.5, ROLL_Z - 6) - cyl_x(10.8, ROLL_Y, ROLL_Z, a - 1, b + 1)
    return p


@model
def servo_sts3215():
    root = bd.Compound(children=[servo_at(bd.Location(), "servo"),
                                 horn_at(bd.Location(), horn_out(), "horn_out", 2.5),
                                 horn_at(bd.Location(), horn_idler(), "horn_idler", 1.5)], label="sts3215")
    size = root.children[0].bounding_box().size
    assert abs(size.X - 45.23) < 0.02 and abs(size.Y - 24.73) < 0.02, size
    return root


@model
def link_outer():
    return printed(link_outer_body(), "link_outer", BLUE)


@model
def link_inner():
    return printed(link_inner_body(), "link_inner", BLUE)


@model
def hip_bracket():
    return printed(hip_bracket_body(), "hip_bracket", ORANGE)


@model
def ankle_yoke():
    return printed(ankle_yoke_body(), "ankle_yoke", ORANGE)


@model
def foot():
    return printed(foot_body(), "foot", BLUE)


def leg_links(side=1, y=0.0, prefix=""):
    """The leg's links and joints: side 1 left, -1 right (mirrored; the servo is symmetric enough to turn round)."""
    def place(shape):
        if side < 0:
            shape = bd.mirror(shape, about=bd.Plane.XZ)
        return bd.Pos(0, y, 0) * shape if y else shape

    def put(shape, z, label):
        return printed(place(bd.Pos(0, 0, z) * shape), label, ORANGE if label in ("hip_bracket", "ankle_yoke") else BLUE)

    def servo(frame, label):
        return servo_at(frame, label, place)

    def horns(frame, name):
        return [horn_at(frame, horn_out(), name + "_horn", 2.5, place), horn_at(frame, horn_idler(), name + "_idler", 1.5, place)]

    def link(name, *children):
        return bd.Compound(children=list(children), label=prefix + name)

    outer, inner = link_outer().shape, link_inner().shape
    hr, hp, kn, an, ar = (hip_roll_frame(), pitch_frame(HIP_Z), pitch_frame(KNEE_Z),
                          pitch_frame(ANKLE_Z), ankle_roll_frame())
    pelvis = link("pelvis_link", servo(hr, "servo_hip_roll"))
    hip = link("hip_link", put(hip_bracket().shape, HIP_Z, "hip_bracket"), servo(hp, "servo_hip_pitch"),
               horn_at(hr, horn_out(), "hip_roll_horn", 2.5, place))
    thigh = link("thigh_link", put(outer, HIP_Z, "thigh_outer"), put(inner, HIP_Z, "thigh_inner"),
                 servo(kn, "servo_knee"), *horns(hp, "hip_pitch"))
    shin = link("shin_link", put(outer, KNEE_Z, "shin_outer"), put(inner, KNEE_Z, "shin_inner"),
                servo(an, "servo_ankle_pitch"), *horns(kn, "knee"))
    ankle = link("ankle_link", put(ankle_yoke().shape, ANKLE_Z, "ankle_yoke"), *horns(an, "ankle_pitch"),
                 horn_at(ar, horn_out(), "ankle_roll_horn", 2.5, place))
    foot_link = link("foot_link", put(foot().shape, 0, "foot"), servo(ar, "servo_ankle_roll"))
    chain = [  # name, parent, child, origin, axis, range; + is leg out, thigh forward, knee bent, toes up, sole out
        (prefix + "hip_roll", pelvis, hip, (0, y, HIP_Z + ROLL_UP), (side, 0, 0), (-25, 25)),
        (prefix + "hip_pitch", hip, thigh, (0, y, HIP_Z), (0, -1, 0), (-30, 90)),
        (prefix + "knee", thigh, shin, (0, y, KNEE_Z), (0, 1, 0), (0, 105)),
        (prefix + "ankle_pitch", shin, ankle, (0, y, ANKLE_Z), (0, -1, 0), (-20, 60)),
        (prefix + "ankle_roll", ankle, foot_link, (0, y + side * ROLL_Y, ROLL_Z), (side, 0, 0), (-15, 15)),
    ]
    return [pelvis, hip, thigh, shin, ankle, foot_link], chain


def join(chain):
    for name, parent, child, origin, axis, rng in chain:
        j = bd.RevoluteJoint(name, parent, axis=bd.Axis(origin, axis), angular_range=rng)
        bd.RigidJoint(name, child, j.location)
        j.connect_to(child.joints[name], angle=0)


@model
def leg_left():
    links, chain = leg_links()
    join(chain)
    leg = bd.Compound(children=links, label="leg_left")
    for name, *_ in chain:
        limits(leg, name, effort=1.9, velocity=5.4)    # 19.5 kgf.cm stall, 52 rpm at 7.4 V
    free(leg)
    mechanism_state(leg, "stand", hip_roll=0, hip_pitch=0, knee=0, ankle_pitch=0, ankle_roll=0)
    mechanism_state(leg, "walk_ready", hip_pitch=10, knee=20, ankle_pitch=10)
    mechanism_state(leg, "crouch", hip_pitch=50, knee=100, ankle_pitch=50)
    mechanism_state(leg, "leg_out", hip_roll=15, ankle_roll=-15)
    mechanism_state(leg, "leg_in", hip_roll=-15, ankle_roll=15)
    return leg


if __name__ == "__main__":
    servo_sts3215()
    for part in (link_outer, link_inner, hip_bracket, ankle_yoke, foot):
        part()
    leg_left()
