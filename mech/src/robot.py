"""The whole 30 cm biped: two legs, pelvis and body shell. Frame as in leg.py.

Pelvis: a printable part. Shell: first shape, to judge proportions and leg room; not split or fixed yet.
Arms and head: upper.py. Battery and boards: blocks in stand_ins(), sizes and sources there.
"""
import build123d as bd
from cad import model
from cad.build123d import free, limits, mass, mechanism_state, point_mass, posed

import leg as L
import upper as U

HIP_Y = 28.0                                   # hip centre to the robot's midline
PLATE_Z = L.HIP_Z + L.ROLL_UP + L.FAR + 0.3    # pelvis plate, on the hip roll servos' far ends
SHELL_X, SHELL_T = -7.0, 2.0
SHELL = [(128, 53, 64, 24), (165, 56, 63, 24), (211, 53, 56, 22), (230, 44, 49, 20), (247, 24, 26, 14)]
WHITE = U.WHITE
DECK = PLATE_Z + L.T                                       # top of the pelvis plate
BATTERY = (-39.0, 31.0, -17.5, 17.5, DECK + 0.2, DECK + 17.2)
TRAY_Z = BATTERY[5] + 0.3                                  # underside of the shelf over the battery
PC_X, PC_HOLES = -9.0, (58.0, 23.0)                        # main computer's middle; its M2.5 holes (Pi Zero pattern)


def pelvis_body():
    x, t, u0 = L.HIP_ROLL_X, L.T, L.HIP_Z + L.ROLL_UP
    p = L.box(x - L.STEP - t, 39, -44, 44, PLATE_Z, PLATE_Z + t)
    p = bd.fillet(p.edges().filter_by(bd.Axis.Z), 10)
    for s in (-1, 1):
        y, z = s * HIP_Y, u0 + L.HOLE_U
        rear = L.box(x - L.STEP - t, x - L.STEP, y - 14, y + 14, u0 + 5, PLATE_Z + 0.5)
        rear -= L.box(x - L.STEP - 9, x - L.STEP + 1, y - 9, y + 9, u0, u0 + 31)
        front = L.box(x + L.STEP, x + L.STEP + 2.4, y - 14, y + 14, u0 + 25, PLATE_Z + 0.5)
        front -= L.box(x + L.STEP - 1, x + L.STEP + 9, y - 8, y + 8, u0, u0 + L.FAR)
        p += rear + front
        for v in (-L.HOLE_V, L.HOLE_V):
            p -= L.cyl_x(1.1, y + v, z, x - 30, x + L.STEP + 5) + L.cyl_x(1.1, y + v, u0 + L.HOLE_U0, x - 30, x - L.STEP + 1)
        for h in (z, u0 + L.HOLE_U0):                      # U slots, no sliver
            p -= L.box(x - 30, x - L.STEP + 1, y - L.HOLE_V, y + L.HOLE_V, h - 1.1, h + 1.1)
        for w in (U.SX - 4, U.SX + 15):                     # shoulder mounts, screwed from below
            v = s * (U.PITCH_Y - U.FL1 - 7.5)
            p -= L.cyl_z(1.7, w, v, PLATE_Z - 1, PLATE_Z + t + 1)
            p -= bd.Pos(w, v, PLATE_Z + 0.85) * bd.Cone(3.0, 1.6, 1.7)
    for x, v in tray_screws():
        p -= L.cyl_z(1.45, x, v, PLATE_Z - 1, DECK + 1)
    return p


def tray_screws():
    return [(x, y) for x in (BATTERY[0] - 5.4, BATTERY[1] + 5.4) for y in (-7, 7)]


def board_tray_body():
    """A shelf over the battery: keeps the battery down and carries the main computer."""
    x0, x1 = BATTERY[0] - 0.4, BATTERY[1] + 0.4
    p = L.box(x0 - 2.4, x1 + 2.4, -14.5, 14.5, TRAY_Z, TRAY_Z + 2)
    for x in (-24, -4, 16):                                 # air for the board's underside
        p -= L.box(x - 7, x + 7, -8, 8, TRAY_Z - 1, TRAY_Z + 3)
    for a, b, c, d in ((x0 - 2.4, x0, x0 - 7.6, x0), (x1, x1 + 2.4, x1, x1 + 7.6)):
        p += L.box(a, b, -11, 11, DECK, TRAY_Z + 1) + L.box(c, d, -11, 11, DECK, DECK + 3)
    for x in (-PC_HOLES[0] / 2, PC_HOLES[0] / 2):
        for y in (-PC_HOLES[1] / 2, PC_HOLES[1] / 2):
            p += L.cyl_z(2.9, PC_X + x, y, TRAY_Z + 1, TRAY_Z + 5)
            p -= L.cyl_z(1.05, PC_X + x, y, TRAY_Z - 1, TRAY_Z + 6)
    for x, y in tray_screws():
        p -= L.cyl_z(1.05, x, y, DECK - 1, DECK + 4)
    return p


def shell_solid(inset):
    sections = []
    for z, a, b, r in SHELL:
        z = z - inset if z == SHELL[-1][0] else z
        sections.append(bd.Pos(SHELL_X, 0, z) * bd.RectangleRounded(2 * (a - inset), 2 * (b - inset), r - inset))
    return bd.loft(sections)


def torso_shell_body():
    s = shell_solid(0) - shell_solid(SHELL_T)
    s -= L.box(-80, 80, -80, 80, 120, 128.5)
    s -= L.cyl_y(36, 60, 118, -80, 80)                     # the hem rises in front: thighs swing here
    s += L.cyl_z(9, U.YAW_X, 0, SHELL[-1][0] - 3, U.YAW_FACE)  # the head's yaw horn is screwed on here
    s -= U.F_YAW * U.seat(U.HORN - 1, U.HORN + 6)
    a, b = U.SX - U.NEAR - 0.6, U.SX + U.FAR + 0.6         # the shoulder servos look out here
    for y in (-1, 1):
        s -= L.box(a, b, *sorted((y * 35, y * 80)), U.SZ - 10, U.SZ + 10)
    for y in range(-18, 19, 6):                             # warm air leaves at the back, over the computer
        s -= L.box(-80, -28, y - 1.5, y + 1.5, 222, 240)
    return s


@model
def pelvis():
    return L.printed(pelvis_body(), "pelvis", L.ORANGE)


@model
def board_tray():
    return L.printed(board_tray_body(), "board_tray", L.ORANGE)


@model
def torso_shell():
    return L.printed(torso_shell_body(), "torso_shell", WHITE)


def stand_in(shape, label, color, grams):
    """A bought part as a block; its mass is an estimate until one is weighed."""
    shape.label, shape.color = label, color
    return mass(shape, grams)


def stand_ins():
    """Bought parts as blocks. Published sizes: computer 65 x 30, ESP32-S3-Zero 24.8 x 18, BNO085 25.6 x 22.7 x 4.6 (2.5 g).
    Every other size and mass here is an allowance, to be replaced by the bought part's."""
    pc = TRAY_Z + 5
    computer = L.box(PC_X - 32.5, PC_X + 32.5, -15, 15, pc, pc + 1.4) + L.box(PC_X - 26, PC_X + 24, -9, 9, pc + 1.4, pc + 3.4)
    return [stand_in(L.box(*BATTERY), "battery", "#e2b714", 85),
            stand_in(computer, "main_computer_rk3566", "#2f6fd0", 15),
            stand_in(L.box(PC_X - 8, PC_X + 8, -8, 8, pc + 3.4, pc + 8.4), "heatsink", "#aab2b9", 6),
            stand_in(L.box(15, 33.5, 18.5, 43, DECK + 1, DECK + 12), "control_board_esp32s3", "#1c9a6c", 15),
            stand_in(L.box(-46, -17.5, 19, 43, DECK + 1, DECK + 12), "converter_legs_7v4", "#b0562c", 25),
            stand_in(L.box(-46, -17.5, -43, -19, DECK + 1, DECK + 8), "converters_6v_5v", "#b0562c", 12),
            stand_in(L.box(14.8, 37.5, -12.8, 12.8, PLATE_Z - 4.7, PLATE_Z - 0.1), "imu_bno085", "#d23f3f", 2.5)]


@model
def robot():
    torso = [L.printed(pelvis().shape, "pelvis", L.ORANGE), L.printed(torso_shell().shape, "torso_shell", WHITE),
             L.printed(board_tray().shape, "board_tray", L.ORANGE), *stand_ins()]
    links, chains = [], []
    for side, pre in ((1, "l_"), (-1, "r_")):
        ls, ch = L.leg_links(side, side * HIP_Y, pre)
        servo = ls[0].children[0]
        servo.label = pre + "servo_hip_roll"
        torso.append(servo)
        links += ls[1:]
        chains.append((ls, ch))
    point_mass(torso[0], 60, bd.Pos(-10, 0, PLATE_Z + 15), name="wires_screws")    # estimate: cables, screws, connectors
    small = []
    for fixed, ls, ch in (U.arm_links(1, "l_"), U.arm_links(-1, "r_"), U.head_links()):
        torso += fixed
        links += ls
        small.append(ch)
    base = bd.Compound(children=torso, label="torso_link")
    for ls, ch in chains:
        L.join([(n, base if p is ls[0] else p, c, o, a, r) for n, p, c, o, a, r in ch])
    for ch in small:
        L.join([(n, p or base, c, o, a, r) for n, p, c, o, a, r in ch])
    bot = bd.Compound(children=[base, *links], label="robot")
    for _, ch in chains:
        for name, *_ in ch:
            limits(bot, name, effort=1.9, velocity=5.4)
    for ch in small:
        for name, *_ in ch:
            limits(bot, name, effort=0.44, velocity=11.6)  # 4.5 kgf.cm stall, 0.09 s/60 deg at 6 V
    free(bot)

    def both(**j):
        return {p + k: v for k, v in j.items() for p in ("l_", "r_")}

    mechanism_state(bot, "stand", **both(hip_roll=0, hip_pitch=0, knee=0, ankle_pitch=0, ankle_roll=0))
    mechanism_state(bot, "crouch", **both(hip_pitch=50, knee=100, ankle_pitch=50))
    mechanism_state(bot, "shift", l_hip_roll=8, l_ankle_roll=-8, r_hip_roll=-8, r_ankle_roll=8)
    mechanism_state(bot, "step", l_hip_pitch=30, l_knee=45, l_ankle_pitch=15, r_hip_pitch=-10, r_ankle_pitch=10,
                    l_shoulder_pitch=-20, r_shoulder_pitch=25, l_elbow=15, r_elbow=30)
    mechanism_state(bot, "wave", l_shoulder_roll=80, l_elbow=60, r_shoulder_pitch=40, r_elbow=60, head_yaw=20, head_pitch=5)
    return bot


@model
def robot_step():
    return posed(robot(), "step")


@model
def robot_wave():
    return posed(robot(), "wave")


@model
def robot_crouch():
    return posed(robot(), "crouch")


if __name__ == "__main__":
    pelvis()
    torso_shell()
    board_tray()
    robot()
    robot_step()
    robot_wave()
    robot_crouch()
