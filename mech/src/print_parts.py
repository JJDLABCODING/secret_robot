"""The leg's printed parts turned as they are printed, standing on z=0.
Check: cad model dfm "$ID" --process printing --technology fdm --material petg
"""
import build123d as bd
from cad import model

import leg
import robot
import upper


def lay(shape, turn):
    p = bd.Rot(*turn) * shape
    return bd.Pos(0, 0, -p.bounding_box().min.Z) * p


@model
def print_link_outer():
    return lay(leg.link_outer().shape, (-90, 0, 0))


@model
def print_link_inner():
    return lay(leg.link_inner().shape, (90, 0, 0))


@model
def print_hip_bracket():
    return lay(leg.hip_bracket().shape, (180, 0, 0))


@model
def print_ankle_yoke():
    return lay(leg.ankle_yoke().shape, (180, 0, 0))


@model
def print_foot():
    return lay(leg.foot().shape, (0, 0, 0))


@model
def print_pelvis():
    return lay(robot.pelvis().shape, (180, 0, 0))


@model
def print_board_tray():
    return lay(robot.board_tray().shape, (0, 0, 0))


@model
def print_neck_frame():
    return lay(upper.neck_frame().shape, (180, 0, 0))


@model
def print_head_base():
    return lay(upper.head_base().shape, (0, 0, 0))


@model
def print_head_dome():
    return lay(upper.head_dome().shape, (0, 0, 0))


@model
def print_shoulder_mount():
    return lay(upper.shoulder_mount().shape, (0, 0, 0))


@model
def print_shoulder_bracket():
    return lay(upper.shoulder_bracket().shape, (90, 0, 0))


@model
def print_upper_arm():
    return lay(upper.upper_arm().shape, (0, -90, 0))


@model
def print_forearm():
    return lay(upper.forearm().shape, (-90, 0, 0))


# --- the right side: mirrored ---
def right(shape):
    return bd.mirror(shape, about=bd.Plane.YZ)


@model
def print_link_outer_right():
    return right(print_link_outer().shape)


@model
def print_link_inner_right():
    return right(print_link_inner().shape)


@model
def print_hip_bracket_right():
    return right(print_hip_bracket().shape)


@model
def print_ankle_yoke_right():
    return right(print_ankle_yoke().shape)


@model
def print_foot_right():
    return right(print_foot().shape)


@model
def print_shoulder_mount_right():
    return right(print_shoulder_mount().shape)


@model
def print_shoulder_bracket_right():
    return right(print_shoulder_bracket().shape)


@model
def print_upper_arm_right():
    return right(print_upper_arm().shape)


@model
def print_forearm_right():
    return right(print_forearm().shape)


if __name__ == "__main__":
    for part in (print_link_outer, print_link_inner, print_hip_bracket, print_ankle_yoke, print_foot, print_pelvis, print_board_tray,
                 print_neck_frame, print_head_base, print_head_dome, print_shoulder_mount, print_shoulder_bracket,
                 print_upper_arm, print_forearm,
                 print_link_outer_right, print_link_inner_right, print_hip_bracket_right, print_ankle_yoke_right,
                 print_foot_right, print_shoulder_mount_right, print_shoulder_bracket_right, print_upper_arm_right,
                 print_forearm_right):
        part()
