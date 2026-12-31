"""Foot placement to joint angles, and a slow walk: the body goes over one foot, the other steps.

Lengths in mm, angles in degrees. Pelvis frame: x forward, y left; the soles stay flat and the torso upright.
"""
import numpy as np

LINK, ROLL_UP, DROP = 55.0, 12.0, 35.0     # thigh = shin; hip roll above hip pitch; ankle pitch above ankle roll
HIP_Y, ROLL_IN = 28.0, 11.0                # hip to midline; ankle roll axis inside the hip's plane
FULL = 157.0                               # hip roll axis to ankle roll axis, leg straight


def leg(side, x, y, z):
    """Joint angles that put a foot x ahead, y further out and z up from where it is as built (pelvis fixed)."""
    out, down = y - ROLL_IN, FULL - z                       # ankle roll axis from the hip roll axis
    along = np.sqrt(max(out ** 2 + down ** 2 - ROLL_IN ** 2, 1))
    roll = np.arctan2(out, down) + np.arctan2(ROLL_IN, along)
    h = along - ROLL_UP - DROP                              # hip pitch to ankle pitch, in the leg's plane
    dist = min(np.hypot(x, h), 2 * LINK - 0.01)
    bend = np.arccos(dist / (2 * LINK))
    aim = np.arctan2(x, h)
    hip, knee = aim + bend, 2 * bend
    p = "l_" if side > 0 else "r_"
    v = np.rad2deg
    return {p + "hip_roll": v(roll), p + "hip_pitch": v(hip), p + "knee": v(knee), p + "ankle_pitch": v(knee - hip),
            p + "ankle_roll": -v(roll)}


def ease(u):
    u = np.clip(u, 0, 1)
    return u * u * u * (10 - 15 * u + 6 * u * u)


class Walk:
    """steps: how many; stride: foot travel per step (the first and last are half)."""

    def __init__(self, steps=8, stride=30.0, sway=26.0, height=12.0, crouch=10.0, wide=3.0, ahead=5.0,
                 t_shift=0.7, t_swing=0.5, sag=2.5, start=1.0):
        self.__dict__.update(locals())
        self.plan = []                                      # (stance side, swing from x, swing to x, body x from, to)
        feet = {1: 0.0, -1: 0.0}
        side, body = -1, 0.0                                # right foot steps first
        for i in range(steps):
            to = feet[-side] + (0 if i == steps - 1 else stride / 2)
            self.plan.append((-side, side, feet[side], to, body, feet[-side]))
            body = feet[-side]
            feet[side] = to
            side = -side
        self.final = feet[1]
        self.end = start + steps * (t_shift + t_swing) + t_shift

    def __call__(self, t):
        T = self.t_shift + self.t_swing
        feet = {1: [0.0, 0.0], -1: [0.0, 0.0]}
        lower = self.crouch * ease(t / (0.7 * self.start))
        k, u = divmod(t - self.start, T)
        k = int(k)
        bx = by = lift_side = 0.0
        load = 0.0
        if t < self.start:
            pass
        elif k < self.steps:
            for st, sw, a, b, b0, b1 in self.plan[:k]:
                feet[sw][0] = b
            st, sw, a, b, b0, b1 = self.plan[k]
            prev = self.plan[k - 1][0] * self.sway if k else 0.0
            s = ease(u / self.t_shift)
            by = prev + (st * self.sway - prev) * s
            bx = b0 + (b1 - b0) * s
            w = (u - self.t_shift) / self.t_swing
            if w > 0:
                feet[sw] = [a + (b - a) * ease(w), self.height * np.sin(np.pi * np.clip(w, 0, 1)) ** 2]
                load = st * np.sin(np.pi * np.clip(w, 0, 1)) ** 2
        else:
            feet[1][0] = feet[-1][0] = self.final
            s = ease((t - self.start - self.steps * T) / self.t_shift)
            by = self.plan[-1][0] * self.sway * (1 - s)
            bx = self.plan[-1][5] + (self.final - self.plan[-1][5]) * s
        ahead = self.ahead * ease(t / (0.7 * self.start))
        q = {}
        for side in (1, -1):
            x, z = feet[side]
            wide = self.wide * ease(t / (0.7 * self.start))
            q.update(leg(side, x - bx - ahead, wide - side * by, z + lower))
        # the standing hip and ankle sag under the body when it stands on one foot: command a little more
        if load:
            p = "l_" if load > 0 else "r_"
            q[p + "hip_roll"] += self.sag * abs(load)
        a = 0.35 * (feet[1][0] - feet[-1][0])               # arms swing against the legs
        q["l_shoulder_pitch"], q["r_shoulder_pitch"], q["l_elbow"], q["r_elbow"] = -a, a, 15, 15
        return q


def stand_pose(ahead=5.0):
    return {**leg(1, -ahead, 0, 0.3), **leg(-1, -ahead, 0, 0.3)}
