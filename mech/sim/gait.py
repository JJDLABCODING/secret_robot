"""Foot placement to joint angles, and two walks: FlowWalk, which never stops, and Walk, one foot at a time with a stop.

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
                 t_shift=0.7, t_swing=0.5, sag=2.5, start=1.0, arms=25.0):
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
        a = self.arms * (feet[1][0] - feet[-1][0]) / (self.stride / 2)     # arms swing against the legs
        e = 20 * ease(t / (0.7 * self.start))
        q["l_shoulder_pitch"], q["r_shoulder_pitch"] = -a, a
        q["l_elbow"], q["r_elbow"] = e + max(0, -a) * 0.6, e + max(0, a) * 0.6
        return q


class FlowWalk:
    """A walk without stops. The body's path is solved from where the weight must press on the floor
    (c - h/g c'' = p, the inverted pendulum), so it keeps moving while the feet step under it.

    step: how far each foot lands ahead of the other; sway: how far to the side the weight goes over each foot.
    """

    DT = 0.002

    def __init__(self, steps=10, step=30.0, sway=24.0, height=10.0, crouch=10.0, wide=3.0, ahead=5.0, t_swing=0.5,
                 t_both=0.25, t_first=0.6, sag=2.5, start=1.0, arms=25.0, com=0.16):
        self.__dict__.update(locals())
        T = t_swing + t_both
        self.end = start + t_first + steps * T + 0.6
        t = self.t = np.arange(0, self.end + 0.5, self.DT)
        x = {1: 0.0, -1: 0.0}
        feet = {s: [np.zeros_like(t), np.zeros_like(t)] for s in (1, -1)}
        kt, kx, side = [0, start + 0.3 * t_first], [0.0, 0.0], -1       # right foot steps first
        py, prev, arm_t, arm_v = np.zeros_like(t), 0.0, [0, start + t_first / 2], [0.0, 0.0]
        for i in range(steps):
            a = start + t_first + i * T                                 # this foot leaves the floor
            shift = t_first if i == 0 else t_both
            py += (-side * sway - prev) * ease((t - a + shift) / shift)
            prev = -side * sway
            kt.append(a + t_swing / 2)
            kx.append(x[-side])
            to = x[-side] + (0 if i == steps - 1 else step)
            u = (t - a) / t_swing
            feet[side][0] += (to - x[side]) * ease(u)
            feet[side][1] += height * np.sin(np.pi * np.clip(u, 0, 1)) ** 2
            x[side] = to
            arm_t.append(a + t_swing + t_both / 2)
            arm_v.append((x[1] - x[-1]) / step)
            side = -side
        stop = start + t_first + steps * T - t_both
        py -= prev * ease((t - stop) / 0.6)
        self.final = x[1]
        kt += [stop + 0.3, t[-1]]
        kx += [self.final] * 2
        self.feet, self.bx, self.by = feet, self._body(np.interp(t, kt, kx)), self._body(py)
        self.load = py / sway                                           # +1: all weight on the left foot
        k = np.clip(np.searchsorted(arm_t, t, "right") - 1, 0, len(arm_t) - 2)
        at, av = np.array(arm_t), np.array(arm_v)
        w = np.clip((t - at[k]) / (at[k + 1] - at[k]), 0, 1)
        self.swing = av[k] + (av[k + 1] - av[k]) * (1 - np.cos(np.pi * w)) / 2
        self.table = [self._pose(i) for i in range(len(t))]

    def _body(self, p):
        """Solve c - (h/g) c'' = p over the whole walk, at rest at both ends."""
        r = self.com / 9.81 / self.DT ** 2
        n, b, c = len(p), 1 + 2 * r, p.copy()
        g = np.zeros(n)
        for i in range(1, n - 1):
            m = b - r * g[i - 1]
            g[i], c[i] = r / m, (p[i] + r * c[i - 1]) / m
        for i in range(n - 2, 0, -1):
            c[i] += g[i] * c[i + 1]
        return c

    def _pose(self, i):
        on = ease(self.t[i] / (0.7 * self.start))
        q = {}
        for side in (1, -1):
            x, z = self.feet[side][0][i], self.feet[side][1][i]
            q.update(leg(side, x - self.bx[i] - self.ahead * on, self.wide * on - side * self.by[i], z + self.crouch * on))
        # the standing hip sags under the body on one foot: command a little more
        load = self.load[i]
        q["l_hip_roll"] += self.sag * max(load, 0) ** 2
        q["r_hip_roll"] += self.sag * max(-load, 0) ** 2
        a = self.arms * self.swing[i]                                   # arms swing against the legs
        q["l_shoulder_pitch"], q["r_shoulder_pitch"] = -a, a
        q["l_elbow"], q["r_elbow"] = on * 20 + 0.3 * (abs(self.swing[i]) * self.arms - a), on * 20 + 0.3 * (abs(self.swing[i]) * self.arms + a)
        return q

    def __call__(self, t):
        return self.table[min(max(int(t / self.DT + 0.5), 0), len(self.table) - 1)]


def stand_pose(ahead=5.0):
    return {**leg(1, -ahead, 0, 0.3), **leg(-1, -ahead, 0, 0.3)}


def arms_only(t):
    """Both forward, both out, raise the left hand and wave it, then swing them against each other. The legs hold still."""
    def on(a, b, rise=0.7):
        return ease((t - a) / rise) - ease((t - b) / rise)

    front, out, wave, swing = on(0.5, 2.0), on(3.2, 4.7), on(5.9, 9.4), on(10.6, 14.0)
    beat = np.sin(2 * np.pi * 1.0 * (t - 6.6)) if 6.6 < t < 9.6 else 0.0
    s = 40 * np.sin(2 * np.pi * 1.0 * (t - 10.6)) * swing
    return {"l_shoulder_pitch": 90 * front + 90 * wave + s, "r_shoulder_pitch": 90 * front - s,
            "l_shoulder_roll": 85 * out + 85 * wave, "r_shoulder_roll": 85 * out,
            "l_elbow": wave * (62 + 25 * beat) + 30 * swing, "r_elbow": 30 * swing}


ARMS_END = 15.0
