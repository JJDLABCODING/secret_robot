# /// script
# dependencies = ["mujoco", "numpy", "glfw"]
# ///
"""The robot live in a MuJoCo window. Keys 1-5 start a motion, arrows push it, Enter stands it up again."""
import time

import mujoco
import mujoco.viewer
import numpy as np

import basic_tests as B

MOTIONS = {ord("1"): B.stand, ord("2"): B.crouch_up, ord("3"): B.shift, ord("4"): B.one_leg, ord("5"): B.WALK}
PUSH = {265: (4, 0, 0), 264: (-3, 0, 0), 263: (0, 5, 0), 262: (0, -5, 0)}      # up, down, left, right: N for 0.1 s
state = dict(fn=B.stand, t0=0.0, push=None, reset=False)


def key(k):
    if k in MOTIONS:
        state.update(fn=MOTIONS[k], t0=None)
    elif k in PUSH:
        state["push"] = (None, PUSH[k])
    elif k == 257:
        state["reset"] = True


def main(seconds=None):
    m, d = B.M, mujoco.MjData(B.M)
    with mujoco.viewer.launch_passive(m, d, key_callback=key, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = (0, 0, 0.14), 0.7, 150, -12
        v.opt.geomgroup[3] = 0
        begin = time.time()
        while v.is_running() and (seconds is None or time.time() - begin < seconds):
            start = time.time()
            for _ in range(8):
                if state["reset"]:
                    mujoco.mj_resetData(m, d)
                    state.update(fn=B.stand, t0=0.0, push=None, reset=False)
                if state["t0"] is None:
                    state["t0"] = d.time
                d.ctrl[:] = 0
                for n, a in state["fn"](d.time - state["t0"]).items():
                    d.ctrl[B.ACT[n]] = np.deg2rad(a)
                d.xfrc_applied[B.BASE] = 0
                if state["push"]:
                    t, f = state["push"]
                    t = d.time if t is None else t
                    state["push"] = (t, f) if d.time < t + 0.1 else None
                    d.xfrc_applied[B.BASE, :3] = f
                mujoco.mj_step(m, d)
            v.sync()
            time.sleep(max(0, 8 * m.opt.timestep - (time.time() - start)))
    print("closed; torso height", round(float(d.xpos[B.BASE][2]), 3), "tilt ok", d.xmat[B.BASE].reshape(3, 3)[2, 2] > 0.9)


if __name__ == "__main__":
    import sys
    main(float(sys.argv[1]) if len(sys.argv) > 1 else None)
