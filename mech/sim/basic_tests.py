# /// script
# dependencies = ["mujoco", "numpy", "imageio[ffmpeg]", "pillow", "glfw"]
# ///
"""Basic checks of the robot in MuJoCo, joints on fixed position targets (no balance feedback):
stand, crouch and stand up, shift weight, lift one foot, walk, pushes. Run: cad run sim/basic_tests.py [--video]
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

from gait import ARMS_END, FlowWalk, Walk, arms_only

HERE = Path(__file__).parent
M = mujoco.MjModel.from_xml_path(str(HERE / "scene.xml"))
LEG = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
ACT = {M.actuator(i).name: i for i in range(M.nu)}
BASE = 1
KGCM = 1 / 0.0980665
ARM = ("shoulder_pitch", "shoulder_roll", "elbow")
RATED = 5.0                                   # kgf.cm, STS3215 at 7.4 V


def smooth(t, a, b):
    x = np.clip((t - a) / (b - a), 0, 1)
    return x * x * (3 - 2 * x)


def both(**j):
    return {p + k: v for k, v in j.items() for p in ("l_", "r_")}


def lean(deg):
    """Body moved over the left foot, soles flat."""
    return {"l_hip_roll": -deg, "l_ankle_roll": deg, "r_hip_roll": deg, "r_ankle_roll": -deg}


def stand(t):
    return {}


def crouch_up(t):
    k = smooth(t, 0.5, 2.0) - smooth(t, 2.5, 4.0)
    return both(hip_pitch=50 * k, knee=100 * k, ankle_pitch=50 * k)


def shift(t, deg=8):
    k = smooth(t, 0.5, 1.5) - 2 * smooth(t, 2, 3.5) + smooth(t, 4, 5)
    return lean(deg * k)


def one_leg(t, deg=12.0, lift=35):
    k, u = smooth(t, 0.5, 2) - smooth(t, 5, 6.5), smooth(t, 2.5, 3.2) - smooth(t, 4.2, 4.8)
    c = lean(deg * k)
    c.update({"r_hip_pitch": lift * u, "r_knee": 2 * lift * u, "r_ankle_pitch": lift * u})
    return c


def caption(img, title, t, tilt, note=""):
    from PIL import Image, ImageDraw, ImageFont
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)
    big, small = (ImageFont.truetype("C:/Windows/Fonts/malgunbd.ttf", n) for n in (26, 18))
    dr.text((18, 12), title, font=big, fill="white", stroke_width=2, stroke_fill="black")
    dr.text((18, 48), f"{t:4.1f}초   몸 기울기 {tilt:4.1f}°   {note}", font=small, fill="white", stroke_width=2, stroke_fill="black")
    return np.asarray(im)


WALK, SLOW_WALK = FlowWalk(), Walk()


def run(target, seconds, push=None, frames=None, fps=30, title=""):
    d = mujoco.MjData(M)
    mujoco.mj_forward(M, d)
    rend = mujoco.Renderer(M, 600, 800) if frames is not None else None
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (0, 0, 0.14), 0.62, 150, -10
    log = dict(tilt=[], tau=[], clear=[], com=[], z=[])
    soles = [M.geom("l_sole").id, M.geom("r_sole").id]
    n = int(seconds / M.opt.timestep)
    for i in range(n):
        d.ctrl[:] = 0
        for k, v in target(d.time).items():
            d.ctrl[ACT[k]] = np.deg2rad(v)
        d.xfrc_applied[BASE] = 0
        if push and push[0] <= d.time < push[0] + push[1]:
            d.xfrc_applied[BASE, :3] = push[2]
        mujoco.mj_step(M, d)
        # torque the gear train delivers: position loop less the motor's speed loss
        tau = d.actuator_force - np.array([M.dof_damping[M.jnt_dofadr[M.actuator_trnid[a, 0]]] * d.qvel[M.jnt_dofadr[M.actuator_trnid[a, 0]]] for a in range(M.nu)])
        up = d.xmat[BASE].reshape(3, 3)[2, 2] / UP0
        log["tilt"].append(np.rad2deg(np.arccos(np.clip(up, -1, 1))))
        log["tau"].append(tau * KGCM)
        log["com"].append(d.subtree_com[0].copy())
        log["clear"].append([d.geom_xpos[g][2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ M.geom_size[g] for g in soles])
        if rend and i % round(1 / fps / M.opt.timestep) == 0:
            cam.lookat[0] = d.subtree_com[0][0]
            rend.update_scene(d, cam)
            pushing = push and push[0] <= d.time < push[0] + 0.4
            frames.append(caption(rend.render(), title, d.time, log["tilt"][-1], f"← 밀기 {np.linalg.norm(push[2]):.0f}N" if pushing else ""))
    if rend:
        rend.close()
    return {k: np.array(v) for k, v in log.items()}, d


_d = mujoco.MjData(M)
mujoco.mj_forward(M, _d)
UP0 = _d.xmat[BASE].reshape(3, 3)[2, 2]
assert UP0 > 0.99, "the torso's frame is not upright"


def report(name, log):
    a = np.abs(log["tau"])
    leg = {}
    for j in LEG:
        c = a[:, [ACT["l_" + j], ACT["r_" + j]]]
        leg[j] = (c.max(), np.sqrt((c ** 2).mean(0)).max())
    fell = log["tilt"].max() > 45
    print(f"\n[{name}] {'FELL' if fell else 'ok'}  max tilt {log['tilt'].max():.1f} deg, end {log['tilt'][-1]:.1f} deg")
    print("  torque kgf.cm peak/rms: " + "  ".join(f"{j} {p:.1f}/{r:.1f}{' >rated' if r > RATED else ''}" for j, (p, r) in leg.items()))
    if a[:, [ACT["l_" + j] for j in ARM]].max() > 0.6:
        c = {j: a[:, [ACT["l_" + j], ACT["r_" + j]]] for j in ARM}
        print("  arm torque (rated 1.5, stall 4.5): " + "  ".join(f"{j} {v.max():.2f}/{np.sqrt((v ** 2).mean(0)).max():.2f}" for j, v in c.items()))
    return fell


if __name__ == "__main__":
    video = "--video" in sys.argv
    mass = M.body_subtreemass[0]
    com = _d.subtree_com[0]
    f = [(_d.geom_xpos[M.geom(g).id], M.geom_size[M.geom(g).id]) for g in ("l_sole", "r_sole")]
    print(f"mass {mass:.3f} kg, centre of mass x {com[0]*1000:.1f} y {com[1]*1000:.1f} z {com[2]*1000:.1f} mm")
    print(f"feet reach x {1000*(f[0][0][0]-f[0][1][0]):.0f}..{1000*(f[0][0][0]+f[0][1][0]):.0f} mm")
    clips = []
    for name, title, fn, sec, push in (
            ("stand", "1. 가만히 서 있기", stand, 4, None), ("crouch_and_up", "2. 웅크렸다 일어서기", crouch_up, 5, None),
            ("shift_weight", "3. 좌우로 체중 옮기기", shift, 6, None), ("one_leg", "4. 왼발로 서서 오른발 들기", one_leg, 7, None),
            ("walk", "5. 부드럽게 이어서 10걸음 걷기", WALK, WALK.end + 0.8, None),
            ("arms", "6. 팔만 움직이기", arms_only, ARMS_END, None),
            ("push_ok", "7. 앞으로 밀기: 버팀", stand, 3, (0.8, 0.1, (5, 0, 0))), ("push_fall", "8. 더 세게 밀기: 넘어짐", stand, 3, (0.8, 0.1, (10, 0, 0)))):
        fr = [] if video else None
        log, d = run(fn, sec, push=push, frames=fr, title=title)
        report(name, log)
        if name == "one_leg":
            t = np.arange(len(log["clear"])) * M.opt.timestep
            w = (t > 3.4) & (t < 4.1)
            print(f"  right foot clearance while lifted: {1000*log['clear'][w, 1].min():.1f} mm")
        if name == "walk":
            x = 1000 * (d.geom_xpos[M.geom("l_sole").id] - _d.geom_xpos[M.geom("l_sole").id])
            print(f"  walked {x[0]:.0f} mm (asked {WALK.final:.0f}), drifted {x[1]:.0f} mm sideways, in {WALK.end:.1f} s")
        if name == "shift_weight":
            print(f"  centre of mass moved y {1000*log['com'][:,1].min():.1f}..{1000*log['com'][:,1].max():.1f} mm")
        clips.append((name, fr))
    print("\n[pushes for 0.1 s at the torso, standing still: largest that does not topple it]")
    for label, u in () if video else (("forward", (1, 0, 0)), ("backward", (-1, 0, 0)), ("sideways", (0, 1, 0))):
        best = 0
        for F in np.arange(1, 25, 1.0):
            log, _ = run(stand, 2.5, push=(0.5, 0.1, F * np.array(u)))
            if log["tilt"].max() > 45:
                break
            best = F
        print(f"  {label}: {best:.0f} N ({best*0.1:.1f} N.s)")
    if video:
        import imageio.v2 as iio
        out = HERE / "videos"
        out.mkdir(exist_ok=True)
        for name, fr in clips + [("all_tests", [f for _, fr in clips for f in fr])]:
            iio.mimwrite(out / f"{name}.mp4", fr, fps=30, macro_block_size=8, codec="libx264", pixelformat="yuv420p")
            print("wrote", out / f"{name}.mp4", len(fr) / 30, "s")
