"""The robot for MuJoCo: collision shapes, servo dynamics, sensors. Writes mech/sim/robot.xml.

Servos are DC motors behind a position loop. Torque = kp * error, clipped at stall; the joint's damping is
stall / no-load speed, so a joint at no-load speed has no torque left: the datasheet's speed-torque line.
From datasheets: stall, no-load speed. Assumed until measured on a servo: kp, armature, frictionloss.
"""
import mujoco
import numpy as np
from cad.mujoco import collisions, fit, parts, save, spec

from leg import FOOT, T
from robot import HIP_Y, robot

#          stall Nm, no-load rad/s, kp Nm/rad, armature kg m2, friction Nm
LEG_SERVO = (1.90, 5.4, 18.0, 0.02, 0.05)       # STS3215 at 7.4 V
ARM_SERVO = (0.44, 11.6, 4.0, 0.002, 0.015)     # STS3032 at 6 V
LEG_JOINTS = [s + j for s in ("l_", "r_") for j in ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
ARM_JOINTS = [s + j for s in ("l_", "r_") for j in ("shoulder_pitch", "shoulder_roll", "elbow")] + ["head_yaw", "head_pitch"]


def robot_mujoco() -> mujoco.MjSpec:
    s = spec(robot())
    for g in list(s.geoms):
        if g.classname.name == "collision" or g.group == 3:
            s.delete(g)
    # floor contact only for the body's outside; feet also meet each other
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)

    def world_box(body, name, lo, hi, con, aff, friction=0.8):
        """A box given in the as-built world frame, mm, fixed to a body."""
        lo, hi = np.array(lo) / 1000, np.array(hi) / 1000
        b = m.body(body).id
        R = d.xmat[b].reshape(3, 3)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.T.flatten())
        s.body(body).add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=(hi - lo) / 2, pos=R.T @ ((lo + hi) / 2 - d.xpos[b]),
                              quat=q, contype=con, conaffinity=aff, group=3, mass=0, friction=[friction, 0.005, 0.0001])

    x0, x1, y0, y1 = FOOT
    names = [m.body(i).name for i in range(m.nbody)]
    root = names[1]
    for side, pre in ((1, "l_"), (-1, "r_")):
        a, b = sorted((side * (HIP_Y + y0), side * (HIP_Y + y1)))
        foot = next(n for n in names if n.endswith(pre + "foot_link"))
        world_box(foot, pre + "sole", (x0, a, 0), (x1, b, T), 2, 3)
    world_box(root, "torso_box", (-60, -60, 130), (45, 60, 245), 0, 1, 0.4)
    world_box(next(n for n in names if n.endswith("head_link")), "head_box", (-40, -40, 257), (34, 40, 296), 0, 1, 0.4)

    for joints, (stall, speed, kp, arm, fric) in ((LEG_JOINTS, LEG_SERVO), (ARM_JOINTS, ARM_SERVO)):
        for name in joints:
            j = s.joint(name)
            j.damping, j.armature, j.frictionloss = [stall / speed, 0, 0], arm, fric
            a = s.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=kp, inheritrange=True)
            a.forcerange = [-stall, stall]
    imu = s.body(root).add_site(name="imu", pos=[0, 0, 0])
    for kind, n in ((mujoco.mjtSensor.mjSENS_GYRO, "gyro"), (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "accel"),
                    (mujoco.mjtSensor.mjSENS_FRAMEQUAT, "orientation")):
        s.add_sensor(name=n, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=imu.name)
    return s


if __name__ == "__main__":
    save(robot_mujoco(), "sim/robot.xml")
