"""Physics checks of the MuJoCo model (tron1_sim/models/tron1.xml), without ROS:  ros2 run tron1_eval check_sim

The robot falls from 30 m with its joints held in a posture (PD), and is pushed horizontally in the air. Laws that
hold for any model, with the CoM from Pinocchio on the URDF (so the state conventions and the joint mapping between
the two models are checked too):
  1. free fall: the CoM accelerates at g;
  2. push: the CoM velocity changes by impulse / total mass;
  3. integration: position step = velocity at the end of the step x dt (semi-implicit Euler); unit quaternion;
  4. the model: MuJoCo's CoM equals Pinocchio's (mass and geometry of the conversion).
Same checks and tolerances as check_sim of tron1_ws_gazebo (2026-11-23), plus 4.
"""
import sys

import mujoco
import numpy as np

from tron1_eval.robot_model import Result, Robot, mujoco_model, report

HEIGHT = 30.0               # m, base start height: about 2 s of fall stays well above the ground
PUSH = (100.0, 0.1)         # N along world x on the base (at its CoM), s
PUSH_START = 0.5            # s
DURATION = 2.0              # s
# asymmetric posture (L != R), so that a wrong joint mapping between MuJoCo and Pinocchio changes the CoM
POSTURE = [0.1, 0.2, 0.4, 0.5, -0.05, -0.3, -0.6, 1.0]
KP, KD = 200.0, 5.0         # joint hold, N m/rad and N m s/rad


def run():
    m = mujoco_model()
    d = mujoco.MjData(m)
    robot = Robot(m)
    dt = m.opt.timestep
    base = m.body('base_Link').id
    d.qpos[2] = HEIGHT
    d.qpos[robot.mj_q] = POSTURE
    push_steps = range(round(PUSH_START / dt), round((PUSH_START + PUSH[1]) / dt))

    t, pos, quat, vel, vcom, com_err = [], [], [], [], [], []
    for k in range(round(DURATION / dt)):
        d.ctrl[:] = KP * (np.asarray(POSTURE) - d.qpos[robot.mj_q]) - KD * d.qvel[robot.mj_v]
        d.xfrc_applied[base, 0] = PUSH[0] if k in push_steps else 0.0
        mujoco.mj_step(m, d)
        robot.set_state(d.qpos, d.qvel)
        mujoco.mj_kinematics(m, d)          # subtree CoM of the new positions (mj_step left that of the old ones)
        mujoco.mj_comPos(m, d)
        c, vc = robot.com()
        t.append((k + 1) * dt)
        pos.append(d.qpos[0:3].copy())
        quat.append(d.qpos[3:7].copy())
        vel.append(d.qvel[0:3].copy())
        vcom.append(vc)
        com_err.append(np.linalg.norm(d.subtree_com[base] - c))
    t, pos, quat, vel, vcom = map(np.array, (t, pos, quat, vel, vcom))

    before = t < PUSH_START
    after = t > PUSH_START + PUSH[1] + 0.02
    step_err = np.abs(np.diff(pos, axis=0) / dt - vel[1:]).max()
    results = [
        Result('free fall CoM acceleration z [m/s^2]', np.polyfit(t, vcom[:, 2], 1)[0], -9.81, 0.05),
        Result('push CoM velocity change x [m/s]', vcom[after, 0].mean() - vcom[before, 0].mean(),
               PUSH[0] * PUSH[1] / robot.mass, 0.005),
        Result('max |position step / dt - linear velocity| [m/s]', step_err, 0.0, 0.02),
        Result('max | |quat| - 1 |', np.abs(np.linalg.norm(quat, axis=1) - 1).max(), 0.0, 1e-6),
        Result('total mass MuJoCo - URDF [kg]', sum(m.body_mass) - robot.mass, 0.0, 1e-9),
        Result('max |CoM MuJoCo - Pinocchio| [m]', max(com_err), 0.0, 1e-6),
    ]
    info = [f'{len(t)} steps of {dt * 1e3:g} ms, mass {robot.mass:.3f} kg, final base z {pos[-1, 2]:.2f} m']
    return results, info


def main():
    sys.exit(0 if report(*run()) else 1)
