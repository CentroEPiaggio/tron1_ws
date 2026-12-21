"""Wheel-contact check of the MuJoCo model, without ROS:  ros2 run tron1_eval check_wheels

Does the MuJoCo tyre touch the ground where the controller's model says, and roll without slip? The robot starts at
the standing equilibrium (knee bend of the balance controller) with all the joints held (PD). Then the wheels are
freed (zero torque; the legs stay held) and a small push starts the fall: with free wheels and rigid legs the robot is
a passive inverted pendulum that tips over and makes the wheels roll. For each wheel, Pinocchio gives the contact
point of the model's tyre (the lowest point of the torus in tron1_model/config/tron1.yaml, as the controller) from
the MuJoCo state. From the release until the robot has tilted FALLEN_TILT:
  1. the contact point must be at the ground (a MuJoCo tyre that does not match the model shows up here);
  2. the contact point must not slide.
Same procedure and limits as check_wheels of tron1_ws_gazebo (2026-11-23).
"""
import math
import sys

import mujoco
import numpy as np

from tron1_eval.robot_model import Result, Robot, model_tyres, mujoco_model, report, standing_qpos
from tron1_sim.mjcf import JOINTS

KNEE_BEND = 0.4             # rad, standing posture of the balance controller (balance_controller.yaml)
STAND = 1.0                 # s standing with all the joints held, before the wheels are freed
PUSH = (10.0, 0.1)          # N along world x on the base, s
FALLEN_TILT = math.radians(30.0)
TIMEOUT = 10.0              # s of simulation after the release
CONTACT_TOL = 0.5e-3        # m, mean contact height (the worst may be twice)
SLIP_TOL = (0.02, 0.01)     # m/s, along and across the rolling direction
KP, KD = 1e4, 20.0          # joint hold, N m/rad and N m s/rad: stiff, so the legs are rigid (sag < 2 mrad)
WHEELS = [i for i, n in enumerate(JOINTS) if n.startswith('wheel')]


def run():
    m = mujoco_model()
    d = mujoco.MjData(m)
    robot = Robot(m)
    dt = m.opt.timestep
    base = m.body('base_Link').id
    d.qpos[:] = standing_qpos(robot, m, KNEE_BEND)
    d.qpos[2] += 0.001                                  # 1 mm above the ground, as the Gazebo spawn
    hold = d.qpos[robot.mj_q].copy()
    gains = np.full(len(JOINTS), KP)
    release = round(STAND / dt)
    push_steps = range(release, release + round(PUSH[1] / dt))

    rows = []    # t, tilt, then per wheel: contact z, slip along, slip across
    for k in range(release + round(TIMEOUT / dt)):
        if k == release:
            gains[WHEELS] = 0.0                         # wheels free, legs held
        d.ctrl[:] = gains * (hold - d.qpos[robot.mj_q]) - KD * (gains > 0) * d.qvel[robot.mj_v]
        d.xfrc_applied[base, 0] = PUSH[0] if k in push_steps else 0.0
        mujoco.mj_step(m, d)
        robot.set_state(d.qpos, d.qvel)
        row = [(k + 1) * dt, robot.tilt()]
        for c in robot.contacts():
            row += [c.point[2], c.velocity @ c.forward, c.velocity @ np.cross([0.0, 0.0, 1.0], c.forward)]
        rows.append(row)
        if k >= release and robot.tilt() > FALLEN_TILT:
            break
    rows = np.array(rows)
    standing, rolling = rows[:release], rows[release:]

    results, info = [], []
    for w, frame in enumerate(t['frame'] for t in model_tyres()):    # the order of robot.contacts()
        z, along, across = rolling[:, 2 + 3 * w], rolling[:, 3 + 3 * w], rolling[:, 4 + 3 * w]
        results += [
            Result(f'{frame} contact point height, mean [mm]', 1e3 * z.mean(), 0.0, 1e3 * CONTACT_TOL),
            Result(f'{frame} contact point height, worst [mm]', 1e3 * z[np.abs(z).argmax()], 0.0, 2e3 * CONTACT_TOL),
            Result(f'{frame} slip along the rolling direction, max [m/s]', np.abs(along).max(), 0.0, SLIP_TOL[0]),
            Result(f'{frame} slip across, max [m/s]', np.abs(across).max(), 0.0, SLIP_TOL[1]),
        ]
        info.append(f'{frame}: standing with the wheels held, contact height {1e3 * standing[:, 2 + 3 * w].mean():+.3f} mm')
    info.append(f'tilt at the release {math.degrees(standing[-1, 1]):.2f} deg; {len(rolling)} steps from the release '
                f'until the tilt reached {math.degrees(rolling[-1, 1]):.1f} deg')
    if rolling[-1, 1] <= FALLEN_TILT:
        results.append(Result('fell within the timeout', 0.0, 1.0, 0.0))
    return results, info


def main():
    sys.exit(0 if report(*run()) else 1)
