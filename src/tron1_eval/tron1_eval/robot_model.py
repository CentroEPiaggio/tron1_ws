"""The robot for the model checks: Pinocchio on tron1_description's URDF (the reference) with the state of
tron1_sim's MuJoCo model, the model tyre (the torus of tron1_model's thunder configuration), and the standing
equilibrium."""
import math
import os
import subprocess
from collections import namedtuple

import numpy as np
import pinocchio as pin
import yaml
from ament_index_python.packages import get_package_share_directory
from tron1_sim.mjcf import JOINTS, default_model_path, load_model

Z = np.array([0.0, 0.0, 1.0])
Contact = namedtuple('Contact', 'point velocity forward')    # world axes; forward = rolling direction on the ground
Result = namedtuple('Result', 'name value expected tol')


def passed(r):
    return abs(r.value - r.expected) <= r.tol


def report(results, info=()):
    """print the table; True if every check passed"""
    for r in results:
        print(f'{"PASS" if passed(r) else "FAIL"}  {r.name}: {r.value:+.6f} (expected {r.expected:+.6f} +- {r.tol:g})')
    for line in info:
        print('      ' + line)
    return all(passed(r) for r in results)


def mujoco_model(path=None):
    return load_model(path or default_model_path())


def model_tyres():
    with open(os.path.join(get_package_share_directory('tron1_model'), 'config', 'tron1.yaml')) as f:
        return yaml.safe_load(f)['contact_builder']['wheels']


class Robot:
    """Pinocchio model of the URDF, set from a MuJoCo state (qpos, qvel of tron1_sim's model)."""

    def __init__(self, mj_model):
        xacro = os.path.join(get_package_share_directory('tron1_description'), 'urdf', 'tron1.urdf.xacro')
        urdf = subprocess.run(['xacro', xacro], check=True, capture_output=True, text=True).stdout
        self.model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        self.mass = pin.computeTotalMass(self.model)
        # joints matched by name, so that a different order in the two models shows up as an error, not silently
        joints = [self.model.joints[self.model.getJointId(n)] for n in JOINTS]
        self.pin_q, self.pin_v = [j.idx_q for j in joints], [j.idx_v for j in joints]
        self.mj_q = [mj_model.joint(n).qposadr[0] for n in JOINTS]
        self.mj_v = [mj_model.joint(n).dofadr[0] for n in JOINTS]
        self.tyres = [(self.model.getFrameId(w['frame']), np.array(w['axis'], dtype=float), w['radius'],
                       w.get('crown_radius', 0.0), w.get('offset', 0.0)) for w in model_tyres()]
        self.R = np.eye(3)

    def set_state(self, qpos, qvel):
        """MuJoCo free joint: quaternion w x y z, linear velocity in world axes, angular in base axes.
        Pinocchio free-flyer: quaternion x y z w, both velocities in base axes."""
        q, v = np.zeros(self.model.nq), np.zeros(self.model.nv)
        q[0:3], q[3:7] = qpos[0:3], qpos[[4, 5, 6, 3]]
        self.R = pin.Quaternion(qpos[3], qpos[4], qpos[5], qpos[6]).toRotationMatrix()   # constructor is (w, x, y, z)
        v[0:3], v[3:6] = self.R.T @ qvel[0:3], qvel[3:6]
        q[self.pin_q], v[self.pin_v] = qpos[self.mj_q], qvel[self.mj_v]
        pin.forwardKinematics(self.model, self.data, q, v)
        pin.updateFramePlacements(self.model, self.data)
        pin.centerOfMass(self.model, self.data, q, v)

    def com(self):
        return self.data.com[0].copy(), self.data.vcom[0].copy()

    def tilt(self):
        """angle of the base z axis from the vertical"""
        return math.acos(max(-1.0, min(1.0, self.R[2, 2])))

    def contacts(self):
        """per wheel, the lowest point of the model's torus tyre (thunder contact_builder) and its velocity"""
        out = []
        for fid, axis, radius, crown, offset in self.tyres:
            frame = self.data.oMf[fid]
            twist = pin.getFrameVelocity(self.model, self.data, fid, pin.LOCAL_WORLD_ALIGNED)
            a = frame.rotation @ axis                                   # axle in world axes
            down = -(Z - (Z @ a) * a)
            down /= np.linalg.norm(down)                                # in the wheel plane, towards the ground
            r = offset * a + (radius - crown) * down - crown * Z        # from the wheel origin to the lowest point
            forward = np.cross(a, Z)
            out.append(Contact(frame.translation + r, twist.linear + np.cross(twist.angular, r),
                               forward / np.linalg.norm(forward)))
        return out


def standing_qpos(robot, mj_model, knee_bend):
    """MuJoCo qpos of the standing equilibrium: knees at +-knee_bend, other joints 0; base height and pitch such that
    both tyres touch the ground and the CoM is above the contacts (as tron1_control's standing_equilibrium in
    tron1_ws_gazebo, here with Pinocchio)."""
    joints = np.zeros(len(JOINTS))
    joints[JOINTS.index('knee_L_Joint')], joints[JOINTS.index('knee_R_Joint')] = knee_bend, -knee_bend

    def qpos(z, pitch):
        x = mj_model.qpos0.copy()
        x[0:3] = [0.0, 0.0, z]
        x[3:7] = [math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]
        x[robot.mj_q] = joints
        return x

    def residual(x):
        robot.set_state(qpos(*x), np.zeros(mj_model.nv))
        c = [k.point for k in robot.contacts()]
        return np.array([0.5 * (c[0][2] + c[1][2]), robot.com()[0][0] - 0.5 * (c[0][0] + c[1][0])])

    x, h = np.array([0.0, 0.0]), 1e-7
    x[0] = -residual(x)[0]                                              # wheels on the ground, base level
    for _ in range(50):
        f = residual(x)
        if np.linalg.norm(f) < 1e-12:
            break
        jac = np.column_stack([(residual(x + e) - residual(x - e)) / (2 * h) for e in (np.array([h, 0.0]), np.array([0.0, h]))])
        x -= np.linalg.solve(jac, f)
    if np.linalg.norm(residual(x)) > 1e-9:
        raise RuntimeError('standing equilibrium: Newton did not converge')
    return qpos(*x)
