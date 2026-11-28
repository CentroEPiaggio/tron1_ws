"""MuJoCo simulation of TRON1 behind the limxsdk simulator interface.

Same behaviour as tron1-mujoco-sim/simulator.py (which it is based on): it receives RobotCmd
through limxsdk, computes the joint PD torques at the MuJoCo step rate (1 kHz), and publishes
RobotState and ImuData back. On top of that it supports what the evaluation needs:
external pushes (xfrc_applied), model mismatch, and ground-truth base state.

No ROS in this file; sim_node.py wraps it.
"""
import threading
import time

import mujoco
import numpy as np


class MujocoSim:
    # limxsdk motor order; the MJCF joints follow the same order after the free joint.
    JOINTS = ['abad_L_Joint', 'hip_L_Joint', 'knee_L_Joint', 'wheel_L_Joint',
              'abad_R_Joint', 'hip_R_Joint', 'knee_R_Joint', 'wheel_R_Joint']
    BASE = 'base_Link'

    def __init__(self, model_path, robot, viewer=True):
        """robot: limxsdk Robot created with is_sim=True and already initialised."""
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.robot = robot
        self.lock = threading.Lock()
        self.n = len(self.JOINTS)
        for i, name in enumerate(self.JOINTS):
            if self.model.joint(name).qposadr[0] != 7 + i:
                raise RuntimeError(f'MJCF joint order differs from limxsdk at {name}')

        self.base_id = self.model.body(self.BASE).id
        self.sensor = {s: self.model.sensor_adr[self.model.sensor(s).id] for s in ('quat', 'gyro', 'acc')}
        self.ctrl_range = self.model.actuator_ctrlrange.copy()

        # Nominal values, so that model mismatch is always applied relative to them.
        self.nominal = {
            'mass': self.model.body_mass[self.base_id],
            'inertia': self.model.body_inertia[self.base_id].copy(),
            'ipos': self.model.body_ipos[self.base_id].copy(),
            'friction': self.model.geom_friction[:, 0].copy(),
        }
        self.motor_scale = 1.0

        # Last command from the controller; zero gains until one arrives.
        self.cmd = {k: np.zeros(self.n) for k in ('q', 'dq', 'tau', 'Kp', 'Kd')}
        self.push_force = np.zeros(3)
        self.push_steps = 0

        import limxsdk.datatypes as datatypes
        self.state_msg = datatypes.RobotState()
        self.state_msg.q = [0.0] * self.n
        self.state_msg.dq = [0.0] * self.n
        self.state_msg.tau = [0.0] * self.n
        self.imu_msg = datatypes.ImuData()
        robot.subscribeRobotCmdForSim(self._on_cmd)

        self.viewer = None
        if viewer:
            from mujoco import viewer as mj_viewer  # needs a display, so import only when used
            self.viewer = mj_viewer.launch_passive(self.model, self.data)

    def _on_cmd(self, cmd):
        with self.lock:
            for k in self.cmd:
                self.cmd[k] = np.asarray(getattr(cmd, k), dtype=float)

    # ---- evaluation hooks (called from ROS threads) ----
    def set_mismatch(self, mass_scale=1.0, com_offset=(0.0, 0.0, 0.0), friction_scale=1.0, motor_scale=1.0):
        """Scale the base mass/inertia, shift the base CoM, scale ground friction and motor torque."""
        with self.lock:
            m = self.model
            m.body_mass[self.base_id] = self.nominal['mass'] * mass_scale
            m.body_inertia[self.base_id] = self.nominal['inertia'] * mass_scale
            m.body_ipos[self.base_id] = self.nominal['ipos'] + np.asarray(com_offset)
            m.geom_friction[:, 0] = self.nominal['friction'] * friction_scale
            self.motor_scale = motor_scale
            mujoco.mj_setConst(m, self.data)

    def reset(self):
        """Back to the initial pose of the MJCF (standing, legs straight), at rest."""
        with self.lock:
            mujoco.mj_resetData(self.model, self.data)
            self.push_steps = 0
            # Forget the last command: it was computed for the old state (e.g. a fallen robot).
            # Zero gains until the controller sends a new one.
            for k in self.cmd:
                self.cmd[k][:] = 0.0
            mujoco.mj_forward(self.model, self.data)

    def push(self, force, duration):
        """Apply a world-frame force [N] at the base CoM for `duration` seconds."""
        with self.lock:
            self.push_force = np.asarray(force, dtype=float)
            self.push_steps = int(round(duration / self.model.opt.timestep))

    def ground_truth(self):
        """Base position, orientation (w, x, y, z), linear and angular velocity in the body frame."""
        with self.lock:
            pos = self.data.qpos[0:3].copy()
            quat = self.data.qpos[3:7].copy()
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, quat)
            lin_body = rot.reshape(3, 3).T @ self.data.qvel[0:3]  # free joint: world-frame linear velocity
            ang_body = self.data.qvel[3:6].copy()                 # free joint: body-frame angular velocity
            return pos, quat, lin_body, ang_body

    # ---- simulation loop ----
    def step(self):
        with self.lock:
            d = self.data
            q = d.qpos[7:7 + self.n]
            dq = d.qvel[6:6 + self.n]
            c = self.cmd
            tau = self.motor_scale * (c['Kp'] * (c['q'] - q) + c['Kd'] * (c['dq'] - dq) + c['tau'])
            tau = np.clip(tau, self.motor_scale * self.ctrl_range[:, 0], self.motor_scale * self.ctrl_range[:, 1])
            d.ctrl[:] = tau

            d.xfrc_applied[self.base_id, :] = 0.0
            if self.push_steps > 0:
                d.xfrc_applied[self.base_id, :3] = self.push_force
                self.push_steps -= 1

            mujoco.mj_step(self.model, d)

            now = time.time_ns()
            s = self.state_msg
            s.stamp = now
            s.q = list(d.qpos[7:7 + self.n])
            s.dq = list(d.qvel[6:6 + self.n])
            s.tau = list(tau)  # applied torque (after saturation)
            imu = self.imu_msg
            imu.stamp = now
            a = self.sensor
            for i in range(4):
                imu.quat[i] = d.sensordata[a['quat'] + i]  # w, x, y, z
            for i in range(3):
                imu.gyro[i] = d.sensordata[a['gyro'] + i]
                imu.acc[i] = d.sensordata[a['acc'] + i]
        self.robot.publishRobotStateForSim(s)
        self.robot.publishImuDataForSim(imu)

    def run(self, stop):
        """Step in real time (the controllers run on wall-clock time) until stop is set."""
        from limxsdk.robot.Rate import Rate
        rate = Rate(1.0 / self.model.opt.timestep)
        k = 0
        while not stop.is_set() and (self.viewer is None or self.viewer.is_running()):
            self.step()
            if self.viewer is not None and k % 20 == 0:
                with self.lock:
                    self.viewer.sync()
            k += 1
            rate.sleep()
