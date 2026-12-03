"""Run the evaluation scenarios against the controller that is currently running.

For each scenario: disable control, set the model mismatch and reset the simulator, clear the
bridge e-stop, enable control, let the robot settle, then record a bag (MCAP) while playing the
reference profile and the pushes. Output: <output_dir>/<controller>/<scenario>/{bag, meta.yaml}.
The same file, rate and command interface are used for every controller (see eval.launch.py).
"""
import os
import shutil
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger
from tron1_msgs.srv import Push

TOPICS = ['/tron1/joint_states', '/tron1/imu', '/tron1/joint_command', '/tron1/cmd_vel',
          '/tron1/sim/ground_truth', '/diagnostics']
NOMINAL = {'mass_scale': 1.0, 'com_offset': [0.0, 0.0, 0.0], 'friction_scale': 1.0, 'motor_scale': 1.0}


def to_param(name, value):
    v = ParameterValue()
    if isinstance(value, (list, tuple)):
        v.type, v.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, [float(x) for x in value]
    else:
        v.type, v.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
    return Parameter(name=name, value=v)


class Runner(Node):
    def __init__(self):
        super().__init__('tron1_scenario_runner')
        default_file = os.path.join(get_package_share_directory('tron1_eval'), 'config', 'scenarios.yaml')
        self.file = self.declare_parameter('scenarios_file', default_file).value
        self.controller = self.declare_parameter('controller', 'unknown').value
        default_out = os.path.join(os.environ.get('WORKSPACE', os.path.expanduser('~')), 'eval_results')
        self.output_dir = self.declare_parameter('output_dir', default_out).value
        self.only = self.declare_parameter('only', '').value  # run a single scenario by name

        self.cmd_pub = self.create_publisher(Twist, '/tron1/cmd_vel', 10)
        self.create_subscription(Odometry, '/tron1/sim/ground_truth', self.on_gt, 10)
        self.enable = self.create_client(SetBool, '/tron1/control/enable')
        self.sim_reset = self.create_client(Trigger, '/tron1_sim/reset')
        self.sim_push = self.create_client(Push, '/tron1_sim/push')
        self.sim_params = self.create_client(SetParameters, '/tron1_sim/set_parameters')
        self.bridge_reset = self.create_client(Trigger, '/tron1/bridge/reset')
        self.base_z = None

    def on_gt(self, msg):
        self.base_z = msg.pose.pose.position.z

    def call(self, client, request, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} not available')
        future = client.call_async(request)
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError(f'service {client.srv_name} timed out')
        return future.result()

    def send_cmd(self, vx, yaw_rate):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(yaw_rate)
        self.cmd_pub.publish(t)

    def run_scenario(self, sc, settle_time, fall_height):
        out = os.path.join(self.output_dir, self.controller, sc['name'])
        os.makedirs(out, exist_ok=True)
        self.get_logger().info(f'--- {sc["name"]} ---')

        # Fresh start with this scenario's model.
        self.call(self.enable, SetBool.Request(data=False))
        mismatch = {**NOMINAL, **sc.get('mismatch', {})}
        self.call(self.sim_params, SetParameters.Request(parameters=[to_param(k, v) for k, v in mismatch.items()]))
        self.call(self.sim_reset, Trigger.Request())
        self.call(self.bridge_reset, Trigger.Request())
        self.send_cmd(0.0, 0.0)
        self.call(self.enable, SetBool.Request(data=True))
        time.sleep(settle_time)

        # ros2 bag refuses an existing folder: a re-run replaces the previous recording.
        shutil.rmtree(os.path.join(out, 'bag'), ignore_errors=True)
        bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', os.path.join(out, 'bag')] + TOPICS,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)  # let the recorder subscribe

        profile = np.array(sc['cmd'], dtype=float)
        pushes = sorted(sc.get('pushes', []), key=lambda p: p['t'])
        push_log, fell, fall_t = [], False, None
        t0 = self.get_clock().now().nanoseconds
        while True:
            t = (self.get_clock().now().nanoseconds - t0) * 1e-9
            if t > sc['duration'] or (fell and t > fall_t + 1.0):
                break
            if sc.get('interp', 'step') == 'linear':
                vx, wz = (np.interp(t, profile[:, 0], profile[:, i]) for i in (1, 2))
            else:
                vx, wz = profile[np.searchsorted(profile[:, 0], t, side='right') - 1, 1:3]
            self.send_cmd(vx, wz)
            if pushes and t >= pushes[0]['t']:
                p = pushes.pop(0)
                req = Push.Request(duration=float(p['duration']))
                req.force.x, req.force.y, req.force.z = (float(f) for f in p['force'])
                self.sim_push.call_async(req)
                push_log.append({'t': t, 'force': p['force'], 'duration': p['duration']})
            if not fell and self.base_z is not None and self.base_z < fall_height:
                fell, fall_t = True, t
                self.get_logger().warn(f'fall at t={t:.2f} s')
            time.sleep(0.02)  # 50 Hz reference, like a joystick

        bag.send_signal(signal.SIGINT)
        bag.wait(timeout=20)
        meta = {'scenario': sc, 'controller': self.controller, 't0_ns': t0, 'pushes': push_log,
                'fell': fell, 'fall_time': fall_t}
        with open(os.path.join(out, 'meta.yaml'), 'w') as f:
            yaml.safe_dump(meta, f)

    def run(self):
        with open(self.file) as f:
            cfg = yaml.safe_load(f)
        for sc in cfg['scenarios']:
            if self.only and sc['name'] != self.only:
                continue
            self.run_scenario(sc, cfg['settle_time'], cfg['fall_height'])
        self.call(self.enable, SetBool.Request(data=False))
        self.get_logger().info(f'done: results in {os.path.join(self.output_dir, self.controller)}')


def main():
    rclpy.init()
    node = Runner()
    # Callbacks on a background executor; the scenario sequence runs in the main thread.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        node.run()
    finally:
        executor.shutdown()
        spin.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
