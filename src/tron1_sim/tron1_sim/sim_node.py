"""tron1_sim node: runs MujocoSim and exposes the evaluation hooks to ROS.

The robot side of the simulator (state, IMU, commands) goes through limxsdk only, exactly
like the real robot, so the bridge cannot tell the difference. ROS is used only for:
  ~/reset (std_srvs/Trigger)  apply the mismatch parameters below, then reset the robot
  ~/push  (tron1_msgs/Push)   push the base
  /tron1/sim/ground_truth     nav_msgs/Odometry, base pose (world) and twist (body frame)
Model mismatch parameters (applied on reset): mass_scale, com_offset, friction_scale, motor_scale.
"""
import os
import threading

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from tron1_msgs.srv import Push

from tron1_sim.mujoco_sim import MujocoSim


class SimNode(Node):
    def __init__(self):
        super().__init__('tron1_sim')
        default_model = os.path.join(get_package_share_directory('robot_description'),
                                     'pointfoot', 'WF_TRON1A', 'xml', 'robot.xml')
        robot_type = self.declare_parameter('robot_type', 'WF_TRON1A').value
        model_path = self.declare_parameter('model_path', default_model).value
        viewer = self.declare_parameter('viewer', True).value
        gt_rate = self.declare_parameter('ground_truth_rate', 200.0).value
        self.declare_parameter('mass_scale', 1.0)
        self.declare_parameter('com_offset', [0.0, 0.0, 0.0])
        self.declare_parameter('friction_scale', 1.0)
        self.declare_parameter('motor_scale', 1.0)

        # limxsdk reads ROBOT_TYPE from the environment (see docs/sdk_notes.md).
        os.environ.setdefault('ROBOT_TYPE', robot_type)
        from limxsdk.robot.Robot import Robot
        from limxsdk.robot.RobotType import RobotType
        robot = Robot(RobotType.PointFoot, True)  # True: simulator side of the SDK
        if not robot.init('127.0.0.1'):
            raise RuntimeError('limxsdk init failed')

        self.sim = MujocoSim(model_path, robot, viewer)
        self.apply_mismatch()
        self.get_logger().info(f'Simulating {model_path}')

        self.gt_pub = self.create_publisher(Odometry, '/tron1/sim/ground_truth', 10)
        self.create_timer(1.0 / gt_rate, self.publish_ground_truth)
        self.create_service(Trigger, '~/reset', self.on_reset)
        self.create_service(Push, '~/push', self.on_push)

    def apply_mismatch(self):
        p = {name: self.get_parameter(name).value
             for name in ('mass_scale', 'com_offset', 'friction_scale', 'motor_scale')}
        self.sim.set_mismatch(**p)
        return p

    def on_reset(self, _req, res):
        p = self.apply_mismatch()
        self.sim.reset()
        res.success = True
        res.message = f'reset with {p}'
        self.get_logger().info(res.message)
        return res

    def on_push(self, req, res):
        f = req.force
        self.sim.push([f.x, f.y, f.z], req.duration)
        self.get_logger().info(f'push [{f.x:.0f}, {f.y:.0f}, {f.z:.0f}] N for {req.duration:.2f} s')
        res.success = True
        return res

    def publish_ground_truth(self):
        pos, quat, lin, ang = self.sim.ground_truth()
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = 'base_Link'
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = pos
        o.w, o.x, o.y, o.z = quat
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = lin
        w.x, w.y, w.z = ang
        self.gt_pub.publish(msg)


def main():
    rclpy.init()
    node = SimNode()
    # ROS callbacks on a background executor; the physics loop (and the viewer) in the main thread.
    # The loop stops when ROS shuts down (Ctrl-C, launch shutdown) or the viewer is closed.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    stop = threading.Event()
    rclpy.get_default_context().on_shutdown(stop.set)
    try:
        node.sim.run(stop)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
