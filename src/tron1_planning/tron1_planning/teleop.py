"""Teleop: joystick -> /tron1/cmd_vel and /tron1/body_ref, plus enable / disable / e-stop.

Works with any sensor_msgs/Joy source: a USB gamepad through the ROS `joy` node (/joy), or the
robot remote republished by the bridge (/tron1/robot_joy). Axis and button indices are
parameters (config/teleop_*.yaml in tron1_bringup). A button combo means "all pressed".
"""
import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty
from std_srvs.srv import SetBool


class Teleop(Node):
    def __init__(self):
        super().__init__('tron1_teleop')
        p = self.declare_parameter
        self.axes = {k: p(f'axis_{k}', d).value for k, d in (('vx', 1), ('vy', 0), ('yaw', 2))}
        self.scales = {k: p(f'scale_{k}', 0.5).value for k in ('vx', 'vy', 'yaw')}
        self.combo_enable = p('combo_enable', [4, 3]).value    # LimX remote: L1 + Y
        self.combo_disable = p('combo_disable', [4, 1]).value  # LimX remote: L1 + B
        self.combo_estop = p('combo_estop', [4, 2]).value      # LimX remote: L1 + X
        self.height = p('height', 0.0).value                   # body height reference, 0 = default
        joy_topic = p('joy_topic', '/joy').value

        self.cmd_pub = self.create_publisher(Twist, '/tron1/cmd_vel', 10)
        self.ref_pub = self.create_publisher(Pose, '/tron1/body_ref', 10)
        self.estop_pub = self.create_publisher(Empty, '/tron1/estop', 10)
        self.enable_cli = self.create_client(SetBool, '/tron1/control/enable')
        self.create_subscription(Joy, joy_topic, self.on_joy, 10)
        self.create_timer(0.1, self.publish_body_ref)
        self.prev = {}

    @staticmethod
    def pressed(msg, combo):
        return bool(combo) and all(b < len(msg.buttons) and msg.buttons[b] == 1 for b in combo)

    def edge(self, name, now):
        """True only on the transition from released to pressed."""
        rising = now and not self.prev.get(name, False)
        self.prev[name] = now
        return rising

    def on_joy(self, msg):
        if self.edge('estop', self.pressed(msg, self.combo_estop)):
            self.estop_pub.publish(Empty())
            self.get_logger().error('E-STOP')
        for name, combo, value in (('enable', self.combo_enable, True), ('disable', self.combo_disable, False)):
            if self.edge(name, self.pressed(msg, combo)):
                self.enable_cli.call_async(SetBool.Request(data=value))
                self.get_logger().warn('enable control' if value else 'disable control')

        def axis(k):
            i = self.axes[k]
            return max(-1.0, min(1.0, msg.axes[i])) * self.scales[k] if i < len(msg.axes) else 0.0

        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = axis('vx'), axis('vy'), axis('yaw')
        self.cmd_pub.publish(t)

    def publish_body_ref(self):
        ref = Pose()
        ref.position.z = self.height
        ref.orientation.w = 1.0
        self.ref_pub.publish(ref)


def main():
    rclpy.init()
    rclpy.spin(Teleop())


if __name__ == '__main__':
    main()
