"""Maps /hand_state (open/closed) to a stepper angle on the position controller.

'none' (hand left the frame) intentionally holds the last commanded angle.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


class GestureToAngleNode(Node):

    def __init__(self):
        super().__init__('gesture_to_angle')
        self.declare_parameter('open_angle_deg', 90.0)
        self.declare_parameter('closed_angle_deg', 0.0)
        self.declare_parameter('command_topic', '/position_controller/commands')
        command_topic = str(self.get_parameter('command_topic').value)

        self.publisher = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.subscription = self.create_subscription(
            String, 'hand_state', self.on_hand_state, 10)
        self.last_sent_state = None
        self.get_logger().info(
            f'open -> {self.get_parameter("open_angle_deg").value} deg, '
            f'closed -> {self.get_parameter("closed_angle_deg").value} deg')

    def on_hand_state(self, message):
        state = message.data
        if state not in ('open', 'closed') or state == self.last_sent_state:
            return
        parameter_name = 'open_angle_deg' if state == 'open' else 'closed_angle_deg'
        angle_deg = float(self.get_parameter(parameter_name).value)

        command = Float64MultiArray()
        command.data = [math.radians(angle_deg)]
        self.publisher.publish(command)
        self.last_sent_state = state
        self.get_logger().info(f'palm {state} -> commanding {angle_deg:.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = GestureToAngleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
