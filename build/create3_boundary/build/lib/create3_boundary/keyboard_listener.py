import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class KeyboardListener(Node):
    def __init__(self):
        super().__init__('create3_keyboard_listener')

        self.publisher_ = self.create_publisher(String, '/keyboard_input', 10)
        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setraw(sys.stdin.fileno())

        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info(
            'SPACE toggle manual mode | i forward | k backward | j left | l right | CTRL+C quit'
        )

    def timer_callback(self):
        if not select.select([sys.stdin], [], [], 0.0)[0]:
            return

        key = sys.stdin.read(1)
        msg = String()

        if key == ' ':
            msg.data = 'toggle_manual'
        elif key == 'i':
            msg.data = 'forward'
        elif key == 'k':
            msg.data = 'backward'
        elif key == 'j':
            msg.data = 'left'
        elif key == 'l':
            msg.data = 'right'
        elif key == '\x03':
            raise KeyboardInterrupt
        else:
            return

        self.publisher_.publish(msg)

    def destroy_node(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardListener()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
