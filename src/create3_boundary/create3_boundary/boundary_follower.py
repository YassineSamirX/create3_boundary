import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class Create3BoundaryFollower(Node):
    def __init__(self):
        super().__init__('create3_boundary_follower')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('keyboard_topic', '/keyboard_input')
        self.declare_parameter('control_period', 0.05)
        self.declare_parameter('forward_speed', 0.15)
        self.declare_parameter('turn_speed', 0.8)
        self.declare_parameter('search_turn_speed', -0.35)
        self.declare_parameter('wall_distance', 0.55)
        self.declare_parameter('distance_tolerance', 0.12)
        self.declare_parameter('front_clearance', 0.45)
        self.declare_parameter('front_sector_deg', 25.0)
        self.declare_parameter('right_sector_start_deg', -110.0)
        self.declare_parameter('right_sector_end_deg', -70.0)
        self.declare_parameter('exploration_duration', 60.0)
        self.declare_parameter('go_home_tolerance', 0.15)
        self.declare_parameter('heading_tolerance', 0.2)
        self.declare_parameter('linear_gain', 0.6)
        self.declare_parameter('angular_gain', 1.8)

        odom_topic = self.get_parameter('odom_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        keyboard_topic = self.get_parameter('keyboard_topic').value
        control_period = float(self.get_parameter('control_period').value)

        self.pose_xy_yaw: Optional[Tuple[float, float, float]] = None
        self.start_pose: Optional[Tuple[float, float, float]] = None
        self.latest_scan: Optional[LaserScan] = None
        self.manual_mode = False
        self.last_cmd: Optional[str] = None
        self.return_home = False
        self.finished = False
        self.start_time = self.get_clock().now()

        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.key_sub = self.create_subscription(String, keyboard_topic, self.key_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.timer = self.create_timer(control_period, self.control_loop)

        self.get_logger().info(
            f'Create3 boundary follower started. odom={odom_topic}, scan={scan_topic}, cmd_vel={cmd_vel_topic}'
        )

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = self._yaw_from_quaternion(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        self.pose_xy_yaw = (x, y, yaw)

        if self.start_pose is None:
            self.start_pose = self.pose_xy_yaw
            self.get_logger().info(
                f'Stored start pose at x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
            )

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def key_callback(self, msg: String):
        if msg.data == 'toggle_manual':
            self.manual_mode = not self.manual_mode
            if not self.manual_mode:
                self.last_cmd = None
                self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Manual mode: {self.manual_mode}')
            return

        self.last_cmd = msg.data

    def control_loop(self):
        if self.finished:
            self.cmd_pub.publish(Twist())
            return

        if self.manual_mode:
            self.cmd_pub.publish(self._manual_twist())
            return

        if self.pose_xy_yaw is None:
            return

        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if not self.return_home and elapsed >= float(self.get_parameter('exploration_duration').value):
            self.return_home = True
            self.get_logger().info('Exploration time reached, returning to start pose.')

        if self.return_home:
            self._return_to_start()
            return

        if self.latest_scan is None:
            self.get_logger().warn('Waiting for LaserScan data.', throttle_duration_sec=2.0)
            return

        self.cmd_pub.publish(self._boundary_follow_twist())

    def _manual_twist(self) -> Twist:
        twist = Twist()
        forward_speed = float(self.get_parameter('forward_speed').value)
        turn_speed = float(self.get_parameter('turn_speed').value)

        if self.last_cmd == 'forward':
            twist.linear.x = forward_speed
        elif self.last_cmd == 'backward':
            twist.linear.x = -forward_speed
        elif self.last_cmd == 'left':
            twist.angular.z = turn_speed
        elif self.last_cmd == 'right':
            twist.angular.z = -turn_speed

        return twist

    def _return_to_start(self):
        if self.start_pose is None or self.pose_xy_yaw is None:
            return

        current_x, current_y, current_yaw = self.pose_xy_yaw
        goal_x, goal_y, _ = self.start_pose

        dx = goal_x - current_x
        dy = goal_y - current_y
        distance = math.hypot(dx, dy)

        if distance < float(self.get_parameter('go_home_tolerance').value):
            self.finished = True
            self.cmd_pub.publish(Twist())
            self.get_logger().info('Returned to the start pose.')
            return

        desired_yaw = math.atan2(dy, dx)
        angle_error = self._normalize_angle(desired_yaw - current_yaw)
        heading_tolerance = float(self.get_parameter('heading_tolerance').value)
        linear_gain = float(self.get_parameter('linear_gain').value)
        angular_gain = float(self.get_parameter('angular_gain').value)
        max_linear = float(self.get_parameter('forward_speed').value)
        max_angular = float(self.get_parameter('turn_speed').value)

        twist = Twist()
        if abs(angle_error) > heading_tolerance:
            twist.angular.z = max(-max_angular, min(max_angular, angular_gain * angle_error))
        else:
            twist.linear.x = min(max_linear, linear_gain * distance)
            twist.angular.z = max(-max_angular, min(max_angular, angular_gain * angle_error))

        self.cmd_pub.publish(twist)

    def _boundary_follow_twist(self) -> Twist:
        assert self.latest_scan is not None

        front_distance = self._sector_min_distance(
            self.latest_scan,
            -float(self.get_parameter('front_sector_deg').value),
            float(self.get_parameter('front_sector_deg').value),
        )
        right_distance = self._sector_min_distance(
            self.latest_scan,
            float(self.get_parameter('right_sector_start_deg').value),
            float(self.get_parameter('right_sector_end_deg').value),
        )

        forward_speed = float(self.get_parameter('forward_speed').value)
        turn_speed = float(self.get_parameter('turn_speed').value)
        search_turn_speed = float(self.get_parameter('search_turn_speed').value)
        wall_distance = float(self.get_parameter('wall_distance').value)
        tolerance = float(self.get_parameter('distance_tolerance').value)
        front_clearance = float(self.get_parameter('front_clearance').value)

        twist = Twist()

        if front_distance < front_clearance:
            twist.angular.z = turn_speed
            return twist

        if math.isinf(right_distance):
            twist.linear.x = forward_speed * 0.5
            twist.angular.z = search_turn_speed
            return twist

        error = wall_distance - right_distance
        twist.linear.x = forward_speed

        if abs(error) < tolerance:
            twist.angular.z = 0.0
        elif error > 0.0:
            twist.angular.z = turn_speed * 0.35
        else:
            twist.angular.z = search_turn_speed

        return twist

    def _sector_min_distance(self, scan: LaserScan, min_deg: float, max_deg: float) -> float:
        angle_min_deg = math.degrees(scan.angle_min)
        angle_increment_deg = math.degrees(scan.angle_increment)
        start_index = int((min_deg - angle_min_deg) / angle_increment_deg)
        end_index = int((max_deg - angle_min_deg) / angle_increment_deg)

        start_index = max(0, min(start_index, len(scan.ranges) - 1))
        end_index = max(0, min(end_index, len(scan.ranges) - 1))

        if end_index < start_index:
            start_index, end_index = end_index, start_index

        candidates = [
            value
            for value in scan.ranges[start_index:end_index + 1]
            if math.isfinite(value) and value >= scan.range_min
        ]

        if not candidates:
            return math.inf

        return min(candidates)

    @staticmethod
    def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main(args=None):
    rclpy.init(args=args)
    node = Create3BoundaryFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

