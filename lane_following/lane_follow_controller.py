import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import TwistStamped


class LaneFollowController(Node):
    def __init__(self):
        super().__init__('lane_follow_controller')

        self.lane_error = 0.0
        self.stop_detected = False

        self.lane_sub = self.create_subscription(
            Float32,
            '/lane_error',
            self.lane_callback,
            10
        )

        self.stop_sub = self.create_subscription(
            Bool,
            '/stop_sign_detected',
            self.stop_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/cmd_vel',
            10
        )

        self.get_logger().info('lane_follow_controller basladi')

    def lane_callback(self, msg):
        self.lane_error = msg.data
        self.publish_cmd()

    def stop_callback(self, msg):
        self.stop_detected = msg.data
        self.publish_cmd()

    def publish_cmd(self):
        cmd = TwistStamped()

        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = ''

        if self.stop_detected:
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = 0.0
        else:
            cmd.twist.linear.x = 0.10
            cmd.twist.angular.z = -0.0002 + (0.0 if abs(self.lane_error) < 35 else 0.0002 * (self.lane_error - 30.0)) 
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollowController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
