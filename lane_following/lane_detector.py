import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2
import numpy as np


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector') 
        self.last_error = 0.0
        self.bridge = CvBridge()

        from rclpy.qos import qos_profile_sensor_data

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
       )

        self.lane_error_pub = self.create_publisher(Float32, '/lane_error', 10)

        self.get_logger().info('Lane detector basladi.')

    def image_callback(self, msg):
        self.get_logger().info("callback geldi")
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Goruntu donusum hatasi: {e}')
            return

        height, width, _ = frame.shape

        roi = frame[int(height * 0.75):height, :]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        lower_white = np.array([0, 0, 120])
        upper_white = np.array([180, 120, 255])
        mask = cv2.inRange(hsv, lower_white, upper_white)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        moments = cv2.moments(mask)

        error_msg = Float32()

        if moments['m00'] > 0:
            cx = int(moments['m10'] / moments['m00'])
            image_center = width // 2
            error = float((cx - image_center) / 10.0)
            self.last_error = error
            error_msg.data = error
        else:
            error_msg.data = self.last_error
        self.lane_error_pub.publish(error_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

