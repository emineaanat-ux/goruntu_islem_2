import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np


class StopSignDetector(Node):
    def __init__(self):
        super().__init__('stop_sign_detector')

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.detected_pub = self.create_publisher(
            Bool,
            '/stop_sign_detected',
            10
        )

        self.area_pub = self.create_publisher(
            Float32,
            '/stop_sign_area',
            10
        )

        self.get_logger().info('Stop sign detector basladi')

        # Ayarlanabilir esikler
        self.min_detect_area = 500.0       # çok küçük kırmızıları yok say
        self.stop_area_threshold = 40000.0  # bu alanı geçince dur
        self.center_tolerance = 140.0      # levha ekran merkezine yakın olsun

    def image_callback(self, msg):
        detected_msg = Bool()
        area_msg = Float32()

        detected_msg.data = False
        area_msg.data = -1.0

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Goruntu donusum hatasi: {e}')
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        lower_red1 = np.array([0, 100, 80])
        upper_red1 = np.array([10, 255, 255])

        lower_red2 = np.array([160, 100, 80])
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            area_msg.data = float(area)

            if area > self.min_detect_area:
                x, y, w, h = cv2.boundingRect(largest)

                frame_center_x = frame.shape[1] / 2.0
                sign_center_x = x + (w / 2.0)
                center_offset = abs(sign_center_x - frame_center_x)

                self.get_logger().info(
                    f"Kirmizi alan: {area:.1f} | w:{w} h:{h} | merkez farki: {center_offset:.1f}"
                )

                if area > self.stop_area_threshold and center_offset < self.center_tolerance:
                    detected_msg.data = True
                    self.get_logger().info('STOP levhasi yakin: DUR')

        self.detected_pub.publish(detected_msg)
        self.area_pub.publish(area_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StopSignDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
