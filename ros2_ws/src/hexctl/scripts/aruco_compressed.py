#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
import cv2

# ---------------------------------------------------------------
# Tunables
# ---------------------------------------------------------------
INPUT_TOPIC   = '/aruco/debug_image'
OUTPUT_TOPIC  = '/aruco/debug_image/compressed'
OUTPUT_WIDTH  = 160        # downscale target width
OUTPUT_HEIGHT = 120        # downscale target height
JPEG_QUALITY  = 15         # 0-100, low = smaller file, blockier image
PUBLISH_HZ    = 5.0        # throttle rate (frames/sec actually sent)


class TinyDebugCompressor(Node):
    def __init__(self):
        super().__init__('tiny_debug_compressor')
        self.bridge = CvBridge()

        self.min_period = 1.0 / PUBLISH_HZ
        self.last_pub_time = 0.0

        self.pub = self.create_publisher(CompressedImage, OUTPUT_TOPIC, 10)
        self.sub = self.create_subscription(
            Image, INPUT_TOPIC, self.callback, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Subscribed to {INPUT_TOPIC} -> publishing {OUTPUT_TOPIC} '
            f'at {OUTPUT_WIDTH}x{OUTPUT_HEIGHT}, q={JPEG_QUALITY}, {PUBLISH_HZ}Hz'
        )

    def callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_pub_time < self.min_period:
            return
        self.last_pub_time = now

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion failed: {e}')
            return

        small = cv2.resize(
            cv_img, (OUTPUT_WIDTH, OUTPUT_HEIGHT), interpolation=cv2.INTER_AREA
        )

        success, encoded = cv2.imencode(
            '.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
        )
        if not success:
            return

        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = encoded.tobytes()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TinyDebugCompressor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()