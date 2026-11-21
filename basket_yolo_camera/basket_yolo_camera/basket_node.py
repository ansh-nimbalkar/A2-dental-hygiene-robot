"""ROS 2 node: incoming RGB camera image -> YOLO basket boolean and debug image.

ROS outputs:
  /basket/detected    std_msgs/Bool
  /basket/status      std_msgs/String
  /basket/debug_image sensor_msgs/Image (annotated RGB input)

No depth, transforms, robot coordinates, actions, services or robot movement.
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from .detector import BasketDetector, draw_result


class BasketYoloNode(Node):
    def __init__(self):
        super().__init__('basket_yolo_camera')
        self.declare_parameter('source', 'ros')  # 'ros' or 'usb'
        self.declare_parameter('input_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('model', 'yolo11n.pt')
        self.declare_parameter('target_classes', 'bowl,basket')
        self.declare_parameter('confidence', 0.25)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('max_fps', 8.0)

        param = lambda key: self.get_parameter(key).value
        self.source = str(param('source')).lower().strip()
        self.max_fps = max(0.1, float(param('max_fps')))
        self.frame_period = 1.0 / self.max_fps
        self.last_frame_time = 0.0
        self.last_received_time = time.monotonic()
        self.camera = None
        self.bridge = CvBridge()
        self.detector = BasketDetector(
            model_path=param('model'), target_classes=param('target_classes'),
            confidence=param('confidence'), image_size=param('image_size'))
        self.detected_pub = self.create_publisher(Bool, '/basket/detected', 10)
        self.status_pub = self.create_publisher(String, '/basket/status', 10)
        self.image_pub = self.create_publisher(Image, '/basket/debug_image', 10)

        if self.source == 'ros':
            topic = str(param('input_topic'))
            self.subscription = self.create_subscription(
                Image, topic, self._on_image, qos_profile_sensor_data)
            self.get_logger().info(f'Subscribed to RGB image: {topic}')
        elif self.source == 'usb':
            camera_index = int(param('camera_index'))
            self.camera = cv2.VideoCapture(camera_index)
            if not self.camera.isOpened():
                raise RuntimeError(f'Unable to open USB camera index {camera_index}')
            self.timer = self.create_timer(self.frame_period, self._read_usb)
            self.get_logger().info(f'Opened USB webcam index {camera_index}')
        else:
            raise ValueError("source must be 'ros' or 'usb'")
        self.get_logger().info('Detection-only mode. NO robot commands or coordinates.')
        # Publish false if a ROS image source stops; consumers must not treat stale
        # positive detections as current detections.
        self.watchdog = self.create_timer(1.0, self._watchdog)

    def _on_image(self, msg):
        self.last_received_time = time.monotonic()
        if self.last_received_time - self.last_frame_time < self.frame_period:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._process(frame, msg.header)
        except Exception as exc:
            self.get_logger().error(f'Image/detection error: {exc}')
            self._publish_state(False, 'ERROR')

    def _read_usb(self):
        ok, frame = self.camera.read()
        if not ok:
            self._publish_state(False, 'NO_CAMERA_FRAME')
            return
        self.last_received_time = time.monotonic()
        try:
            self._process(frame, None)
        except Exception as exc:
            self.get_logger().error(f'Webcam/detection error: {exc}')
            self._publish_state(False, 'ERROR')

    def _process(self, frame, source_header):
        self.last_frame_time = time.monotonic()
        hit = self.detector.detect(frame)
        status = 'BASKET_DETECTED' if hit else 'NOT_DETECTED'
        if hit:
            status += f' ({hit.label}: {hit.confidence:.2f})'
        self._publish_state(hit is not None, status)
        annotated = draw_result(frame, hit)
        out = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        if source_header is not None:
            out.header = source_header
        else:
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'webcam'
        self.image_pub.publish(out)

    def _publish_state(self, detected, status):
        bool_msg = Bool()
        bool_msg.data = bool(detected)
        self.detected_pub.publish(bool_msg)
        status_msg = String()
        status_msg.data = str(status)
        self.status_pub.publish(status_msg)

    def _watchdog(self):
        if time.monotonic() - self.last_received_time > 2.5:
            self._publish_state(False, 'NO_FRESH_CAMERA_FRAMES')

    def destroy_node(self):
        if self.camera is not None:
            self.camera.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BasketYoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
