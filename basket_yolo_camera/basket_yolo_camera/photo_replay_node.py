"""Publish saved RGB basket photo repeatedly as sensor_msgs/Image for ROS-only testing.

This is for development; it is not a live camera. Does not drive a robot.
"""
from pathlib import Path
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class PhotoReplay(Node):
    def __init__(self):
        super().__init__('basket_photo_replay')
        self.declare_parameter('image_path', '')
        self.declare_parameter('output_topic', '/basket/test/image_raw')
        self.declare_parameter('fps', 2.0)
        path = Path(self.get_parameter('image_path').value)
        if not path.is_file():
            raise FileNotFoundError(f'Missing photo: {path}')
        self.frame = cv2.imread(str(path))
        if self.frame is None:
            raise RuntimeError(f'OpenCV could not read photo {path}')
        self.bridge = CvBridge()
        topic = self.get_parameter('output_topic').value
        self.pub = self.create_publisher(Image, topic, 10)
        fps = float(self.get_parameter('fps').value)
        self.timer = self.create_timer(1.0/max(0.1, fps), self.tick)
        self.get_logger().info(f'Replaying {path.name} to {topic}; NOT LIVE CAMERA')

    def tick(self):
        msg = self.bridge.cv2_to_imgmsg(self.frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'offline_basket_photo'
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PhotoReplay()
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
