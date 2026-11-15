import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time

class BadEndEffector(Node):
    def __init__(self):
        super().__init__('bad_end_effector')
        # Naive subscriber: no state management
        self.subscription = self.create_subscription(
            String,
            '/cv_tool_request',
            self.cv_callback,
            10 # Queue size
        )
        self.get_logger().info("Naive End Effector Node Started.")

    def cv_callback(self, msg):
        self.get_logger().info(f"CV requested tool: '{msg.data}'. Moving hardware...")
        
        # Simulating the 2 seconds it physically takes the hardware to change a tool.
        # In a naive setup, this blocks the entire ROS 2 executor thread.
        time.sleep(2.0) 
        
        self.get_logger().info("Hardware movement complete.")

def main(args=None):
    rclpy.init(args=args)
    node = BadEndEffector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()