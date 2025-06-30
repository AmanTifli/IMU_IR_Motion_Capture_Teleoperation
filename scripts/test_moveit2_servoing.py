import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import time


class ServoTestNode(Node):
    def __init__(self):
        super().__init__('servo_test_node')
        self.publisher_ = self.create_publisher(
            TwistStamped,
            '/servo_node/delta_twist_cmds',
            10
        )
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.publish_command)
        self.counter = 0
        self.duration = 30  # number of publishes (30 * 0.1s = 3s of movement)
        self.get_logger().info("Servo test node started. Moving end-effector forward.")

    def publish_command(self):
        if self.counter >= self.duration:
            self.get_logger().info("Done publishing commands. Shutting down.")
            self.destroy_node()
            rclpy.shutdown()
            return

        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = 'iiwa_base'  # use the correct end-effector frame

        # Move slightly along +X in end-effector frame
        twist.twist.linear.x = 0.5  # m/s
        twist.twist.linear.y = 0.0
        twist.twist.linear.z = 0.0

        twist.twist.angular.x = 0.0
        twist.twist.angular.y = 0.0
        twist.twist.angular.z = 0.0

        self.publisher_.publish(twist)
        self.get_logger().info(f"Published twist command #{self.counter + 1}")
        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = ServoTestNode()
    rclpy.spin(node)


if __name__ == '__main__':
    main()

