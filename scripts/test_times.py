import rclpy
from sensor_msgs.msg import JointState

def callback(msg):
    now = node.get_clock().now().to_msg()
    print(f"joint_states header.stamp = {msg.header.stamp}")
    print(f"node now                 = {now}")
    rclpy.shutdown()

rclpy.init()
node = rclpy.create_node("stamp_debugger")
sub = node.create_subscription(JointState, "/joint_states", callback, 10)
rclpy.spin(node)

