#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion  # Import Quaternion
import math

class MultiMCUListener(Node):
    def __init__(self):
        super().__init__('multi_mcu_listener_node')
        
        # User-defined topic names for the four microcontrollers:
        self.topic_mcu1 = '/torso_esp'
        self.topic_mcu2 = '/upper_arm_esp'
        self.topic_mcu3 = '/forearm_esp'
        self.topic_mcu4 = '/hand_esp'

        # Which MCU provide  s pin data? (1, 2, 3, or 4)
        self.mcu_with_pins = 4  # Example: MCU #1 has the real pin data

        # Setup 4 subscribers
        self.sub_mcu1 = self.create_subscription(
            Int32MultiArray, self.topic_mcu1, self.callback_mcu1, 10)
        self.sub_mcu2 = self.create_subscription(
            Int32MultiArray, self.topic_mcu2, self.callback_mcu2, 10)
        self.sub_mcu3 = self.create_subscription(
            Int32MultiArray, self.topic_mcu3, self.callback_mcu3, 10)
        self.sub_mcu4 = self.create_subscription(
            Int32MultiArray, self.topic_mcu4, self.callback_mcu4, 10)

        # Publishers: one for each IMU, plus one for the pin data
        self.pub_imu_mcu1 = self.create_publisher(Imu, '/torso_imu_u', 10)
        self.pub_imu_mcu2 = self.create_publisher(Imu, '/upper_arm_imu_u', 10)
        self.pub_imu_mcu3 = self.create_publisher(Imu, '/forearm_imu_u', 10)
        self.pub_imu_mcu4 = self.create_publisher(Imu, '/hand_imu_u', 10)

        self.pub_controller_data = self.create_publisher(
            Float32MultiArray, '/controller_data', 10)

        # Mapping MCU numbers to frame_ids
        self.mcu_frame_ids = {
            1: "torso_link",
            2: "upper_arm_link",
            3: "forearm_link",
            4: "hand_link"
        }

    def callback_mcu1(self, msg):
        self.process_array(msg, mcu_number=1)

    def callback_mcu2(self, msg):
        self.process_array(msg, mcu_number=2)

    def callback_mcu3(self, msg):
        self.process_array(msg, mcu_number=3)

    def callback_mcu4(self, msg):
        self.process_array(msg, mcu_number=4)

    def process_array(self, msg, mcu_number):
        """
        msg.data is an Int32MultiArray of length 9:
          [0]: scaled X (multiplied by 100)
          [1]: scaled Y (multiplied by 100)
          [2]: button pressed (1 or 0)
          [3]: scaled button voltage 1 (multiplied by 100)
          [4]: scaled button voltage 2 (multiplied by 100)
          [5]: quat x (multiplied by 10000)
          [6]: quat y (multiplied by 10000)
          [7]: quat z (multiplied by 10000)
          [8]: quat w (multiplied by 10000)
        """
        data = msg.data
        
        # Extract pin data. If this MCU is the "pin-data" MCU, decode. Otherwise, ignore.
        if mcu_number == self.mcu_with_pins:
            controller_x     = data[0] / 100.0
            controller_y     = data[1] / 100.0
            button_pressed   = float(data[2])  # 1 or 0
            button_volt_1    = data[3] / 100.0
            button_volt_2    = data[4] / 100.0

            # Publish a Float32MultiArray with 5 elements
            pin_msg = Float32MultiArray()
            pin_msg.data = [
                controller_x,
                controller_y,
                button_pressed,
                button_volt_1,
                button_volt_2
            ]
            self.pub_controller_data.publish(pin_msg)
            self.get_logger().debug(f'Published controller data from MCU {mcu_number}')
        else:
            # Not the pin-data MCU, so do nothing with pins
            pass
        
        # Convert quaternion back to floats
        qx = data[5] / 10000.0
        qy = data[6] / 10000.0
        qz = data[7] / 10000.0
        qw = data[8] / 10000.0

        # Build IMU message
        imu_msg = Imu()
        
        # Set the header
        imu_msg.header.stamp = self.get_clock().now().to_msg()  # Current time
        imu_msg.header.frame_id = self.mcu_frame_ids.get(mcu_number, "unknown_link")

        # Orientation
        imu_msg.orientation = Quaternion(
            x=qx,
            y=qy,
            z=qz,
            w=qw
        )
        
        # Optionally, set covariance or other fields as needed
        imu_msg.orientation_covariance = [0.0, 0.0, 0.0,
                                          0.0, 0.0, 0.0,
                                          0.0, 0.0, 0.0]
        imu_msg.angular_velocity_covariance = [0.0]*9
        imu_msg.linear_acceleration_covariance = [0.0]*9

        # Publish IMU to the corresponding topic
        if mcu_number == 1:
            self.pub_imu_mcu1.publish(imu_msg)
            self.get_logger().debug('Published torso IMU')
        elif mcu_number == 2:
            self.pub_imu_mcu2.publish(imu_msg)
            self.get_logger().debug('Published upper arm IMU')
        elif mcu_number == 3:
            self.pub_imu_mcu3.publish(imu_msg)
            self.get_logger().debug('Published forearm IMU')
        elif mcu_number == 4:
            self.pub_imu_mcu4.publish(imu_msg)
            self.get_logger().debug('Published hand IMU')
        else:
            self.get_logger().warn(f'Unknown MCU number: {mcu_number}. IMU not published.')

def main(args=None):
    rclpy.init(args=args)
    node = MultiMCUListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('MultiMCUListener Node stopped cleanly')
    except Exception as e:
        node.get_logger().error(f'Exception in MultiMCUListener Node: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
