#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import tf2_ros
import numpy as np
from rclpy.time import Time
from tf_transformations import quaternion_matrix, quaternion_from_matrix, euler_from_quaternion

class HcCalibrator(Node):
    def __init__(self):
        super().__init__('hc_calibrator')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.world_frame = "operator_world"
        self.head_frame = "head_base"
        self.controller_frame = "controller_frame"
        self.camera_optical = "camera_optical_frame"

        self.samples = []

    def transform_to_matrix(self, t):
        q = [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]
        T = quaternion_matrix(q)
        T[0,3] = t.translation.x
        T[1,3] = t.translation.y
        T[2,3] = t.translation.z
        return T

    def capture_samples(self, N=30, delay=0.1):
        import time
        for i in range(N):
            try:
                # world->head_base
                Tw_h = self.tf_buffer.lookup_transform(
                    self.world_frame, self.head_frame, Time())

                # camera_optical->controller
                Tco_ctl = self.tf_buffer.lookup_transform(
                    self.camera_optical, self.controller_frame, Time())

            except Exception as e:
                self.get_logger().warn(f"TF lookup failed: {e}")
                time.sleep(delay)
                continue

            H = self.transform_to_matrix(Tw_h.transform)   # world->head
            Tco = self.transform_to_matrix(Tco_ctl.transform)  # cam_opt->controller

            # Controller fixed in world → world->controller = I
            # So world->camera_optical = inv(cam_opt->controller)
            C_measured = np.linalg.inv(Tco)

            # Hc = head^-1 * camera
            Hc = np.linalg.inv(H) @ C_measured
            self.samples.append(Hc)

            self.get_logger().info(f"Captured {i+1}/{N}")
            time.sleep(delay)

    def average(self):
        if not self.samples:
            return None, None

        translations = np.array([s[0:3,3] for s in self.samples])
        t_avg = translations.mean(axis=0)

        quats = []
        for s in self.samples:
            q = np.array(quaternion_from_matrix(s))
            if len(quats) > 0 and np.dot(q, quats[0]) < 0:
                q = -q
            quats.append(q)

        q_avg = np.mean(quats, axis=0)
        q_avg /= np.linalg.norm(q_avg)

        return t_avg, q_avg

def main():
    rclpy.init()
    node = HcCalibrator()

    node.get_logger().info("Waiting for TF frames...")
    while not node.tf_buffer.can_transform(node.world_frame, node.head_frame, Time()):
        rclpy.spin_once(node, timeout_sec=0.1)
    while not node.tf_buffer.can_transform(node.camera_optical, node.controller_frame, Time()):
        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().info("Collecting samples... keep controller fixed in world")
    node.capture_samples(N=30, delay=0.1)

    t_avg, q_avg = node.average()
    if t_avg is not None:
        import math
        r, p, y = euler_from_quaternion(q_avg)
        node.get_logger().info(
            f"IMU->Camera calibration result:\n"
            f"  tx={t_avg[0]:.3f}, ty={t_avg[1]:.3f}, tz={t_avg[2]:.3f}\n"
            f"  roll={math.degrees(r):.1f}°, pitch={math.degrees(p):.1f}°, yaw={math.degrees(y):.1f}°"
        )
    else:
        node.get_logger().error("Calibration failed, no samples")

    rclpy.shutdown()

if __name__ == '__main__':
    main()

