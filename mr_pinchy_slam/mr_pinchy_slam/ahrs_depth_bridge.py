#!/usr/bin/env python3
"""Repack Nucleus AHRS packets for robot_localization.

/nucleus_node/ahrs_packets (interfaces/AHRS)
    -> /slam/ahrs    sensor_msgs/Imu                          orientation only
    -> /slam/depth   geometry_msgs/PoseWithCovarianceStamped  z = depth

Conventions: the odom/map frames of mr_pinchy_slam are NED (z down) and the body
frame mr_pinchy/base_link_ekf is FRD, exactly what the Nucleus AHRS reports, so
nothing is rotated here. Only fixed covariances are attached.
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from interfaces.msg import AHRS
from rclpy.node import Node
from sensor_msgs.msg import Imu


class AhrsDepthBridge(Node):
    def __init__(self) -> None:
        super().__init__("ahrs_depth_bridge")
        self.declare_parameter("input_topic", "/nucleus_node/ahrs_packets")
        self.declare_parameter("imu_frame", "mr_pinchy/dvl_link")
        self.declare_parameter("world_frame", "odom")
        self.declare_parameter("orientation_std_deg", 2.0)
        self.declare_parameter("depth_std", 0.05)
        self.declare_parameter("depth_offset", 0.0)  # z = depth - depth_offset

        self._imu_frame = self.get_parameter("imu_frame").value
        self._world_frame = self.get_parameter("world_frame").value
        self._ori_var = math.radians(self.get_parameter("orientation_std_deg").value) ** 2
        self._depth_var = self.get_parameter("depth_std").value ** 2
        self._depth_offset = self.get_parameter("depth_offset").value

        self._imu_pub = self.create_publisher(Imu, "/slam/ahrs", 10)
        self._depth_pub = self.create_publisher(PoseWithCovarianceStamped, "/slam/depth", 10)
        self.create_subscription(
            AHRS, self.get_parameter("input_topic").value, self._callback, 10
        )
        self.get_logger().info("AHRS/depth bridge ready")

    def _callback(self, msg: AHRS) -> None:
        q = (msg.quaternion_x, msg.quaternion_y, msg.quaternion_z, msg.quaternion_w)
        if not all(math.isfinite(v) for v in q) or abs(sum(v * v for v in q) - 1.0) > 0.1:
            self.get_logger().warn("AHRS quaternion invalid, skipping", throttle_duration_sec=5.0)
            return

        imu = Imu()
        imu.header.stamp = msg.system_timestamp
        imu.header.frame_id = self._imu_frame
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = q
        imu.orientation_covariance = [self._ori_var, 0.0, 0.0,
                                      0.0, self._ori_var, 0.0,
                                      0.0, 0.0, self._ori_var]
        imu.angular_velocity_covariance[0] = -1.0  # not provided
        imu.linear_acceleration_covariance[0] = -1.0
        self._imu_pub.publish(imu)

        if math.isfinite(msg.depth):
            pose = PoseWithCovarianceStamped()
            pose.header.stamp = msg.system_timestamp
            pose.header.frame_id = self._world_frame
            pose.pose.pose.position.z = float(msg.depth) - self._depth_offset
            pose.pose.pose.orientation.w = 1.0
            pose.pose.covariance[14] = self._depth_var
            self._depth_pub.publish(pose)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AhrsDepthBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
