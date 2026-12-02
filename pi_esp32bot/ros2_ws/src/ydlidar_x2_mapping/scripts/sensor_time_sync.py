#!/usr/bin/env python3
"""
Pi-to-Laptop Sensor Clock Synchronizer (/scan -> /scan_synced, /imu/data -> /imu/data_synced).
Tracks the minimum-latency upper envelope of (t_pi - t_laptop_rx) so remote sensor
stamps are shifted cleanly onto the laptop clock without ever pointing into the future,
while preserving exact inter-sensor timing deltas for EKF, RF2O, and slam_toolbox.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from builtin_interfaces.msg import Time as RosTime
from sensor_msgs.msg import LaserScan, Imu


def stamp_to_ns(stamp: RosTime) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def ns_to_stamp(ns: int) -> RosTime:
    t = RosTime()
    t.sec = max(0, int(ns // 1_000_000_000))
    t.nanosec = max(0, int(ns % 1_000_000_000))
    return t


class SensorTimeSyncNode(Node):
    def __init__(self):
        super().__init__('sensor_time_sync')

        self._offset_ns = None
        self._last_scan_ns = 0
        self._last_imu_ns = 0
        self._margin_ns = 8_000_000  # 8 ms conservative one-way Wi-Fi delay floor
        self._logged = False

        in_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        scan_out_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        imu_out_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.scan_pub = self.create_publisher(LaserScan, '/scan_synced', scan_out_qos)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_synced', imu_out_qos)

        self.create_subscription(LaserScan, '/scan', self._on_scan, in_qos)
        self.create_subscription(Imu, '/imu/data', self._on_imu, in_qos)

    def _sync_stamp(self, pi_stamp: RosTime, last_out_ns: int) -> tuple[RosTime, int]:
        rx_ns = self.get_clock().now().nanoseconds
        pi_ns = stamp_to_ns(pi_stamp)
        obs_diff = pi_ns - rx_ns

        if self._offset_ns is None or abs(obs_diff - self._offset_ns) > 500_000_000:
            self._offset_ns = obs_diff + self._margin_ns
            if not self._logged:
                self._logged = True
                self.get_logger().info(
                    f'Synced Pi->Laptop clock offset: {self._offset_ns / 1e9:+.4f}s'
                )
        elif obs_diff + self._margin_ns > self._offset_ns:
            # New lower-latency packet observed -> raise upper-envelope offset immediately
            self._offset_ns = obs_diff + self._margin_ns
        else:
            # Gentle downward drift tracking (~1 ms/sec at 50 Hz)
            self._offset_ns -= 20_000

        out_ns = min(pi_ns - self._offset_ns, rx_ns - 2_000_000)
        if out_ns <= last_out_ns:
            out_ns = last_out_ns + 1_000
        return ns_to_stamp(out_ns), out_ns

    def _on_scan(self, msg: LaserScan):
        msg.header.stamp, self._last_scan_ns = self._sync_stamp(msg.header.stamp, self._last_scan_ns)
        self.scan_pub.publish(msg)

    def _on_imu(self, msg: Imu):
        msg.header.stamp, self._last_imu_ns = self._sync_stamp(msg.header.stamp, self._last_imu_ns)
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorTimeSyncNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
