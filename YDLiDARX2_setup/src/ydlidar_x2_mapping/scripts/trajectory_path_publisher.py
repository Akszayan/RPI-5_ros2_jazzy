#!/usr/bin/env python3
"""
Clean Trajectory Path Publisher for YDLIDAR X2 SLAM Mapping.
Adapted from TorQ-R1's path_publisher_node.py to track `base_link` in `map` frame
and publish a smooth `/robot_path` without arrow clutter.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped
import tf2_ros


class PathPublisherNode(Node):
    def __init__(self):
        super().__init__('trajectory_path_publisher')

        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        self.pub_path = self.create_publisher(Path, '/robot_path', 10)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub_map = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos
        )
        self.slam_ready = False
        self.map_info = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.path_msg = Path()
        self.path_msg.header.frame_id = self.map_frame

        self.last_x = None
        self.last_y = None
        self._jump_counter = 0
        self.min_distance_step = 0.08
        self.collinear_tolerance = 0.015

        self.timer = self.create_timer(1.0 / 15.0, self.update_path)
        self.get_logger().info(
            f'Clean Trajectory Path Publisher started (/robot_path, {self.map_frame} -> {self.base_frame})'
        )

    def map_callback(self, msg: OccupancyGrid):
        self.map_info = msg.info
        if not self.slam_ready and msg.info.width > 0 and msg.info.height > 0:
            self.slam_ready = True

    def update_path(self):
        if not self.slam_ready:
            return

        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ):
            return

        raw_x = t.transform.translation.x
        raw_y = t.transform.translation.y

        if self.map_info:
            ox = self.map_info.origin.position.x
            oy = self.map_info.origin.position.y
            mx = ox + self.map_info.width * self.map_info.resolution
            my = oy + self.map_info.height * self.map_info.resolution
            if not (ox - 1.0 <= raw_x <= mx + 1.0 and oy - 1.0 <= raw_y <= my + 1.0):
                return

        if self.last_x is None:
            smooth_x = raw_x
            smooth_y = raw_y
            dist = 999.0
            self._jump_counter = 0
        else:
            raw_jump = math.hypot(raw_x - self.last_x, raw_y - self.last_y)
            if raw_jump > 0.50:
                self._jump_counter += 1
                if self._jump_counter > 15:
                    self.path_msg.poses.clear()
                    self.last_x = raw_x
                    self.last_y = raw_y
                    self._jump_counter = 0
                return
            self._jump_counter = 0

            smooth_x = 0.85 * raw_x + 0.15 * self.last_x
            smooth_y = 0.85 * raw_y + 0.15 * self.last_y
            dist = math.hypot(smooth_x - self.last_x, smooth_y - self.last_y)

        if dist >= self.min_distance_step:
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = self.map_frame
            pose.pose.position.x = smooth_x
            pose.pose.position.y = smooth_y
            pose.pose.position.z = 0.05
            pose.pose.orientation = t.transform.rotation

            if len(self.path_msg.poses) >= 2:
                p0 = self.path_msg.poses[-2].pose.position
                p1 = self.path_msg.poses[-1].pose.position
                dx = smooth_x - p0.x
                dy = smooth_y - p0.y
                seg_len = math.hypot(dx, dy)
                if seg_len > 1e-4:
                    cross = abs(dy * p1.x - dx * p1.y + smooth_x * p0.y - smooth_y * p0.x) / seg_len
                    if cross < self.collinear_tolerance:
                        self.path_msg.poses[-1] = pose
                        self.last_x = smooth_x
                        self.last_y = smooth_y
                        self.path_msg.header.stamp = pose.header.stamp
                        self.pub_path.publish(self.path_msg)
                        return

            self.path_msg.header.stamp = pose.header.stamp
            self.path_msg.poses.append(pose)

            if len(self.path_msg.poses) > 10000:
                self.path_msg.poses.pop(0)

            self.last_x = smooth_x
            self.last_y = smooth_y

        if self.path_msg.poses:
            self.path_msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_path.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
