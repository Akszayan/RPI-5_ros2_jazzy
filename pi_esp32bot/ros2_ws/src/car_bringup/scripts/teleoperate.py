#!/usr/bin/env python3
"""
Low-latency SSH-friendly keyboard teleoperation node.
Uses unbuffered os.read() so Arrow keys and W/A/S/D respond immediately.
Default speed is MAX speed (PWM 255).
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist


HELP_TEXT = """
==================================================
        Car Teleoperate (Wi-Fi SSH Low Latency)
==================================================
   W / Up Arrow     : Forward  (default MAX speed)
   S / Down Arrow   : Backward (default MAX speed)
   A / Left Arrow   : Turn Left
   D / Right Arrow  : Turn Right
   Space            : Instant STOP
   + / =            : Increase Speed
   - / _            : Decrease Speed
   Q / Ctrl+C       : Stop & Quit
==================================================
"""


class TeleoperateNode(Node):
    def __init__(self):
        super().__init__('teleoperate')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(Twist, '/cmd_vel', qos)
        # Default to full max speed (maps to PWM 255 in esp32_serial_bridge)
        self.linear_speed = 0.45
        self.angular_speed = 2.00
        self.hold_timeout = 0.14


def read_key(fd: int, timeout: float = 0.025) -> str:
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return ''
    data = os.read(fd, 16)
    # If SSH packet splits ESC from '[A', wait briefly for the rest of the sequence
    if data == b'\x1b':
        r2, _, _ = select.select([fd], [], [], 0.008)
        if r2:
            data += os.read(fd, 15)
    return data.decode('ascii', errors='ignore')


def main():
    rclpy.init()
    node = TeleoperateNode()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    print(HELP_TEXT)
    print(f'Speed (MAX): linear={node.linear_speed:.2f} m/s, angular={node.angular_speed:.2f} rad/s')
    wait_start = time.monotonic()
    while rclpy.ok() and node.pub.get_subscription_count() == 0 and (time.monotonic() - wait_start) < 1.5:
        rclpy.spin_once(node, timeout_sec=0.05)
    subs = node.pub.get_subscription_count()
    if subs > 0:
        print(f'/cmd_vel bridge connected ({subs} subscriber). Ready!')
    else:
        print('WARNING: No /cmd_vel subscriber detected yet (ensure robot_bringup is running on Pi).')

    last_dir_time = 0.0
    cur_lin = 0.0
    cur_ang = 0.0
    last_pub_time = 0.0

    def publish_cmd(lin: float, ang: float):
        msg = Twist()
        msg.linear.x = lin
        msg.angular.z = ang
        node.pub.publish(msg)

    try:
        tty.setraw(fd)
        while rclpy.ok():
            seq = read_key(fd, 0.025)
            now = time.monotonic()

            if seq:
                if '\x03' in seq or 'q' in seq or 'Q' in seq:
                    break
                elif ' ' in seq:
                    cur_lin, cur_ang = 0.0, 0.0
                    last_dir_time = 0.0
                    publish_cmd(0.0, 0.0)
                    last_pub_time = now
                    continue
                elif '\x1b[A' in seq or '\x1bOA' in seq or 'w' in seq or 'W' in seq:
                    cur_lin, cur_ang = node.linear_speed, 0.0
                    last_dir_time = now
                    publish_cmd(cur_lin, cur_ang)
                    last_pub_time = now
                elif '\x1b[B' in seq or '\x1bOB' in seq or 's' in seq or 'S' in seq:
                    cur_lin, cur_ang = -node.linear_speed, 0.0
                    last_dir_time = now
                    publish_cmd(cur_lin, cur_ang)
                    last_pub_time = now
                elif '\x1b[D' in seq or '\x1bOD' in seq or 'a' in seq or 'A' in seq:
                    cur_lin, cur_ang = 0.0, node.angular_speed
                    last_dir_time = now
                    publish_cmd(cur_lin, cur_ang)
                    last_pub_time = now
                elif '\x1b[C' in seq or '\x1bOC' in seq or 'd' in seq or 'D' in seq:
                    cur_lin, cur_ang = 0.0, -node.angular_speed
                    last_dir_time = now
                    publish_cmd(cur_lin, cur_ang)
                    last_pub_time = now
                elif '+' in seq or '=' in seq:
                    node.linear_speed = min(0.45, node.linear_speed + 0.05)
                    node.angular_speed = min(2.00, node.angular_speed + 0.20)
                    sys.stdout.write(
                        f'\rSpeed -> linear={node.linear_speed:.2f} m/s, angular={node.angular_speed:.2f} rad/s   \r\n'
                    )
                    sys.stdout.flush()
                elif '-' in seq or '_' in seq:
                    node.linear_speed = max(0.15, node.linear_speed - 0.05)
                    node.angular_speed = max(0.80, node.angular_speed - 0.20)
                    sys.stdout.write(
                        f'\rSpeed -> linear={node.linear_speed:.2f} m/s, angular={node.angular_speed:.2f} rad/s   \r\n'
                    )
                    sys.stdout.flush()

            if (cur_lin != 0.0 or cur_ang != 0.0) and (now - last_dir_time > node.hold_timeout):
                cur_lin, cur_ang = 0.0, 0.0
                publish_cmd(0.0, 0.0)
                last_pub_time = now
            elif (cur_lin != 0.0 or cur_ang != 0.0) and (now - last_pub_time >= 0.04):
                publish_cmd(cur_lin, cur_ang)
                last_pub_time = now

            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        publish_cmd(0.0, 0.0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print('\nStopped motors and exited teleoperate.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
