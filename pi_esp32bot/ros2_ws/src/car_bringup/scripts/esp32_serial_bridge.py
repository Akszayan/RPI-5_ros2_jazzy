#!/usr/bin/env python3
"""
Low-latency USB-Serial bridge between ROS 2 (/cmd_vel, /imu/data_raw) and ESP32.
Reads 50 Hz MPU6050 lines (`I,ax,ay,az,gx,gy,gz`) and sends differential PWM
(`M,<left_pwm>,<right_pwm>`) immediately on /cmd_vel updates.
"""

import math
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
import serial


class Esp32SerialBridge(Node):
    def __init__(self):
        super().__init__('esp32_serial_bridge')

        self.declare_parameter('port', '/dev/esp32_car')
        self.declare_parameter('baudrate', 460800)
        self.declare_parameter('imu_frame_id', 'imu_link')
        self.declare_parameter('wheel_separation', 0.18)
        self.declare_parameter('max_linear_vel', 0.45)
        self.declare_parameter('max_angular_vel', 2.0)
        self.declare_parameter('min_pwm', 120)
        self.declare_parameter('max_pwm', 255)
        self.declare_parameter('left_invert', False)
        self.declare_parameter('right_invert', False)
        self.declare_parameter('cmd_timeout_sec', 0.30)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.imu_frame_id = self.get_parameter('imu_frame_id').value
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.min_pwm = int(self.get_parameter('min_pwm').value)
        self.max_pwm = int(self.get_parameter('max_pwm').value)
        self.left_sign = -1 if self.get_parameter('left_invert').value else 1
        self.right_sign = -1 if self.get_parameter('right_invert').value else 1
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)

        self._lock = threading.Lock()
        self._last_cmd_time = 0.0
        self._start_time = time.monotonic()
        self._last_rx_time = 0.0
        self._warned_no_rx = False
        self._target_l = 0
        self._target_r = 0
        self._running = True

        self.ser = self._open_serial_no_reset(self.port, self.baudrate)
        time.sleep(0.08)
        self.ser.reset_input_buffer()

        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', imu_qos)

        # BEST_EFFORT KeepLast(1) accepts both BEST_EFFORT and RELIABLE publishers with zero backlog
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, cmd_qos)

        self.keepalive_timer = self.create_timer(0.04, self._keepalive_cb)
        self.health_timer = self.create_timer(2.0, self._health_cb)

        self._reader_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
        self._reader_thread.start()

        self.get_logger().info(
            f'ESP32 serial bridge ready on {self.port} @ {self.baudrate} baud'
        )

    def _open_serial_no_reset(self, port: str, baud: int) -> serial.Serial:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.2
        ser.dtr = False
        ser.rts = False
        ser.open()
        try:
            attrs = termios.tcgetattr(ser.fd)
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(ser.fd, termios.TCSANOW, attrs)
        except Exception:
            pass
        ser.reset_input_buffer()
        return ser

    def _vel_to_pwm(self, norm: float) -> int:
        if abs(norm) < 0.03:
            return 0
        norm = max(-1.0, min(1.0, norm))
        mag = self.min_pwm + abs(norm) * (self.max_pwm - self.min_pwm)
        return int(round(math.copysign(mag, norm)))

    def _send_pwm(self, left_pwm: int, right_pwm: int):
        cmd = f'M,{left_pwm},{right_pwm}\n'.encode('ascii') if (left_pwm or right_pwm) else b'S\n'
        with self._lock:
            if self.ser.is_open:
                self.ser.write(cmd)

    def cmd_cb(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z

        lin_norm = v / self.max_lin if self.max_lin > 0.0 else 0.0
        ang_norm = w / self.max_ang if self.max_ang > 0.0 else 0.0

        norm_l = lin_norm - ang_norm
        norm_r = lin_norm + ang_norm
        peak = max(abs(norm_l), abs(norm_r), 1.0)
        norm_l /= peak
        norm_r /= peak

        pwm_l = self._vel_to_pwm(norm_l) * self.left_sign
        pwm_r = self._vel_to_pwm(norm_r) * self.right_sign

        self._target_l = pwm_l
        self._target_r = pwm_r
        self._last_cmd_time = time.monotonic()
        self._send_pwm(pwm_l, pwm_r)

    def _health_cb(self):
        now = time.monotonic()
        if self._last_rx_time == 0.0 and (now - self._start_time) > 3.5 and not self._warned_no_rx:
            self._warned_no_rx = True
            self.get_logger().warn(
                f'No data from ESP32 on {self.port} after 3.5s — check L298N / 18650 battery power!'
            )

    def _keepalive_cb(self):
        if self._target_l == 0 and self._target_r == 0:
            return
        if (time.monotonic() - self._last_cmd_time) > self.cmd_timeout:
            self._target_l = 0
            self._target_r = 0
            self._send_pwm(0, 0)
        else:
            self._send_pwm(self._target_l, self._target_r)

    def _serial_reader_loop(self):
        while self._running and rclpy.ok():
            try:
                raw = self.ser.readline()
            except Exception as exc:
                if self._running:
                    self.get_logger().warn(f'Serial read error: {exc}')
                time.sleep(0.05)
                continue

            if not raw:
                continue
            line = raw.decode('ascii', errors='ignore').strip()
            if not line:
                continue
            self._last_rx_time = time.monotonic()
            if self._warned_no_rx:
                self._warned_no_rx = False
                self.get_logger().info('ESP32 serial stream active.')

            if line.startswith('I,'):
                parts = line.split(',')
                if len(parts) != 7:
                    continue
                try:
                    ax, ay, az, gx, gy, gz = (float(x) for x in parts[1:])
                except ValueError:
                    continue

                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = self.imu_frame_id
                msg.orientation_covariance[0] = -1.0

                msg.angular_velocity.x = gx
                msg.angular_velocity.y = gy
                msg.angular_velocity.z = gz
                msg.angular_velocity_covariance = [
                    1e-5, 0.0, 0.0,
                    0.0, 1e-5, 0.0,
                    0.0, 0.0, 1e-5,
                ]

                msg.linear_acceleration.x = ax
                msg.linear_acceleration.y = ay
                msg.linear_acceleration.z = az
                msg.linear_acceleration_covariance = [
                    5e-3, 0.0, 0.0,
                    0.0, 5e-3, 0.0,
                    0.0, 0.0, 5e-3,
                ]
                self.imu_pub.publish(msg)
            elif line.startswith('#'):
                self.get_logger().info(f'[ESP32] {line[1:].strip()}')

    def destroy_node(self):
        self._running = False
        try:
            self._send_pwm(0, 0)
            time.sleep(0.02)
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
