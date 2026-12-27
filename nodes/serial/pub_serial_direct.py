import threading
import time

import serial
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist

from elegoo_src_ros2_interfaces.msg import Ultrasonic, Voltage, LineTracker
from utils import ros2_utils


class PUB_SERIAL_DIRECT(Node):
    """Direct USB serial link to the Arduino (no ESP32 bridge).

    Publishes the same raw topics as pub_serial_raw and accepts the same
    cmd_vel as pub_serial_cmd. One process owns the serial port.
    """

    def __init__(self, params):
        super().__init__(params['node_name'])
        qos_profile = ros2_utils.custom_qos_profile(params['queue_size'])
        self.pub_imu = ros2_utils.publisher(self, Imu, "raw/imu", qos_profile)
        self.pub_ultrasonic = ros2_utils.publisher(
            self, Ultrasonic, "raw/ultrasonic", qos_profile
        )
        self.pub_voltage = ros2_utils.publisher(
            self, Voltage, "raw/voltage", qos_profile
        )
        self.pub_line_tracker = ros2_utils.publisher(
            self, LineTracker, "raw/linetracker", qos_profile
        )
        self.sub_cmd = ros2_utils.subscriber(
            self, Twist, "cmd_vel", self.cmd_cb, qos_profile
        )
        self.max_pwm = params['max_pwm']
        self.max_linear = params['max_linear']
        self.max_angular = params['max_angular']
        self.watchdog_s = params['watchdog_s']
        self.last_cmd_time = time.monotonic()
        self.stopped = True
        self.serial_lock = threading.Lock()
        self.serial_port = serial.Serial(
            params['serial_port'], params['baud'], timeout=0.05
        )
        self.read_buffer = bytearray()
        self.load_constants()
        self.cov_target = params['num_calib_samples']
        self.cov_acc = []
        self.cov_gyro = []
        self.timer = ros2_utils.timer(self, 1 / params['max_hz'], self.callback)
        self.send_drive(0, 0)
        ros2_utils.loginfo(
            self, f"pub_serial_direct ready on {params['serial_port']}"
        )

    def load_constants(self):
        self.accel_sensitivity = 16384.0  # 2g
        self.gyro_sensitivity = 131.0  # +/-250 deg/s
        self.gravity = 9.80665
        self.deg2rad = np.pi / 180.0
        # Stationary variances measured 2026-12-24 (car still, firmware calibrated).
        # Replaced automatically once enough live samples are collected.
        self.acc_cov = [
            0.00138, 0, 0,
            0, 0.00098, 0,
            0, 0, 0.00256
        ]
        self.gyro_cov = [
            3.6e-06, 0, 0,
            0, 3.0e-06, 0,
            0, 0, 3.7e-06
        ]

    def read_latest(self):
        with self.serial_lock:
            waiting = self.serial_port.in_waiting
            if waiting:
                self.read_buffer += self.serial_port.read(waiting)
        latest = None
        while b'\n' in self.read_buffer:
            line, sep, rest = self.read_buffer.partition(b'\n')
            self.read_buffer = bytearray(rest)
            try:
                latest = line.decode()
            except UnicodeDecodeError:
                pass
        return latest

    def collect_cov_sample(self, imu_vals):
        if len(self.cov_acc) >= self.cov_target:
            return
        self.cov_acc.append(
            [float(v) / self.accel_sensitivity * self.gravity for v in imu_vals[:3]]
        )
        self.cov_gyro.append(
            [float(v) / self.gyro_sensitivity * self.deg2rad for v in imu_vals[3:]]
        )
        if len(self.cov_acc) >= self.cov_target:
            acc_var = np.var(np.array(self.cov_acc), axis=0)
            gyro_var = np.var(np.array(self.cov_gyro), axis=0)
            self.acc_cov = [
                acc_var[0], 0, 0,
                0, acc_var[1], 0,
                0, 0, acc_var[2]
            ]
            self.gyro_cov = [
                gyro_var[0], 0, 0,
                0, gyro_var[1], 0,
                0, 0, gyro_var[2]
            ]
            ros2_utils.loginfo(self, "IMU covariance updated from live samples")

    def get_data(self, data):
        sensor_data = {}
        for sensor_raw_str in data.split('%')[:-1]:
            parts = sensor_raw_str.split(':')
            if len(parts) != 2:
                continue
            sensor_name, sensor_data_str = parts
            try:
                sensor_data[sensor_name] = [float(x) for x in sensor_data_str.split(',')]
            except ValueError:
                continue
        return sensor_data

    def send_drive(self, left_pwm, right_pwm):
        left_pwm = max(-255, min(255, int(round(left_pwm))))
        right_pwm = max(-255, min(255, int(round(right_pwm))))
        data = f"drive:{left_pwm},{right_pwm}\n".encode()
        with self.serial_lock:
            self.serial_port.write(data)

    def cmd_cb(self, msg):
        lin = msg.linear.x / self.max_linear
        ang = msg.angular.z / self.max_angular
        left = (lin - ang) * self.max_pwm
        right = (lin + ang) * self.max_pwm
        self.send_drive(left, right)
        self.last_cmd_time = time.monotonic()
        self.stopped = False

    def callback(self):
        if not self.stopped and time.monotonic() - self.last_cmd_time > self.watchdog_s:
            self.send_drive(0, 0)
            self.stopped = True
            ros2_utils.loginfo(self, "cmd_vel watchdog timeout: stopped")
        decoded_data = self.read_latest()
        if decoded_data is None:
            return
        sensor_data = self.get_data(decoded_data)
        if 'IMU' in sensor_data.keys():
            self.collect_cov_sample(sensor_data['IMU'])
            msg = Imu()
            msg.header.frame_id = "my_src"
            msg.header.stamp = ros2_utils.now(self)
            msg.linear_acceleration.x = (float(sensor_data['IMU'][0]) / self.accel_sensitivity) * self.gravity
            msg.linear_acceleration.y = (float(sensor_data['IMU'][1]) / self.accel_sensitivity) * self.gravity
            msg.linear_acceleration.z = (float(sensor_data['IMU'][2]) / self.accel_sensitivity) * self.gravity
            msg.linear_acceleration_covariance = self.acc_cov
            msg.angular_velocity.x = float(sensor_data['IMU'][3]) / self.gyro_sensitivity * self.deg2rad
            msg.angular_velocity.y = float(sensor_data['IMU'][4]) / self.gyro_sensitivity * self.deg2rad
            msg.angular_velocity.z = float(sensor_data['IMU'][5]) / self.gyro_sensitivity * self.deg2rad
            msg.angular_velocity_covariance = self.gyro_cov
            self.pub_imu.publish(msg)
        if 'US' in sensor_data.keys():
            msg = Ultrasonic()
            msg.stamp = ros2_utils.now(self)
            msg.data = float(sensor_data['US'][0])
            self.pub_ultrasonic.publish(msg)
        if 'V' in sensor_data.keys():
            msg = Voltage()
            msg.stamp = ros2_utils.now(self)
            msg.data = float(sensor_data['V'][0])
            self.pub_voltage.publish(msg)
        if 'LT' in sensor_data.keys():
            msg = LineTracker()
            msg.stamp = ros2_utils.now(self)
            msg.l = float(sensor_data['LT'][0])
            msg.m = float(sensor_data['LT'][1])
            msg.r = float(sensor_data['LT'][2])
            self.pub_line_tracker.publish(msg)
