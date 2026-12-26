# ROS
from rclpy.node import Node
from geometry_msgs.msg import Twist

# Python
import socket
import time

# Custom
from utils import ros2_utils

class PUB_SERIAL_CMD(Node):
    def __init__(self, params):
        super().__init__(params['node_name'])
        self.esp_ip = params['esp_ip']
        self.udp_port = params['udp_port']
        self.max_pwm = params['max_pwm']
        # Assumed until measured on the car (see VO bench test).
        self.max_linear = params['max_linear']   # m/s commanded at max_pwm
        self.max_angular = params['max_angular'] # rad/s commanded at full differential
        self.watchdog_s = params['watchdog_s']
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.last_cmd_time = time.monotonic()
        self.stopped = True
        qos_profile = ros2_utils.custom_qos_profile(params['queue_size'])
        self.sub_cmd = ros2_utils.subscriber(
            self, Twist, "cmd_vel", self.cmd_cb, qos_profile
        )
        self.timer = ros2_utils.timer(self, 0.1, self.timer_cb)
        self.send_drive(0, 0)
        ros2_utils.loginfo(self, "pub_serial_cmd ready")

    def send_drive(self, left_pwm, right_pwm):
        left_pwm = max(-255, min(255, int(round(left_pwm))))
        right_pwm = max(-255, min(255, int(round(right_pwm))))
        data = f"drive:{left_pwm},{right_pwm}".encode()
        self.sock.sendto(data, (self.esp_ip, self.udp_port))

    def cmd_cb(self, msg):
        lin = msg.linear.x / self.max_linear
        ang = msg.angular.z / self.max_angular
        left = (lin - ang) * self.max_pwm
        right = (lin + ang) * self.max_pwm
        self.send_drive(left, right)
        self.last_cmd_time = time.monotonic()
        self.stopped = False

    def timer_cb(self):
        if not self.stopped and time.monotonic() - self.last_cmd_time > self.watchdog_s:
            self.send_drive(0, 0)
            self.stopped = True
            ros2_utils.loginfo(self, "cmd_vel watchdog timeout: stopped")
