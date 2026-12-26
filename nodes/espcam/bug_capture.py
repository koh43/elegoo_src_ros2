import os
import json
import time
import cv2
import numpy as np

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Imu
from elegoo_src_ros2_interfaces.msg import Ultrasonic
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from utils import ros2_utils

class BUG_CAPTURE(Node):
    def __init__(self, params):
        super().__init__(params['node_name'])
        out_dir = os.path.expanduser(params['out_dir'])
        if os.path.isdir(out_dir) and os.listdir(out_dir):
            out_dir = out_dir + time.strftime("_%Y%m%d_%H%M%S")
        self.out_dir = out_dir
        self.frames_dir = os.path.join(out_dir, "frames")
        os.makedirs(self.frames_dir, exist_ok=True)
        self.stream_mode = params.get('stream_mode', False)
        self.forward_cmd = params.get('forward_cmd', 0.09)
        self.wall_stop_dist = params.get('wall_stop_dist', 0.55)
        self.wall_stop_dist2 = params.get('wall_stop_dist2', 1.0)
        self.wall_clear_dist = params.get('wall_clear_dist', 0.70)
        self.turn_sign = 1.0
        self.turn_yaw_deg = params.get('turn_yaw_deg', 90.0)
        self.leg_timeout_s = params.get('leg_timeout_s', 90.0)
        self.max_legs = params.get('max_legs', 8)
        self.capture_min_interval_s = params.get('capture_min_interval_s', 1.0)
        self.capture_max_interval_s = params.get('capture_max_interval_s', 2.5)
        self.novelty_matches = params.get('novelty_matches', 160)
        self.start_match_threshold = params.get('start_match_threshold', 150)
        self.match_max_dist = params.get('match_max_dist', 50)
        self.orb = cv2.ORB_create(nfeatures=2000)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.br = CvBridge()
        self.latest_img = None
        self.us_dist = None
        self.us_t = 0.0
        self.gyro_ema = 0.0
        self.state = "init"
        self.done = False
        self.start_des = None
        self.last_des = None
        self.frame_idx = 0
        self.leg_captures = {}
        self.last_capture_t = 0.0
        self.last_orb_t = 0.0
        self.leg = 0
        self.leg_start_t = time.monotonic()
        self.drive_since_t = time.monotonic()
        self.yaw_accum_deg = 0.0
        self.turn_yaw_deg_done = 0.0
        self.turn_start_t = 0.0
        self.turn_first = True
        self.last_tick_t = time.monotonic()
        qos_profile = ros2_utils.custom_qos_profile(5)
        ros2_utils.subscriber(self, CompressedImage, params['img_topic'], self.img_cb, qos_profile)
        ros2_utils.subscriber(self, Ultrasonic, params.get('us_topic', '/arduino/serial/raw/ultrasonic'), self.us_cb, qos_profile)
        ros2_utils.subscriber(self, Imu, params.get('imu_topic', '/arduino/serial/raw/imu'), self.imu_cb, qos_profile)
        self.pub_cmd = ros2_utils.publisher(self, Twist, params['cmd_topic'], qos_profile)
        self.timer = ros2_utils.timer(self, 0.1, self.control_cb)
        ros2_utils.loginfo(self, f"bug_capture: out_dir={out_dir} state=init")

    def img_cb(self, msg):
        self.latest_img = self.br.compressed_imgmsg_to_cv2(msg)

    def us_cb(self, msg):
        self.us_dist = float(msg.data)
        self.us_t = time.monotonic()

    def imu_cb(self, msg):
        self.gyro_ema = 0.8 * self.gyro_ema + 0.2 * float(msg.angular_velocity.z)

    def us_fresh(self):
        return self.us_dist is not None and (time.monotonic() - self.us_t) < 1.0

    def cur_stop_dist(self):
        if self.stream_mode and self.leg >= 5:
            return self.wall_stop_dist2
        return self.wall_stop_dist

    def us_blocked(self):
        now = time.monotonic()
        if self.us_fresh():
            return self.us_dist < self.cur_stop_dist()
        return self.us_dist is not None and self.us_dist < 0.75 and (now - self.us_t) < 3.0

    def us_clear(self):
        clear_dist = self.cur_stop_dist() + 0.15
        if self.us_fresh():
            return self.us_dist > clear_dist
        return self.us_dist is None or (time.monotonic() - self.us_t) >= 3.0

    def compute_des(self):
        if self.latest_img is None:
            return None
        gray = cv2.cvtColor(self.latest_img, cv2.COLOR_BGR2GRAY)
        kp, des = self.orb.detectAndCompute(gray, None)
        if des is None or len(kp) < 50:
            return None
        return des

    def count_matches(self, des_a, des_b):
        if des_a is None or des_b is None:
            return 0
        matches = self.bf.match(des_a, des_b)
        return len([m for m in matches if m.distance < self.match_max_dist])

    def save_frame(self, des, matches_last, matches_start, note):
        path = os.path.join(self.frames_dir, f"{self.frame_idx:04d}.jpg")
        cv2.imwrite(path, self.latest_img)
        entry = {
            "idx": self.frame_idx,
            "t": time.time(),
            "state": self.state,
            "leg": self.leg,
            "note": note,
            "us": self.us_dist,
            "gyro_ema": round(self.gyro_ema, 4),
            "matches_last": matches_last,
            "matches_start": matches_start,
        }
        with open(os.path.join(self.out_dir, "meta.jsonl"), "a") as f:
            f.write(json.dumps(entry) + "\n")
        ros2_utils.loginfo(self, f"capture {self.frame_idx} leg={self.leg} matches_last={matches_last} matches_start={matches_start} note={note}")
        self.frame_idx += 1
        self.leg_captures[self.leg] = self.leg_captures.get(self.leg, 0) + 1
        self.last_des = des
        self.last_capture_t = time.monotonic()

    def finish(self, reason):
        self.done = True
        self.state = "done"
        self.publish(0.0, 0.0)
        ros2_utils.loginfo(self, f"BUG1_{reason} legs={self.leg} frames={self.frame_idx} yaw_accum={self.yaw_accum_deg:.0f} out={self.out_dir}")

    def publish(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pub_cmd.publish(msg)

    def start_turn(self):
        self.state = "turn"
        self.turn_yaw_deg_done = 0.0
        self.turn_start_t = time.monotonic()
        self.turn_first = True
        if self.stream_mode:
            self.turn_sign = 1.0 if (self.leg + 1) <= 4 else -1.0
        else:
            self.turn_sign = 1.0
        side = "left" if self.turn_sign > 0 else "right"
        ros2_utils.loginfo(self, f"leg {self.leg} end (us={self.us_dist}), turning {side} {self.turn_yaw_deg:.0f} deg")

    def control_cb(self):
        now = time.monotonic()
        dt = now - self.last_tick_t
        self.last_tick_t = now
        if self.done:
            self.publish(0.0, 0.0)
            return

        if self.state == "init":
            if self.stream_mode:
                self.state = "drive"
                self.leg_start_t = now
                self.drive_since_t = now
                ros2_utils.loginfo(self, "stream mode: driving loop 1 (left turns, stop 0.55 m), bag records externally")
                return
            des = self.compute_des()
            if des is None:
                self.publish(0.0, 0.0)
                return
            self.start_des = des
            self.state = "drive"
            self.leg_start_t = now
            self.drive_since_t = now
            self.save_frame(des, -1, -1, "start")
            return

        if self.state == "turn":
            self.turn_yaw_deg_done += np.degrees(self.gyro_ema * dt) * self.turn_sign
            if self.turn_first:
                cmd_ang = 0.24
                self.turn_first = False
            else:
                cmd_ang = float(np.clip(0.19 + 0.6 * (0.15 - abs(self.gyro_ema)), 0.15, 0.30))
            self.publish(0.0, cmd_ang * self.turn_sign)
            turn_elapsed = now - self.turn_start_t
            if self.turn_yaw_deg_done >= self.turn_yaw_deg - 5.0 or turn_elapsed > 25.0:
                self.publish(0.0, 0.0)
                self.us_dist = None
                self.us_t = 0.0
                self.yaw_accum_deg += self.turn_yaw_deg_done
                self.leg += 1
                self.state = "drive"
                self.leg_start_t = now
                self.drive_since_t = now
                ros2_utils.loginfo(self, f"turn done yaw={self.turn_yaw_deg_done:.0f} leg={self.leg} yaw_accum={self.yaw_accum_deg:.0f}")
                if self.stream_mode and self.leg == 5:
                    ros2_utils.loginfo(self, f"loop 2: right turns, stop {self.wall_stop_dist2} m")
                if self.stream_mode and self.leg >= 9:
                    self.finish("COMPLETE")
                elif self.stream_mode and self.leg >= 12:
                    self.finish("STOP")
                elif not self.stream_mode and self.leg >= self.max_legs:
                    self.finish("STOP")
            return

        # drive state
        if self.us_blocked() or (now - self.leg_start_t) > self.leg_timeout_s:
            self.publish(0.0, 0.0)
            self.start_turn()
            return

        self.publish(self.forward_cmd, 0.0)

        if self.stream_mode:
            return

        # capture decisions only while driving straight, settled after a turn
        if (now - self.drive_since_t) < 0.5:
            return
        since_capture = now - self.last_capture_t
        if since_capture < self.capture_min_interval_s:
            return
        if (now - self.last_orb_t) < 0.5:
            return
        self.last_orb_t = now
        des = self.compute_des()
        if des is None:
            return
        matches_last = self.count_matches(des, self.last_des)
        matches_start = self.count_matches(des, self.start_des)
        if self.leg >= 4 and self.yaw_accum_deg >= 340.0 and matches_start >= self.start_match_threshold:
            self.save_frame(des, matches_last, matches_start, "loop_close")
            self.finish("COMPLETE")
            return
        loop_ok = all(self.leg_captures.get(l, 0) >= 2 for l in (1, 2, 3, 4))
        if loop_ok and self.yaw_accum_deg >= 350.0 and since_capture >= self.capture_max_interval_s:
            self.save_frame(des, matches_last, matches_start, "full_loop")
            self.finish("COMPLETE")
            return
        if matches_last < self.novelty_matches or since_capture >= self.capture_max_interval_s:
            self.save_frame(des, matches_last, matches_start, "drive")
