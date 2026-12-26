import os
import json
import time
from collections import deque
import cv2
import numpy as np

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Imu
from elegoo_src_ros2_interfaces.msg import Ultrasonic
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from utils import ros2_utils

class TEACH_REPEAT(Node):
    def __init__(self, params):
        super().__init__(params['node_name'])
        self.route_dir = os.path.expanduser(params['route_dir'])
        self.speed = params['speed']
        self.drive_time = params['drive_time_s']
        self.yaw_gain = params['steer_gain']
        self.lat_gain = params['lateral_gain']
        self.max_ang = params['max_angular']
        self.min_matches = params['min_matches']
        self.advance_ticks = params['advance_ticks']
        self.lost_timeout = params['lost_timeout_s']
        self.dry_run = params.get('dry_run', False)
        self.match_max_dist = params.get('match_max_dist', 50)
        self.us_topic = params.get('us_topic', '/arduino/serial/raw/ultrasonic')
        self.us_guard_dist = params.get('us_guard_dist', 0.5)
        self.us_dist = None
        self.us_t = 0.0
        self.us_guard_on = False
        self.advance_cooldown = params.get('advance_cooldown_s', 1.0)
        self.yaw_damp = params.get('yaw_damp_gain', 0.15)
        self.imu_topic = params.get('imu_topic', '/arduino/serial/filt/imu')
        self.last_advance_t = 0.0
        self.gyro_z = 0.0
        self.imu_t = 0.0
        self.orb = cv2.ORB_create(nfeatures=2000)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.br = CvBridge()
        self.keyframes = self.load_route()
        self.target = 0
        self.latest_img = None
        self.state = 'check'
        self.drive_until = 0.0
        self.ang_cmd = 0.0
        self.advance_count = 0
        self.complete_count = 0
        self.last_good_t = time.monotonic()
        self.lat_hist = deque(maxlen=5)
        self.done = False
        qos_profile = ros2_utils.custom_qos_profile(5)
        ros2_utils.subscriber(self, CompressedImage, params['img_topic'], self.img_cb, qos_profile)
        ros2_utils.subscriber(self, Ultrasonic, self.us_topic, self.us_cb, qos_profile)
        ros2_utils.subscriber(self, Imu, self.imu_topic, self.imu_cb, qos_profile)
        self.pub_cmd = ros2_utils.publisher(self, Twist, params['cmd_topic'], qos_profile)
        self.timer = ros2_utils.timer(self, 0.1, self.control_cb)
        ros2_utils.loginfo(self, f"teach_repeat v3 continuous: {len(self.keyframes)} keyframes loaded")

    def load_route(self):
        with open(os.path.join(self.route_dir, 'meta.json')) as f:
            meta = json.load(f)
        keyframes = []
        for entry in meta:
            i = entry['idx']
            keyframes.append({
                'des': np.load(os.path.join(self.route_dir, 'des', f'{i:04d}.npy')),
                'kp': np.load(os.path.join(self.route_dir, 'des', f'{i:04d}_kp.npy')),
                'cmd_lin': float(entry.get('cmd_linear_x', 0.0)),
                'cmd_ang': float(entry.get('cmd_angular_z', 0.0)),
            })
        return keyframes

    def img_cb(self, msg):
        self.latest_img = self.br.compressed_imgmsg_to_cv2(msg)

    def us_cb(self, msg):
        self.us_dist = float(msg.data)
        self.us_t = time.monotonic()

    def imu_cb(self, msg):
        self.gyro_z = float(msg.angular_velocity.z)
        self.imu_t = time.monotonic()

    def match(self, des_cur, kp_cur_xy, kf):
        if des_cur is None:
            return [], None, None
        good = [m for m in self.bf.match(des_cur, kf['des']) if m.distance < self.match_max_dist]
        if len(good) < 10:
            return good, None, None
        cur_pts = np.array([kp_cur_xy[m.queryIdx] for m in good], dtype=np.float32)
        kf_pts = np.array([kf['kp'][m.trainIdx] for m in good], dtype=np.float32)
        return good, cur_pts - kf_pts, kf_pts

    def steering(self, disp, kf_pts, width, height):
        dx_med = float(np.median(disp[:, 0])) / width
        near = disp[kf_pts[:, 1] > height * 0.6]
        far = disp[kf_pts[:, 1] <= height * 0.4]
        lateral = 0.0
        if len(near) >= 5 and len(far) >= 5:
            lateral = (float(np.median(near[:, 0])) - float(np.median(far[:, 0]))) / width
        return dx_med, lateral

    def stop(self, reason):
        self.done = True
        self.pub_cmd.publish(Twist())
        ros2_utils.loginfo(self, reason)

    def control_cb(self):
        if self.done or self.latest_img is None or not self.keyframes:
            return
        now = time.monotonic()

        # Continuous mode: localize and steer on every tick while moving.
        gray = cv2.cvtColor(self.latest_img, cv2.COLOR_BGR2GRAY)
        kp_cur, des_cur = self.orb.detectAndCompute(gray, None)
        if not kp_cur:
            return
        kp_cur_xy = np.array([k.pt for k in kp_cur], dtype=np.float32)
        height, width = gray.shape

        good_cur, disp_cur, kf_pts = self.match(des_cur, kp_cur_xy, self.keyframes[self.target])
        good_next, disp_next, kf_pts_next = [], None, None
        if self.target + 1 < len(self.keyframes):
            good_next, disp_next, kf_pts_next = self.match(
                des_cur, kp_cur_xy, self.keyframes[self.target + 1])

        # Debounced advance: next keyframe must win several checks in a row,
        # and at least the cooldown must pass after the previous advance.
        can_advance = (now - self.last_advance_t) >= self.advance_cooldown
        if can_advance and good_next and len(good_next) > max(self.min_matches, len(good_cur)):
            self.advance_count += 1
        else:
            self.advance_count = 0
        if self.advance_count >= self.advance_ticks:
            self.target += 1
            self.advance_count = 0
            self.last_advance_t = now
            good_cur, disp_cur, kf_pts = good_next, disp_next, kf_pts_next
            ros2_utils.loginfo(self, f"target keyframe {self.target}/{len(self.keyframes) - 1}")

        matched_cur = len(good_cur) >= self.min_matches and disp_cur is not None
        matched_next = len(good_next) >= self.min_matches and disp_next is not None

        # Completion: sustained good match at the final keyframe.
        if self.target >= len(self.keyframes) - 1 and matched_cur:
            self.complete_count += 1
            if self.complete_count >= 2:
                self.stop("route complete at final keyframe, stopped")
                return
        else:
            self.complete_count = 0

        if matched_cur or matched_next:
            self.last_good_t = now
        elif now - self.last_good_t > self.lost_timeout:
            self.stop("lost: no match for too long, stopped")
            return

        dx_med = 0.0
        lateral = 0.0
        # Lookahead steering only when the next keyframe matches at least as
        # strongly as the current one; weak next matches give false heading errors.
        use_next = matched_next and len(good_next) >= len(good_cur)
        if use_next:
            dx_med, lateral_raw = self.steering(disp_next, kf_pts_next, float(width), float(height))
        elif matched_cur:
            dx_med, lateral_raw = self.steering(disp_cur, kf_pts, float(width), float(height))
        if matched_cur or matched_next:
            self.lat_hist.append(lateral_raw)
            lateral = float(np.median(self.lat_hist))
            gyro_fresh = self.gyro_z if now - self.imu_t < 0.5 else 0.0
            ang = -(self.yaw_gain * dx_med + self.lat_gain * lateral) - self.yaw_damp * gyro_fresh
            self.ang_cmd = max(-self.max_ang, min(self.max_ang, ang))
        ros2_utils.loginfo(self, f"check target={self.target} matches={len(good_cur)}/{len(good_next)} dx_med={dx_med:.3f} lateral={lateral:.3f} gyro={self.gyro_z:.3f} ang={self.ang_cmd:.3f} adv={self.advance_count}")
        cmd = Twist()
        if (matched_cur or matched_next) and not self.dry_run:
            # Keyframes recorded during a pivot in place (no forward command,
            # clear turn command) are followed by pivoting, not forward driving.
            kf = self.keyframes[self.target]
            if abs(kf['cmd_lin']) < 0.01 and abs(kf['cmd_ang']) > 0.10:
                pivot_sign = 1.0 if kf['cmd_ang'] > 0 else -1.0
                gyro_now = self.gyro_z if now - self.imu_t < 0.5 else 0.0
                mag = min(0.18, max(0.15, 0.16 + 0.6 * (0.15 - abs(gyro_now))))
                cmd.linear.x = 0.0
                cmd.angular.z = mag * pivot_sign
            else:
                cmd.linear.x = self.speed
                cmd.angular.z = self.ang_cmd
            guard = (self.us_dist is not None and now - self.us_t < 1.0
                     and self.us_dist < self.us_guard_dist)
            if guard:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.25
                if not self.us_guard_on:
                    ros2_utils.loginfo(self, f"ultrasonic guard: dist={self.us_dist:.2f} m, rotating")
            self.us_guard_on = guard
        self.pub_cmd.publish(cmd)
