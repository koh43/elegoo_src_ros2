import os
import json
import time
import cv2
import numpy as np

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from utils import ros2_utils

class TEACH_RECORD(Node):
    def __init__(self, params):
        super().__init__(params['node_name'])
        self.route_dir = os.path.expanduser(params['route_dir'])
        os.makedirs(os.path.join(self.route_dir, 'frames'), exist_ok=True)
        os.makedirs(os.path.join(self.route_dir, 'des'), exist_ok=True)
        self.interval = params['keyframe_interval_s']
        self.orb = cv2.ORB_create(nfeatures=2000)
        self.br = CvBridge()
        self.last_cmd = Twist()
        self.idx = 0
        self.last_t = 0.0
        self.meta = []
        qos_profile = ros2_utils.custom_qos_profile(5)
        ros2_utils.subscriber(self, Twist, params['cmd_topic'], self.cmd_cb, qos_profile)
        ros2_utils.subscriber(self, CompressedImage, params['img_topic'], self.img_cb, qos_profile)
        ros2_utils.loginfo(self, f"teach_record -> {self.route_dir}")

    def cmd_cb(self, msg):
        self.last_cmd = msg

    def img_cb(self, msg):
        now = time.time()
        if now - self.last_t < self.interval:
            return
        if self.idx > 0 and abs(self.last_cmd.linear.x) < 0.005 and abs(self.last_cmd.angular.z) < 0.005:
            return
        img = self.br.compressed_imgmsg_to_cv2(msg)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        kp, des = self.orb.detectAndCompute(gray, None)
        if des is None or len(kp) < 20:
            return
        self.last_t = now
        cv2.imwrite(os.path.join(self.route_dir, 'frames', f'{self.idx:04d}.jpg'), img)
        np.save(os.path.join(self.route_dir, 'des', f'{self.idx:04d}.npy'), des)
        np.save(os.path.join(self.route_dir, 'des', f'{self.idx:04d}_kp.npy'),
                np.array([k.pt for k in kp], dtype=np.float32))
        self.meta.append({
            'idx': self.idx,
            't': now,
            'n_kp': len(kp),
            'cmd_linear_x': float(self.last_cmd.linear.x),
            'cmd_angular_z': float(self.last_cmd.angular.z),
        })
        with open(os.path.join(self.route_dir, 'meta.json'), 'w') as f:
            json.dump(self.meta, f, indent=1)
        ros2_utils.loginfo(self, f"keyframe {self.idx} ({len(kp)} kp)")
        self.idx += 1
