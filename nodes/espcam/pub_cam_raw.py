import threading
import time

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from cv_bridge import CvBridge
from utils import esp_cam_utils, ros2_utils

class PUB_CAM_RAW(Node):
    def __init__(self, params):
        super().__init__(params["node_name"])
        self.params = params
        self.frame_id = params["frame_id"]
        qos_profile = ros2_utils.custom_qos_profile(params["queue_size"])
        self.br = CvBridge()
        self.pub_img_color = self.create_publisher(
            CompressedImage, 'raw/image_color', qos_profile
        )
        self.camera = esp_cam_utils.init_camera(params)
        self.lock = threading.Lock()
        self.latest_frame = None
        self.frame_seq = 0
        self.published_seq = 0
        self.running = True
        self.capture_thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.capture_thread.start()
        self.timer = self.create_timer(1/params['fps'], self.callback)

    def capture_loop(self):
        while self.running:
            if self.camera is None or not self.camera.isOpened():
                try:
                    self.camera = esp_cam_utils.init_camera(self.params)
                    if self.camera is not None and self.camera.isOpened():
                        ros2_utils.loginfo(self, "camera (re)opened")
                except Exception:
                    pass
                time.sleep(0.5)
                continue
            ret, frame = self.camera.read()
            if not ret:
                self.camera.release()
                self.camera = None
                continue
            with self.lock:
                self.latest_frame = frame
                self.frame_seq += 1

    def callback(self):
        with self.lock:
            if self.latest_frame is None or self.frame_seq == self.published_seq:
                return
            frame = self.latest_frame
            self.published_seq = self.frame_seq
        color_msg = self.br.cv2_to_compressed_imgmsg(frame)
        color_msg.header.frame_id = self.frame_id
        color_msg.header.stamp = ros2_utils.now(self)
        self.pub_img_color.publish(color_msg)
