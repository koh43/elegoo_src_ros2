import threading
import time

import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from cv_bridge import CvBridge
from utils import ros2_utils


class PUB_CAM_PI(Node):
    """Raspberry Pi camera (libcamera/picamera2) publisher.

    Captures in a thread and publishes the latest frame on a timer, like
    pub_cam_raw. Frames are rotated by params['rotate_k'] quarter turns
    (np.rot90 convention) to correct the physical camera orientation.
    The rectified topic carries the same frames, undistorted when
    calibration matrices are provided in params.
    """

    def __init__(self, params):
        super().__init__(params["node_name"])
        self.params = params
        self.frame_id = params["frame_id"]
        self.rotate_k = params.get('rotate_k', 0) % 4
        self.calib_K = params.get('calib_K')
        self.calib_dist = params.get('calib_dist')
        self.calib_newK = params.get('calib_newK')
        qos_profile = ros2_utils.custom_qos_profile(params["queue_size"])
        self.br = CvBridge()
        self.pub_img_raw = self.create_publisher(
            CompressedImage, 'raw/image_color', qos_profile
        )
        self.pub_img_rect = self.create_publisher(
            CompressedImage, 'rect/image_color', qos_profile
        )
        self.lock = threading.Lock()
        self.latest_frame = None
        self.frame_seq = 0
        self.published_seq = 0
        self.running = True
        self.camera = None
        self.capture_thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.capture_thread.start()
        self.timer = self.create_timer(1 / params['fps'], self.callback)

    def open_camera(self):
        from libcamera import controls
        from picamera2 import Picamera2

        cam = Picamera2()
        config = cam.create_video_configuration(
            main={"format": "RGB888", "size": (self.params['width'], self.params['height'])}
        )
        cam.configure(config)
        ctrl = {
            "AeEnable": True,
            "AwbEnable": True,
        }
        if self.params.get('af_mode') == 'manual':
            ctrl["AfMode"] = controls.AfModeEnum.Manual
            ctrl["LensPosition"] = float(self.params.get('lens_position', 0.0))
        else:
            ctrl["AfMode"] = controls.AfModeEnum.Continuous
        cam.set_controls(ctrl)
        cam.start()
        return cam

    def capture_loop(self):
        while self.running:
            if self.camera is None:
                try:
                    self.camera = self.open_camera()
                    ros2_utils.loginfo(self, "picamera opened")
                except Exception as e:
                    ros2_utils.loginfo(self, f"picamera open failed: {e}")
                    time.sleep(0.5)
                    continue
            try:
                arr = self.camera.capture_array('main')
            except Exception as e:
                ros2_utils.loginfo(self, f"picamera capture failed: {e}")
                try:
                    self.camera.stop()
                    self.camera.close()
                except Exception:
                    pass
                self.camera = None
                continue
            if self.params.get('input_bgr'):
                # Measured on this libcamera build: RGB888 arrays arrive in
                # BGR channel order despite the format name.
                frame = arr
            else:
                frame = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            if self.rotate_k:
                frame = np.rot90(frame, self.rotate_k).copy()
            with self.lock:
                self.latest_frame = frame
                self.frame_seq += 1

    def callback(self):
        with self.lock:
            if self.latest_frame is None or self.frame_seq == self.published_seq:
                return
            frame = self.latest_frame
            self.published_seq = self.frame_seq
        rect = frame
        if self.calib_K is not None and self.calib_dist is not None:
            h, w = frame.shape[:2]
            newK = self.calib_newK
            if newK is None:
                newK, _ = cv2.getOptimalNewCameraMatrix(
                    np.array(self.calib_K, dtype=np.float64),
                    np.array(self.calib_dist, dtype=np.float64),
                    (w, h), 1, (w, h)
                )
            rect = cv2.undistort(
                frame,
                np.array(self.calib_K, dtype=np.float64),
                np.array(self.calib_dist, dtype=np.float64),
                None, np.array(newK, dtype=np.float64)
            )
        for pub, img in ((self.pub_img_raw, frame), (self.pub_img_rect, rect)):
            msg = self.br.cv2_to_compressed_imgmsg(img)
            msg.header.frame_id = self.frame_id
            msg.header.stamp = ros2_utils.now(self)
            pub.publish(msg)

    def destroy_node(self):
        self.running = False
        if self.camera is not None:
            try:
                self.camera.stop()
                self.camera.close()
            except Exception:
                pass
            self.camera = None
        return super().destroy_node()
