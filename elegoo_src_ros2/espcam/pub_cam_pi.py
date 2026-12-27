import rclpy

from nodes.espcam import pub_cam_pi

def main(args=None):
    rclpy.init(args=args)

    params = {
        'node_name': 'pub_cam_pi',
        'queue_size': 5,
        'frame_id': 'picam',
        'width': 640,
        'height': 480,
        'fps': 15,
        # np.rot90 quarter turns applied to captured frames (0 = as captured).
        'rotate_k': 0,
        'af_mode': 'continuous',
        # True on this libcamera build (measured): captured arrays are BGR.
        'input_bgr': True,
        'lens_position': 0.0,
        # Set calib_K / calib_dist / calib_newK (nested lists) after a
        # chessboard calibration of the Pi camera to undistort the rect topic.
        'calib_K': None,
        'calib_dist': None,
        'calib_newK': None,
    }
    app = pub_cam_pi.PUB_CAM_PI(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
