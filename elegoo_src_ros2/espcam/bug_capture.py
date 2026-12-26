import rclpy

from nodes.espcam import bug_capture

def main(args=None):
    rclpy.init(args=args)

    params = {
        'node_name': 'bug_capture',
        'img_topic': '/espcam/rect/image_color',
        'cmd_topic': '/arduino/serial/cmd_vel',
        'us_topic': '/arduino/serial/raw/ultrasonic',
        'imu_topic': '/arduino/serial/raw/imu',
        'out_dir': '~/elegoo_maps/bug1_map1',
        'stream_mode': True,
        'forward_cmd': 0.07,
        'wall_stop_dist': 0.55,
        'wall_stop_dist2': 0.9,
        'wall_clear_dist': 0.70,
        'turn_yaw_deg': 90.0,
        'leg_timeout_s': 90.0,
        'max_legs': 8,
        'capture_min_interval_s': 1.0,
        'capture_max_interval_s': 2.5,
        'novelty_matches': 160,
        'start_match_threshold': 150,
        'match_max_dist': 50,
    }
    app = bug_capture.BUG_CAPTURE(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
