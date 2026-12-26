import rclpy

from nodes.espcam import teach_repeat

def main(args=None):
    rclpy.init(args=args)

    params = {
        'node_name': 'teach_repeat',
        'img_topic': '/espcam/rect/image_color',
        'cmd_topic': '/arduino/serial/cmd_vel',
        'route_dir': '~/elegoo_routes/route1',
        'speed': 0.06,
        'drive_time_s': 0.4,
        'steer_gain': 0.8,
        'lateral_gain': 0.0,
        'max_angular': 0.35,
        'min_matches': 40,
        'match_max_dist': 50,
        'advance_ticks': 3,
        'advance_cooldown_s': 0.5,
        'yaw_damp_gain': 0.15,
        'imu_topic': '/arduino/serial/filt/imu',
        'lost_timeout_s': 5.0,
        'us_topic': '/arduino/serial/raw/ultrasonic',
        'us_guard_dist': 0.5,
    }
    app = teach_repeat.TEACH_REPEAT(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
