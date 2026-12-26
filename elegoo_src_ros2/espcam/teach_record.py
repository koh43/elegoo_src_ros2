import rclpy

from nodes.espcam import teach_record

def main(args=None):
    rclpy.init(args=args)

    params = {
        'node_name': 'teach_record',
        'img_topic': '/espcam/rect/image_color',
        'cmd_topic': '/arduino/serial/cmd_vel',
        'route_dir': '~/elegoo_routes/route1',
        'keyframe_interval_s': 0.35,
    }
    app = teach_record.TEACH_RECORD(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
