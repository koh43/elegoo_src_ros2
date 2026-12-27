import rclpy

from nodes.serial import pub_serial_direct

def main(args=None):
    rclpy.init(args=args)

    params = {
        "node_name": "pub_serial_direct",
        "queue_size": 5,
        "serial_port": "/dev/ttyUSB0",
        "baud": 115200,
        "max_hz": 200,
        "num_calib_samples": 1000,
        "max_pwm": 255,
        "max_linear": 0.5,
        "max_angular": 1.0,
        "watchdog_s": 0.5,
    }
    app = pub_serial_direct.PUB_SERIAL_DIRECT(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
