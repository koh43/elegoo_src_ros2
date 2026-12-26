import rclpy

from nodes.serial import pub_serial_cmd

def main(args=None):
    rclpy.init(args=args)

    params = {
        "node_name": "pub_serial_cmd",
        "queue_size": 5,
        "esp_ip": "elegoo-cam.local",
        "udp_port": 9750,
        "max_pwm": 255,
        "max_linear": 0.5,
        "max_angular": 1.0,
        "watchdog_s": 0.5,
    }
    app = pub_serial_cmd.PUB_SERIAL_CMD(params)

    rclpy.spin(app)
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
