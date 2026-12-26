import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('teleop_keys')
    pub = node.create_publisher(Twist, '/arduino/serial/cmd_vel', 5)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print("W/S forward/back, A/D turn left/right, SPACE stop, Q quit")
    try:
        tty.setraw(fd)
        while rclpy.ok():
            ch = sys.stdin.read(1)
            cmd = Twist()
            if ch == 'q':
                break
            elif ch == 'w':
                cmd.linear.x = 0.30
            elif ch == 's':
                cmd.linear.x = -0.20
            elif ch == 'a':
                cmd.angular.z = 0.6
            elif ch == 'd':
                cmd.angular.z = -0.6
            elif ch == ' ':
                pass
            else:
                continue
            pub.publish(cmd)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
