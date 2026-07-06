#!/usr/bin/env python3
"""
car_mover.py

Drives the Prius model along a repeating closed loop (circle or figure-8)
by publishing geometry_msgs/Twist to the model's cmd_vel topic, which is
consumed by Gazebo's VelocityControl system plugin.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CarMover(Node):
    def __init__(self):
        super().__init__('car_mover')

        self.declare_parameter('cmd_vel_topic', '/model/prius_hybrid/cmd_vel')
        self.declare_parameter('mode', 'circle')          # we can set either 'circle' or 'figure8'
        self.declare_parameter('linear_speed', 4.0)        # m/s, constant forward speed
        self.declare_parameter('angular_speed', 0.3)       # rad/s, turn rate for circle mode
        self.declare_parameter('figure8_period_s', 30.0)   # seconds for one full figure-8
        self.declare_parameter('figure8_max_angular', 0.3) # rad/s, peak turn rate for figure8
        self.declare_parameter('publish_rate_hz', 20.0)

        self.mode = self.get_parameter('mode').value
        self.v = self.get_parameter('linear_speed').value
        self.w_circle = self.get_parameter('angular_speed').value
        self.T = self.get_parameter('figure8_period_s').value
        self.w_max = self.get_parameter('figure8_max_angular').value
        rate_hz = self.get_parameter('publish_rate_hz').value

        topic = self.get_parameter('cmd_vel_topic').value
        self.pub = self.create_publisher(Twist, topic, 10)

        self.t0 = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)

        self.get_logger().info(
            f"car_mover started: mode={self.mode}, topic={topic}, "
            f"v={self.v} m/s"
        )

    def _tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9

        msg = Twist()
        msg.linear.y = -self.v

        if self.mode == 'circle':
            msg.angular.z = self.w_circle
        elif self.mode == 'figure8':
            # Sinusoidal turn rate: one full period = one lobe left + one lobe right
            msg.angular.z = self.w_max * math.sin(2.0 * math.pi * t / self.T)
        else:
            self.get_logger().warn_once(
                f"Unknown mode '{self.mode}', defaulting to straight line"
            )
            msg.angular.z = 0.0

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CarMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
