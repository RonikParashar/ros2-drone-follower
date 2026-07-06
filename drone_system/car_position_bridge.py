#!/usr/bin/env python3
"""
car_position_bridge.py

Converts the car's raw NavSatFix whixh is in lat,lon,alt into a local ENU frame and
republishes as /car/position.

"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped

EARTH_RADIUS_M = 6378137.0  # WGS84 semi-major axis


class CarPositionBridge(Node):
    def __init__(self):
        super().__init__('car_position_bridge')

        self.declare_parameter('navsat_topic',
            '/world/default/model/prius_hybrid/link/sensors/sensor/navsat_sensor/navsat')
        self.declare_parameter('output_topic', '/car/position')
        self.declare_parameter('lat0_deg', 47.397971057728974)   
        self.declare_parameter('lon0_deg', 8.546163739800146) 
        self.declare_parameter('alt0_m', 0.0)

        self.lat0 = math.radians(self.get_parameter('lat0_deg').value)
        self.lon0 = math.radians(self.get_parameter('lon0_deg').value)
        self.alt0 = self.get_parameter('alt0_m').value

        navsat_topic = self.get_parameter('navsat_topic').value
        output_topic = self.get_parameter('output_topic').value

        self.sub = self.create_subscription(
            NavSatFix, navsat_topic, self._on_fix, 10)
        self.pub = self.create_publisher(PoseStamped, output_topic, 10)

        self.get_logger().info(
            f"car_position_bridge: {navsat_topic} -> {output_topic} "
            f"(origin lat0={math.degrees(self.lat0):.6f}, "
            f"lon0={math.degrees(self.lon0):.6f})"
        )

    def _on_fix(self, msg: NavSatFix):
        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)

        
        east = (lon - self.lon0) * EARTH_RADIUS_M * math.cos(self.lat0)
        north = (lat - self.lat0) * EARTH_RADIUS_M
        up = msg.altitude - self.alt0

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        out.pose.position.x = east
        out.pose.position.y = north
        out.pose.position.z = up
        out.pose.orientation.w = 1.0  # heading not computed here

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CarPositionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
