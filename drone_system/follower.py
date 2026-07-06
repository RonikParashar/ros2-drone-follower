#!/usr/bin/env python3
"""
follower.py

Subscribes /car/position, estimates car velocity from a SMOOTHED position
signal, and publishes a trailing-offset waypoint to /drone/waypoint.

Failure handling (from config):
  - Position jump > position_jump_threshold_m: message discarded, WARNING
    logged, last valid state untouched.
  - No valid car data for > car_position_gap_threshold_s: ERROR logged
    (once, timestamped), drone HOVERS -- last computed waypoint is
    republished unchanged, no further dead-reckoning/extrapolation.
  - Beyond car_position_gap_threshold_s, the existing max_extrapolation_s
    cap and drone_controller's own waypoint-timeout/RTL failsafe are a
    secondary, harder layer of defense if the gap persists.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


class Follower(Node):
    def __init__(self):
        super().__init__('follower')

        self.declare_parameter('car_position_topic', '/car/position')
        self.declare_parameter('waypoint_topic', '/drone/waypoint')
        self.declare_parameter('vehicle_local_position_topic', '/fmu/out/vehicle_local_position_v1')
        self.declare_parameter('offset_distance_m', 8.0)
        self.declare_parameter('target_altitude_m', 20.0)
        self.declare_parameter('altitude_tolerance_m', 1.0)
        self.declare_parameter('follow_rate_hz', 20.0)
        self.declare_parameter('position_filter_alpha', 0.25)
        self.declare_parameter('velocity_filter_alpha', 0.2)
        self.declare_parameter('max_extrapolation_s', 1.0)
        self.declare_parameter('max_waypoint_step_m', 0.5)
        self.declare_parameter('min_speed_for_heading', 0.2)
        self.declare_parameter('position_jump_threshold_m', 5.0)
        self.declare_parameter('car_position_gap_threshold_s', 0.2)
        self.declare_parameter('jump_resync_timeout_s', 1.0)
        self.declare_parameter('log_file_path', '~/drone_system/outputs/logs/flight_log.jsonl')

        self.offset_distance = self.get_parameter('offset_distance_m').value
        self.target_altitude = self.get_parameter('target_altitude_m').value
        self.alt_tolerance = self.get_parameter('altitude_tolerance_m').value
        self.pos_alpha = self.get_parameter('position_filter_alpha').value
        self.vel_alpha = self.get_parameter('velocity_filter_alpha').value
        self.max_extrap_s = self.get_parameter('max_extrapolation_s').value
        self.max_step = self.get_parameter('max_waypoint_step_m').value
        self.min_speed = self.get_parameter('min_speed_for_heading').value
        self.jump_threshold = self.get_parameter('position_jump_threshold_m').value
        self.gap_threshold = self.get_parameter('car_position_gap_threshold_s').value
        self.resync_timeout = self.get_parameter('jump_resync_timeout_s').value
        log_path = self.get_parameter('log_file_path').value
        rate_hz = self.get_parameter('follow_rate_hz').value

        car_topic = self.get_parameter('car_position_topic').value
        wp_topic = self.get_parameter('waypoint_topic').value
        alt_topic = self.get_parameter('vehicle_local_position_topic').value

        self.raw_last_pos = None
        self.filtered_pos = None
        self.last_update_time = None
        self.filtered_vel = (0.0, 0.0)
        self.last_heading = (1.0, 0.0)

        self.last_published_wp = None

        self.altitude_ready = False

        # Failure-handling state
        self.last_valid_car_time = None   # monotonic; reset only on ACCEPTED messages
        self.gap_error_logged = False
        self.first_rejected_time = None   # monotonic, start of current rejection streak

        self.sub_car = self.create_subscription(
            PoseStamped, car_topic, self._on_car_position, 10)
        self.sub_alt = self.create_subscription(
            VehicleLocalPosition, alt_topic, self._on_local_position, PX4_QOS)
        self.pub = self.create_publisher(PoseStamped, wp_topic, 10)

        self.timer = self.create_timer(1.0 / rate_hz, self._publish_waypoint)

        from drone_system.logger import FlightLogger
        self.flight_logger = FlightLogger(log_path, ros_logger=self.get_logger())

        self.get_logger().info(
            f"follower: {car_topic} -> {wp_topic}, offset={self.offset_distance} m, "
            f"jump_threshold={self.jump_threshold}m, gap_threshold={self.gap_threshold}s"
        )

    def _on_local_position(self, msg: VehicleLocalPosition):
        if self.altitude_ready:
            return
        current_alt = -msg.z
        if current_alt >= (self.target_altitude - self.alt_tolerance):
            self.altitude_ready = True
            self.get_logger().info(
                f"Altitude check passed ({current_alt:.2f} m) -- follower engaging."
            )

    def _on_car_position(self, msg: PoseStamped):
        now = time.monotonic()
        raw_x, raw_y = msg.pose.position.x, msg.pose.position.y

        # --- Outlier rejection: discard >5m jumps, don't touch any state ---
        if self.raw_last_pos is not None:
            jump = math.hypot(raw_x - self.raw_last_pos[0], raw_y - self.raw_last_pos[1])
            if jump > self.jump_threshold:
                now_reject = time.monotonic()
                if self.first_rejected_time is None:
                    self.first_rejected_time = now_reject

                rejection_age = now_reject - self.first_rejected_time
                if rejection_age > self.resync_timeout:
                    # Persistent "jump" for too long means the REFERENCE is
                    # stale, not that new data is bad. Resync instead of
                    # rejecting forever.
                    self.flight_logger.log('WARNING', 'follower',
                        f"Jump rejection persisted {rejection_age:.2f}s "
                        f"(threshold={self.resync_timeout}s). Resyncing to new position.")
                    self.first_rejected_time = None
                    self.raw_last_pos = None       # forces treat-as-first-sample below
                    self.filtered_pos = None
                else:
                    self.flight_logger.log('WARNING', 'follower',
                        f"Discarding car position update: jump of {jump:.2f}m exceeds "
                        f"threshold {self.jump_threshold}m. Holding last valid position.")
                    return  # message rejected entirely
        else:
            self.first_rejected_time = None

        # --- Message accepted: update gap tracking ---
        if self.gap_error_logged:
            gap = now - self.last_valid_car_time
            self.flight_logger.log('INFO', 'follower',
                f"Car position feed recovered after {gap:.2f}s gap.")
            self.gap_error_logged = False

        self.first_rejected_time = None  # any accepted message clears a rejection streak
        self.last_valid_car_time = now
        self.raw_last_pos = (raw_x, raw_y)

        self.flight_logger.log_telemetry('car_position_msg', x=raw_x, y=raw_y)

        if self.filtered_pos is None:
            self.filtered_pos = (raw_x, raw_y)
            self.last_update_time = now
            return

        fx, fy = self.filtered_pos
        new_fx = self.pos_alpha * raw_x + (1.0 - self.pos_alpha) * fx
        new_fy = self.pos_alpha * raw_y + (1.0 - self.pos_alpha) * fy

        dt = now - self.last_update_time
        if dt > 1e-3:
            raw_vx = (new_fx - fx) / dt
            raw_vy = (new_fy - fy) / dt

            vfx, vfy = self.filtered_vel
            vfx = self.vel_alpha * raw_vx + (1.0 - self.vel_alpha) * vfx
            vfy = self.vel_alpha * raw_vy + (1.0 - self.vel_alpha) * vfy
            self.filtered_vel = (vfx, vfy)

            speed = math.hypot(vfx, vfy)
            if speed > self.min_speed:
                self.last_heading = (vfx / speed, vfy / speed)

        self.filtered_pos = (new_fx, new_fy)
        self.last_update_time = now

    def _publish_waypoint(self):
        if not self.altitude_ready or self.filtered_pos is None:
            return

        now = time.monotonic()
        gap = now - self.last_valid_car_time

        # --- Car position stopped arriving (message-silence OR repeated
        # jump-rejection both surface here, since both mean "no fresh
        # valid data") -- HOVER: republish last computed waypoint as-is ---
        if gap > self.gap_threshold:
            if not self.gap_error_logged:
                self.get_logger().error(
                    f"Car position feed stalled: {gap:.3f}s since last valid "
                    f"update (threshold={self.gap_threshold}s). Drone hovering "
                    f"at last known waypoint."
                )
                self.gap_error_logged = True

            if self.last_published_wp is not None:
                wp_x, wp_y = self.last_published_wp
                out = PoseStamped()
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = 'map'
                out.pose.position.x = wp_x
                out.pose.position.y = wp_y
                out.pose.position.z = self.target_altitude
                out.pose.orientation.w = 1.0
                self.pub.publish(out)
            return  # do NOT extrapolate further while stalled

        # --- Normal path: bounded dead-reckoning between fresh fixes ---
        dt = min(gap, self.max_extrap_s)
        vx, vy = self.filtered_vel
        est_x = self.filtered_pos[0] + vx * dt
        est_y = self.filtered_pos[1] + vy * dt

        hx, hy = self.last_heading
        target_x = est_x - self.offset_distance * hx
        target_y = est_y - self.offset_distance * hy

        if self.last_published_wp is None:
            wp_x, wp_y = target_x, target_y
        else:
            px, py = self.last_published_wp
            dx, dy = target_x - px, target_y - py
            dist = math.hypot(dx, dy)
            if dist > self.max_step:
                scale = self.max_step / dist
                wp_x = px + dx * scale
                wp_y = py + dy * scale
            else:
                wp_x, wp_y = target_x, target_y

        self.last_published_wp = (wp_x, wp_y)

        self.flight_logger.log_telemetry('car_state',
            car_x=self.filtered_pos[0], car_y=self.filtered_pos[1],
            waypoint_x=wp_x, waypoint_y=wp_y)

        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.pose.position.x = wp_x
        out.pose.position.y = wp_y
        out.pose.position.z = self.target_altitude
        out.pose.orientation.w = 1.0
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Follower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
