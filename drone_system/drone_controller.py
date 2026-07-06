#!/usr/bin/env python3
"""
drone_controller.py

Arms the drone, climbs to target altitude via PX4 Offboard mode, then
holds/follows /drone/waypoint setpoints.

Failure handling:
  - Altitude floor breach       -> immediate RTL
  - /drone/waypoint stale       -> two modes, soft: stop accepting new waypoints, hold last
                                    known-good position. Hard: RTL past rtl_grace_s.
  - Geofence breach             -> same soft/hard pattern as waypoint staleness.

Every failure/recovery event is logged via the shared FlightLogger
"""

import asyncio
import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw
from mavsdk.action import ActionError

from drone_system.logger import FlightLogger


class WaypointListener(Node):
    def __init__(self):
        super().__init__('drone_controller')

        self.declare_parameter('waypoint_topic', '/drone/waypoint')
        self.declare_parameter('connection_url', 'udp://:14540')
        self.declare_parameter('target_altitude_m', 20.0)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('altitude_floor_m', 5.0)
        self.declare_parameter('waypoint_timeout_s', 1.0)
        self.declare_parameter('geofence_radius_m', 30.0)
        self.declare_parameter('rtl_grace_s', 3.0)
        self.declare_parameter('log_file_path', '~/drone_system/outputs/logs/flight_log.jsonl')
        self.declare_parameter('arm_retry_count', 3)
        self.declare_parameter('arm_retry_delay_s', 1.0)
        self.declare_parameter('world_stats_topic', '/world/default/clock')
        self.declare_parameter('rtf_threshold', 0.8)
        self.declare_parameter('rtf_warning_interval_s', 5.0)
        self.declare_parameter('rtf_ema_alpha', 0.3)
        self.declare_parameter('telemetry_log_interval_s', 0.2)

        self.waypoint_topic = self.get_parameter('waypoint_topic').value
        self.connection_url = self.get_parameter('connection_url').value
        self.target_altitude_m = self.get_parameter('target_altitude_m').value
        self.control_rate_hz = self.get_parameter('control_rate_hz').value
        self.altitude_floor_m = self.get_parameter('altitude_floor_m').value
        self.waypoint_timeout_s = self.get_parameter('waypoint_timeout_s').value
        self.geofence_radius_m = self.get_parameter('geofence_radius_m').value
        self.rtl_grace_s = self.get_parameter('rtl_grace_s').value
        log_path = self.get_parameter('log_file_path').value
        self.arm_retry_count = self.get_parameter('arm_retry_count').value
        self.arm_retry_delay_s = self.get_parameter('arm_retry_delay_s').value
        world_stats_topic = self.get_parameter('world_stats_topic').value
        self.rtf_threshold = self.get_parameter('rtf_threshold').value
        self.rtf_warning_interval_s = self.get_parameter('rtf_warning_interval_s').value
        self.rtf_ema_alpha = self.get_parameter('rtf_ema_alpha').value
        self.telemetry_log_interval_s = self.get_parameter('telemetry_log_interval_s').value

        self.logger = FlightLogger(log_path, ros_logger=self.get_logger())

        self.lock = threading.Lock()
        self.latest = None                # (north, east, down, yaw)
        self.last_waypoint_time = None    # monotonic seconds, set on every message received

        self.create_subscription(
            PoseStamped, self.waypoint_topic, self._on_waypoint, 10)

        # RTF computed manually from /clock: ratio of sim-time delta to
        # wall-time delta between consecutive clock messages.
        from rosgraph_msgs.msg import Clock
        self.latest_rtf = None
        self._last_sim_time = None   # seconds, from msg.clock
        self._last_clock_wall_time = None  # monotonic seconds
        self.create_subscription(
            Clock, world_stats_topic, self._on_clock, 10)

        self.logger.log('INFO', 'drone_controller',
            f"Started. waypoint_topic={self.waypoint_topic}, "
            f"target_altitude={self.target_altitude_m}m, "
            f"altitude_floor={self.altitude_floor_m}m, "
            f"waypoint_timeout={self.waypoint_timeout_s}s, "
            f"geofence_radius={self.geofence_radius_m}m")

    def _on_waypoint(self, msg: PoseStamped):
        north = msg.pose.position.y
        east = msg.pose.position.x
        down = -msg.pose.position.z
        with self.lock:
            self.latest = (north, east, down, 0.0)
            self.last_waypoint_time = time.monotonic()

    def get_latest(self):
        with self.lock:
            return self.latest

    def get_waypoint_age(self):
        with self.lock:
            if self.last_waypoint_time is None:
                return None
            return time.monotonic() - self.last_waypoint_time

    def _on_clock(self, msg):
        sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9
        wall_time = time.monotonic()

        with self.lock:
            if self._last_sim_time is not None and self._last_clock_wall_time is not None:
                d_sim = sim_time - self._last_sim_time
                d_wall = wall_time - self._last_clock_wall_time
                if d_wall > 1e-4 and d_sim >= 0.0:
                    instant_rtf = d_sim / d_wall
                    if self.latest_rtf is None:
                        self.latest_rtf = instant_rtf
                    else:
                        alpha = self.rtf_ema_alpha
                        self.latest_rtf = alpha * instant_rtf + (1.0 - alpha) * self.latest_rtf

            self._last_sim_time = sim_time
            self._last_clock_wall_time = wall_time

    def get_latest_rtf(self):
        with self.lock:
            return self.latest_rtf


def _ros_spin_thread(node):
    rclpy.spin(node)


async def trigger_rtl(drone, logger, reason: str):
    logger.log('CRITICAL', 'drone_controller', f"Triggering RTL. Reason: {reason}")
    try:
        await drone.action.return_to_launch()
        logger.log('INFO', 'drone_controller', "RTL command issued successfully.")
    except Exception as e:
        logger.log('ERROR', 'drone_controller', f"RTL command failed: {e}")


async def monitor_health(node: WaypointListener, drone: System, state: dict):
    logger = node.logger

    async for pv in drone.telemetry.position_velocity_ned():
        if state['shutdown']:
            return

        altitude = -pv.position.down_m
        now = time.monotonic()

        if (state['last_telemetry_log'] is None or
                now - state['last_telemetry_log'] >= node.telemetry_log_interval_s):
            logger.log_telemetry('drone_state',
                x=pv.position.east_m, y=pv.position.north_m, z=altitude,
                rtf=node.get_latest_rtf())
            state['last_telemetry_log'] = now

        # --- 1. Altitude floor: hard, immediate (but only ONCE armed) ---
        if not state['has_reached_safe_altitude']:
            if altitude >= node.altitude_floor_m:
                state['has_reached_safe_altitude'] = True
                logger.log('INFO', 'drone_controller',
                    f"Altitude floor check armed (passed {node.altitude_floor_m}m during initial climb).")
        elif altitude < node.altitude_floor_m and not state['altitude_breach_handled']:
            state['altitude_breach_handled'] = True
            state['shutdown'] = True
            await trigger_rtl(drone, logger,
                f"Altitude {altitude:.2f}m below floor {node.altitude_floor_m}m")
            return

        # --- 2. Waypoint staleness: soft -> hard ---
        wp_age = node.get_waypoint_age()
        if wp_age is not None and wp_age > node.waypoint_timeout_s:
            if state['stale_since'] is None:
                state['stale_since'] = now
                state['accept_waypoints'] = False
                logger.log('WARNING', 'drone_controller',
                    f"/drone/waypoint stale for {wp_age:.2f}s (timeout={node.waypoint_timeout_s}s). "
                    f"Holding last known-good position.")
            elif now - state['stale_since'] > node.rtl_grace_s:
                state['shutdown'] = True
                await trigger_rtl(drone, logger,
                    f"Waypoint feed stale past grace period ({node.rtl_grace_s}s)")
                return
        else:
            if state['stale_since'] is not None:
                logger.log('INFO', 'drone_controller', "Waypoint feed recovered.")
            state['stale_since'] = None
            state['accept_waypoints'] = True

        # --- 3. Geofence: soft -> hard ---
        wp = node.get_latest()
        if wp is not None:
            n, e, _, _ = wp
            dist = math.hypot(n - pv.position.north_m, e - pv.position.east_m)
            if dist > node.geofence_radius_m:
                if state['geofence_since'] is None:
                    state['geofence_since'] = now
                    state['accept_waypoints'] = False
                    logger.log('WARNING', 'drone_controller',
                        f"Commanded waypoint {dist:.1f}m from drone exceeds geofence "
                        f"{node.geofence_radius_m}m. Rejecting new waypoints, holding.")
                elif now - state['geofence_since'] > node.rtl_grace_s:
                    state['shutdown'] = True
                    await trigger_rtl(drone, logger,
                        f"Geofence breach persisted past grace period ({node.rtl_grace_s}s)")
                    return
            else:
                if state['geofence_since'] is not None:
                    logger.log('INFO', 'drone_controller', "Geofence breach cleared.")
                state['geofence_since'] = None
                # Only re-enable waypoint acceptance here if staleness isn't ALSO active
                if state['stale_since'] is None:
                    state['accept_waypoints'] = True

        # --- 4. Gazebo real-time factor monitor ---
        rtf = node.get_latest_rtf()
        if rtf is not None:
            if rtf < node.rtf_threshold:
                if (state['last_rtf_warning'] is None or
                        now - state['last_rtf_warning'] > node.rtf_warning_interval_s):
                    logger.log('WARNING', 'drone_controller',
                        f"Gazebo real-time factor {rtf:.2f} below threshold "
                        f"{node.rtf_threshold}. Simulation running slow.")
                    state['last_rtf_warning'] = now
            else:
                if state['last_rtf_warning'] is not None:
                    logger.log('INFO', 'drone_controller',
                        f"Gazebo real-time factor recovered ({rtf:.2f}).")
                state['last_rtf_warning'] = None


async def fly(node: WaypointListener):
    logger = node.logger
    drone = System()
    await drone.connect(system_address=node.connection_url)

    logger.log('INFO', 'drone_controller', "Waiting for drone connection...")
    async for conn_state in drone.core.connection_state():
        if conn_state.is_connected:
            logger.log('INFO', 'drone_controller', "Connected to drone.")
            break

    logger.log('INFO', 'drone_controller', "Waiting for global position + home position lock...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            logger.log('INFO', 'drone_controller', "Global/home position OK.")
            break

    armed = False
    for attempt in range(1, node.arm_retry_count + 1):
        logger.log('INFO', 'drone_controller', f"Arming attempt {attempt}/{node.arm_retry_count}...")
        try:
            await drone.action.arm()
            armed = True
            logger.log('INFO', 'drone_controller', "Armed successfully.")
            break
        except ActionError as e:
            logger.log('WARNING', 'drone_controller', f"Arm attempt {attempt} failed: {e}")
            if attempt < node.arm_retry_count:
                await asyncio.sleep(node.arm_retry_delay_s)

    if not armed:
        logger.log('CRITICAL', 'drone_controller',
            f"PX4 failed to arm after {node.arm_retry_count} attempts. Shutting down cleanly.")
        return

    await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, 0.0, 0.0))
    try:
        await drone.offboard.start()
    except OffboardError as e:
        logger.log('ERROR', 'drone_controller', f"Offboard start failed: {e}")
        await drone.action.disarm()
        return

    logger.log('INFO', 'drone_controller', f"Offboard active. Climbing to {node.target_altitude_m}m...")

    state = {
        'shutdown': False,
        'accept_waypoints': True,
        'stale_since': None,
        'geofence_since': None,
        'altitude_breach_handled': False,
        'has_reached_safe_altitude': False,
        'last_rtf_warning': None,
        'last_telemetry_log': None,
    }

    monitor_task = asyncio.create_task(monitor_health(node, drone, state))

    target = (0.0, 0.0, -node.target_altitude_m, 0.0)  # N, E, D, yaw
    period = 1.0 / node.control_rate_hz

    while rclpy.ok() and not state['shutdown']:
        wp = node.get_latest()
        if wp is not None and state['accept_waypoints']:
            target = wp

        n, e, d, yaw = target
        await drone.offboard.set_position_ned(PositionNedYaw(n, e, d, yaw))
        await asyncio.sleep(period)

    monitor_task.cancel()
    logger.log('INFO', 'drone_controller', "Setpoint loop exited (shutdown or RTL triggered).")


def main(args=None):
    rclpy.init(args=args)
    node = WaypointListener()

    spin_thread = threading.Thread(target=_ros_spin_thread, args=(node,), daemon=True)
    spin_thread.start()

    try:
        asyncio.run(fly(node))
    except KeyboardInterrupt:
        pass
    finally:
        node.logger.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
