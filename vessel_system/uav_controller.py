#!/usr/bin/env python3
"""Local UAV controller for the Gazebo X500 quadrotor.

This module is configured specifically for the X500. It manages waypoint
flight and deck-assisted takeoff, and publishes velocity setpoints.

Gazebo's multicopter controller and motor systems handle stabilization
and actuator mixing.
"""

import math

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.node import Node
from rclpy.parameter import Parameter

from .gps_waypoints import gps_to_enu, load_waypoints, waypoint_config

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from sensor_msgs.msg import NavSatFix


class X500WaypointManager(Node):

    def __init__(self, deck_demo=False):
        super().__init__('deck_takeoff' if deck_demo else 'x500_waypoint_manager')
        self.wait_for_deck = self.declare_parameter('wait_for_deck', deck_demo).value
        self.takeoff_only = self.declare_parameter('takeoff_only', deck_demo).value
        use_odometry = self.declare_parameter('use_odometry', self.wait_for_deck).value
        if self.wait_for_deck and not use_odometry:
            raise ValueError('Deck-assisted takeoff requires use_odometry=true')

        vehicle = self.declare_parameter('vehicle_name', 'x500').value
        route = self.declare_parameter('route_name', vehicle).value
        path = self.declare_parameter('waypoint_file', '').value
        coordinates = self.declare_parameter('waypoints_xy', Parameter.Type.DOUBLE_ARRAY).value
        self.takeoff_altitude = self.declare_parameter('takeoff_altitude', 10.0).value
        self.origin = (36.509513, -6.263074)
        if self.takeoff_only:
            self.waypoints = []
        elif path or coordinates is None:
            self.origin, self.waypoints = load_waypoints(
                path or waypoint_config('cadiz_bay'), route,
                with_altitude=True)
        else:
            if not coordinates or len(coordinates) % 2 or not all(map(math.isfinite, coordinates)):
                raise ValueError('waypoints_xy must contain finite ENU x/y pairs')
            self.waypoints = [
                (x, y, self.takeoff_altitude)
                for x, y in zip(coordinates[::2], coordinates[1::2])
            ]
        self.return_to_takeoff = self.declare_parameter('return_to_takeoff', False).value

        self.land_on_return = self.declare_parameter('land_on_return', False).value
        if self.land_on_return and (not use_odometry or not self.return_to_takeoff or self.takeoff_only):
            raise ValueError('Landing requires odometry and a mission that returns to takeoff')
        self.takeoff_height = None
        self.return_height = None
        self.descending = False
        self.touchdown_since = None
        self.vertical_speed = math.inf
        self.landed = False

        # ------------------------------------------------------------
        # State
        # ------------------------------------------------------------
        self.position = None
        self.yaw = 0.0

        self.current_wp = 0

        self.takeoff_delay = self.declare_parameter('takeoff_delay', 0.0).value
        self.takeoff_ready_at = None
        self.takeoff_bow_radius = self.declare_parameter('takeoff_bow_radius', 0.0).value
        self.vessel_bow_offset = self.declare_parameter('vessel_bow_offset', 0.0).value
        self.takeoff_vessel_radius = self.declare_parameter('takeoff_vessel_radius', 0.0).value
        self.column_orbit_radius = self.declare_parameter('column_orbit_radius', 0.0).value
        self.takeoff_xy = None
        self.takeoff_released = max(self.takeoff_bow_radius, self.takeoff_vessel_radius) <= 0.0
        if self.wait_for_deck:
            self.deck_pose = None
            self.drone_odometry = None
            self.deck_settled_since = None
            self.deck_released = False
            self.deck_offset_x = self.declare_parameter('deck_offset_x', -2.5).value
            self.deck_offset_y = self.declare_parameter('deck_offset_y', 0.0).value
            self.deck_climb = self.declare_parameter('deck_climb', 5.0).value
            self.deck_height_min = self.declare_parameter('deck_height_min', 0.8).value
            self.deck_height_max = self.declare_parameter('deck_height_max', 1.4).value
            self.deck_settle_time = self.declare_parameter('deck_settle_time', 0.5).value
        if self.wait_for_deck or not self.takeoff_released:
            vessel_topic = self.declare_parameter('vessel_odom_topic', '/tug_boat/odometry').value
            self.create_subscription(
                Odometry, vessel_topic, self.vessel_odom_callback,
                qos_profile_sensor_data if self.wait_for_deck else 10,
            )
        self.takeoff_done = False
        self.finished = False

        # Tolerances
        self.position_tolerance = self.declare_parameter('position_tolerance', 3.0).value
        self.altitude_tolerance = self.declare_parameter(
            'altitude_tolerance', 0.15 if self.takeoff_only else 0.5).value
        self.track_3d_segments = self.declare_parameter('track_3d_segments', False).value
        self.segment_lookahead = self.declare_parameter('segment_lookahead', 2.0).value

        # Velocity limits
        self.max_horizontal_velocity = self.declare_parameter(
            'max_horizontal_velocity', 3.0).value
        self.max_vertical_velocity = self.declare_parameter(
            'max_vertical_velocity', 1.0).value

        # Proportional gain
        self.kp_xy = 0.5
        self.kp_z = 0.8 if self.takeoff_only else 0.5

        # ------------------------------------------------------------
        # ROS interfaces
        # ------------------------------------------------------------
        self.completion_pub = self.create_publisher(
            Bool, f'/{vehicle}/mission_complete',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.completion_pub.publish(Bool(data=False))
        self.cmd_pub = self.create_publisher(
            Twist,
            f'/{vehicle}/cmd_vel',
            10
        )

        self.enable_pub = self.create_publisher(
            Bool,
            f'/{vehicle}/enable',
            10
        )

        if use_odometry:
            self.position_sub = self.create_subscription(
                Odometry, f'/{vehicle}/odometry', self.odom_callback,
                qos_profile_sensor_data if self.wait_for_deck else 10,
            )
        else:
            self.position_sub = self.create_subscription(
                NavSatFix, f'/{vehicle}/gps/fix', self.gps_callback, 10)

        # 10 Hz control loop
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info('X500 waypoint manager started')

        if self.column_orbit_radius <= 0.0:
            for i, (x, y, altitude) in enumerate(self.waypoints):
                self.get_logger().info(
                    f'WP{i}: E={x:.1f} m N={y:.1f} m altitude={altitude:.1f} m')

    # ------------------------------------------------------------
    # GPS -> local ENU
    # ------------------------------------------------------------
    def gps_callback(self, msg):

        if all(map(math.isfinite, (msg.latitude, msg.longitude, msg.altitude))):
            self.position = (*gps_to_enu(msg.latitude, msg.longitude, self.origin), msg.altitude)

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        if all(map(math.isfinite, (position.x, position.y, position.z))):
            self.position = (position.x, position.y, position.z)
            self.yaw = self.yaw_from_quaternion(msg.pose.pose.orientation)
            self.vertical_speed = msg.twist.twist.linear.z
            if self.wait_for_deck:
                self.drone_odometry = msg

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    def vessel_odom_callback(self, msg):
        if self.wait_for_deck:
            self.deck_pose = msg
        if self.takeoff_released:
            return
        pose = msg.pose.pose
        if self.takeoff_vessel_radius > 0.0:
            radius = math.hypot(pose.position.x, pose.position.y)
            if radius <= self.takeoff_vessel_radius:
                self.takeoff_released = True
                self.get_logger().info(f'Takeoff released: vessel at {radius:.2f} m from the tower axis')
            return
        yaw = self.yaw_from_quaternion(pose.orientation)
        bow_x = pose.position.x + self.vessel_bow_offset * math.cos(yaw)
        bow_y = pose.position.y + self.vessel_bow_offset * math.sin(yaw)
        radius = math.hypot(bow_x, bow_y)
        if radius <= self.takeoff_bow_radius:
            self.takeoff_released = True
            self.get_logger().info(f'Takeoff released: vessel bow {radius:.2f} m from world origin')

    def deck_is_ready(self):
        if self.deck_pose is None or self.drone_odometry is None:
            return False
        if not (self.cmd_pub.get_subscription_count() and self.enable_pub.get_subscription_count()):
            return False

        vessel = self.deck_pose
        drone = self.drone_odometry
        hull = vessel.pose.pose.position
        position = drone.pose.pose.position
        yaw = self.yaw_from_quaternion(vessel.pose.pose.orientation)
        dx, dy = position.x - hull.x, position.y - hull.y
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
        relative_speed_z = drone.twist.twist.linear.z - vessel.twist.twist.linear.z
        on_deck = (
            abs(forward - self.deck_offset_x) < 1.0
            and abs(lateral - self.deck_offset_y) < 1.0
            and self.deck_height_min < position.z - hull.z < self.deck_height_max
            and abs(relative_speed_z) < 0.15
        )
        if not on_deck:
            self.deck_settled_since = None
            return False

        stamp = drone.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        if self.deck_settled_since is None or now < self.deck_settled_since:
            self.deck_settled_since = now
            return False
        if now - self.deck_settled_since < self.deck_settle_time:
            return False

        self.takeoff_altitude = position.z + self.deck_climb
        self.get_logger().info(f'X500 on deck. Climbing {self.deck_climb:.1f} m.')
        return True

    # ------------------------------------------------------------
    # Publish enable
    # ------------------------------------------------------------
    def enable_drone(self, enabled=True):

        msg = Bool()
        msg.data = enabled

        self.enable_pub.publish(msg)

    # ------------------------------------------------------------
    # Publish velocity
    # ------------------------------------------------------------
    def publish_velocity(self, vx, vy, vz):

        msg = Twist()

        # Gazebo accepts horizontal velocity in the vehicle heading frame.
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        msg.linear.x = cos_yaw * vx + sin_yaw * vy
        msg.linear.y = -sin_yaw * vx + cos_yaw * vy
        msg.linear.z = vz

        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0

        self.cmd_pub.publish(msg)

    # ------------------------------------------------------------
    # Clamp
    # ------------------------------------------------------------
    def clamp(self, value, minimum, maximum):

        return max(minimum, min(maximum, value))

    # ------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------
    def return_and_land(self, x, y, z):
        home_x, home_y = self.takeoff_xy
        dx, dy = home_x - x, home_y - y
        distance = math.hypot(dx, dy)
        if self.return_height is None:
            self.return_height = max(z, self.takeoff_altitude)
            self.get_logger().info('Route complete. Returning to the A36 landing point.')

        vx, vy = (self.clamp(self.kp_xy * delta, -1.0, 1.0) for delta in (dx, dy))
        if not self.descending:
            if distance > 0.35 or abs(z - self.return_height) > 0.5:
                vz = self.clamp(self.kp_z * (self.return_height - z), -0.5, 0.5)
                self.publish_velocity(vx, vy, vz)
                return
            self.descending = True
            self.get_logger().info('Above the landing point. Descending onto the deck.')

        now = self.get_clock().now().nanoseconds
        near_deck = abs(z - self.takeoff_height) < 0.22
        if distance < 0.45 and near_deck and abs(self.vertical_speed) < 0.08:
            if self.touchdown_since is None:
                self.touchdown_since = now
            if now - self.touchdown_since >= 800_000_000:
                self.landed = True
                self.completion_pub.publish(Bool(data=True))
                self.publish_velocity(0.0, 0.0, 0.0)
                self.enable_drone(False)
                self.get_logger().info(f'Landing complete at z={z:.2f} m. Motors disarmed.')
                return
        else:
            self.touchdown_since = None

        # Hold vertical motion if no longer centred over the landing point.
        vz = (-0.22 if z < self.takeoff_height + 1.0 else -0.65) if distance < 0.45 else 0.0
        self.publish_velocity(vx, vy, vz)

    def control_loop(self):
        if self.landed:
            self.enable_drone(False)
            return

        if self.position is None:
            self.get_logger().info(
                'Waiting for position...',
                throttle_duration_sec=2.0
            )
            return

        if self.takeoff_ready_at is None:
            self.takeoff_ready_at = self.get_clock().now().nanoseconds + int(
                self.takeoff_delay * 1e9
            )
        if self.get_clock().now().nanoseconds < self.takeoff_ready_at:
            return

        if not self.takeoff_released:
            return
        if self.wait_for_deck and not self.deck_released:
            if not self.deck_is_ready():
                return
            self.deck_released = True

        self.enable_drone()
        x, y, z = self.position

        # --------------------------------------------------------
        # TAKEOFF
        # --------------------------------------------------------
        if not self.takeoff_done or self.takeoff_only:
            if self.return_to_takeoff and self.takeoff_xy is None:
                self.takeoff_xy = (x, y)
                self.takeoff_height = z
            elif self.column_orbit_radius > 0.0 and self.takeoff_xy is None:
                self.takeoff_xy = (x, y)
                angle = math.atan2(y, x)
                self.waypoints = [
                    (
                        self.column_orbit_radius * math.cos(angle + math.tau * step / 16),
                        self.column_orbit_radius * math.sin(angle + math.tau * step / 16),
                        self.takeoff_altitude,
                    )
                    for step in range(17)
                ] + [(*self.takeoff_xy, self.takeoff_altitude)]
                self.get_logger().info(f'Column orbit planned from takeoff point ({x:.2f}, {y:.2f})')

            error_z = self.takeoff_altitude - z

            if not self.takeoff_done and abs(error_z) < self.altitude_tolerance:

                self.takeoff_done = True

                self.get_logger().info(f'Takeoff complete: altitude={z:.2f} m')
                if not self.takeoff_only:
                    self.publish_velocity(0.0, 0.0, 0.0)
                    return

            vz = self.kp_z * error_z

            vz = self.clamp(
                vz,
                -self.max_vertical_velocity,
                self.max_vertical_velocity
            )

            self.publish_velocity(
                0.0,
                0.0,
                vz
            )

            self.get_logger().info(
                f'Takeoff: altitude={z:.2f} '
                f'target={self.takeoff_altitude:.2f}',
                throttle_duration_sec=1.0
            )

            return

        # --------------------------------------------------------
        # ALL WAYPOINTS COMPLETED
        # --------------------------------------------------------
        if self.current_wp >= len(self.waypoints):
            if self.land_on_return:
                self.return_and_land(x, y, z)
                return
            if self.takeoff_xy is not None:
                home_x, home_y = self.takeoff_xy
                self.publish_velocity(
                    self.clamp(self.kp_xy * (home_x - x), -1.0, 1.0),
                    self.clamp(self.kp_xy * (home_y - y), -1.0, 1.0),
                    self.clamp(self.kp_z * (self.takeoff_altitude - z), -1.0, 1.0),
                )
                if not self.finished:
                    self.finished = True
                    self.completion_pub.publish(Bool(data=True))
                    self.get_logger().info('Route complete. Hovering above the takeoff point.')
                return

            if not self.finished:

                self.finished = True
                self.completion_pub.publish(Bool(data=True))

                self.publish_velocity(
                    0.0,
                    0.0,
                    0.0
                )

                self.get_logger().info(
                    'All waypoints completed.'
                )

            return

        # --------------------------------------------------------
        # CURRENT WAYPOINT
        # --------------------------------------------------------
        target_x, target_y, target_altitude = self.waypoints[self.current_wp]

        error_x = target_x - x
        error_y = target_y - y
        error_z = target_altitude - z

        distance = math.sqrt(
            error_x ** 2 +
            error_y ** 2
        )

        # --------------------------------------------------------
        # Waypoint reached
        # --------------------------------------------------------
        if (distance < self.position_tolerance
                and abs(error_z) < self.altitude_tolerance):
            if self.takeoff_xy is None:
                self.publish_velocity(0.0, 0.0, 0.0)

            self.get_logger().info(
                f'WP{self.current_wp} reached '
                f'(distance={distance:.2f} m)'
            )

            self.current_wp += 1

            return

        if self.track_3d_segments and self.current_wp > 0:
            start = self.waypoints[self.current_wp - 1]
            end = self.waypoints[self.current_wp]
            position = (x, y, z)
            leg = tuple(b - a for a, b in zip(start, end))
            length = math.hypot(*leg)
            if length > 0.0:
                along = sum((p - a) * d for p, a, d in zip(position, start, leg)) / length
                fraction = self.clamp((along + self.segment_lookahead) / length, 0.0, 1.0)
                vx, vy, vz = (
                    0.5 * (a + fraction * d - p)
                    for a, d, p in zip(start, leg, position)
                )
                scale = max(
                    1.0, math.hypot(vx, vy) / self.max_horizontal_velocity,
                    abs(vz) / self.max_vertical_velocity,
                )
                self.publish_velocity(vx / scale, vy / scale, vz / scale)
                return

        # --------------------------------------------------------
        # Proportional velocity controller
        # --------------------------------------------------------
        vx = self.kp_xy * error_x
        vy = self.kp_xy * error_y

        # Limit horizontal speed
        speed = math.sqrt(
            vx ** 2 +
            vy ** 2
        )

        if speed > self.max_horizontal_velocity:

            scale = (
                self.max_horizontal_velocity /
                speed
            )

            vx *= scale
            vy *= scale

        # Maintain altitude
        vz = self.kp_z * error_z

        vz = self.clamp(
            vz,
            -self.max_vertical_velocity,
            self.max_vertical_velocity
        )

        self.publish_velocity(
            vx,
            vy,
            vz
        )

        self.get_logger().info(
            f'WP{self.current_wp}: '
            f'pos=({x:.1f}, {y:.1f}, {z:.1f}) '
            f'target=({target_x:.1f}, {target_y:.1f}, {target_altitude:.1f}) '
            f'error=({error_x:.1f}, {error_y:.1f}, {error_z:.1f}) '
            f'd={distance:.1f} m',
            throttle_duration_sec=1.0
        )


def main(args=None, *, deck_demo=False):

    rclpy.init(args=args)

    node = X500WaypointManager(deck_demo)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publish_velocity(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


def main_deck(args=None):
    main(args, deck_demo=True)


if __name__ == '__main__':
    main()
